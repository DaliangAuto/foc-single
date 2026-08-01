/**
 ******************************************************************************
 * @file    app_main.c
 * @brief   [L2/app] Boot orchestration (safety-first init order) + main
 *          supervisory loop + spin watchdog + SWD telemetry snapshot.
 ******************************************************************************
 */
#include "app_main.h"
#include "app_config.h"
#include "bsp_pins.h"
#include "bsp_pwm.h"
#include "bsp_adc.h"
#include "bsp_drv8323.h"
#include "sys.h"
#include "motor.h"
#include "foc.h"
#include "foc_hall.h"
#include "persist.h"
#include "protect.h"
#include "app_throttle.h"
#include "app_pot.h"
#include "app_drive.h"
#include "app_can.h"
#include "app_cli.h"

/* ---- Live-debug snapshot (readable over SWD without the serial cable) ---- */
volatile uint32_t g_heartbeat = 0;
volatile uint32_t g_sysclk_hz = 0;
volatile uint16_t g_drv_regs[7] = {0};
volatile uint8_t  g_nfault = 0xFF;
volatile uint32_t g_magic = 0xF0C51A11;
volatile uint16_t g_ia_raw = 0, g_ib_raw = 0, g_ic_raw = 0;
volatile uint8_t  g_hall = 0;

static uint32_t s_spin_kick = 0;   /* last command time for the spin watchdog */

static void sense_refresh(void)
{
  if (Motor_IsEnabled())
  {
    /* PWM running: ADC1 is owned by the timer-triggered injected group. */
    g_ia_raw = g_inj_raw[0];
    g_ib_raw = g_inj_raw[1];
    g_ic_raw = g_inj_raw[2];
  }
  else
  {
    g_ia_raw = BspAdc_ReadPhaseRaw(0);
    g_ib_raw = BspAdc_ReadPhaseRaw(1);
    g_ic_raw = BspAdc_ReadPhaseRaw(2);
  }
  g_hall = Hall_ReadState();
}

void Board_Init(void)
{
  /* 1) Safety first: all FETs off, DRV asleep, CS idle high. */
  BspPwm_ForceGatesOff();
  HAL_GPIO_WritePin(DRV_ENABLE_PORT, DRV_ENABLE_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(DRV_CAL_PORT,    DRV_CAL_PIN,    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(DRV_CS_PORT,     DRV_CS_PIN,     GPIO_PIN_SET);

  /* 2) Core-layer callbacks (service pump + CLI log sink). */
  g_sys_service_fn = Board_ServiceDuringBlocking;

  /* 3) Communication channel. */
  CLI_Init();
  CLI_Printf("\r\n\r\n=== FOC_single boot ===\r\n");
  CLI_Printf("SYSCLK = %lu Hz   HCLK = %lu Hz\r\n",
             (unsigned long)HAL_RCC_GetSysClockFreq(),
             (unsigned long)HAL_RCC_GetHCLKFreq());

  /* 4) DRV8323: wake (ENABLE high) to talk SPI; gates stay forced LOW so
   *    waking the DRV cannot move the motor. */
  HAL_GPIO_WritePin(DRV_ENABLE_PORT, DRV_ENABLE_PIN, GPIO_PIN_SET);
  HAL_Delay(2); /* t_wake ~1ms */
  g_sysclk_hz = HAL_RCC_GetSysClockFreq();
  for (uint8_t a = 0; a <= DRV_REG_CSA_CTRL; a++) g_drv_regs[a] = DRV_ReadReg(a);
  g_nfault = (uint8_t)HAL_GPIO_ReadPin(DRV_NFAULT_PORT, DRV_NFAULT_PIN);
  CLI_Printf("nFAULT pin = %d (1 = no fault)\r\n", (int)g_nfault);

  /* 5) Sensing + motor executive + hall observer. */
  BspAdc_Adc4Init();          /* VBUS */
  Motor_Init();               /* injected ADC + DRV FOC config, MOE off */
  Hall_Init();

  /* 6) Load calibration from flash (if present & valid). */
  if (Persist_Load())
    CLI_Printf("calibration loaded from flash (use 'hmap' to view)\r\n");
  else
    CLI_Printf("no valid calibration in flash - run 'learn'\r\n");

  /* 7) Battery platform detection + protection thresholds + nFAULT EXTI. */
  Protect_BootDetect();
  Protect_Init();
  Protect_NfaultInit();
  sense_refresh();
  CLI_Printf("VBUS = %u mV  (raw %u), platform %uS\r\n",
             (unsigned)g_vbus_mv, (unsigned)g_vbus_raw, (unsigned)g_cells);
  CLI_Printf("Iabc zero raw: %u / %u / %u (expect ~2048)  hall=%u\r\n",
             (unsigned)g_ia_raw, (unsigned)g_ib_raw, (unsigned)g_ic_raw,
             (unsigned)g_hall);
  CLI_Printf("protect: UV<%u OV>%u mV (warn %u/%u), OC>%u cnt\r\n",
             (unsigned)g_uv_fault_mv, (unsigned)g_ov_fault_mv,
             (unsigned)g_uv_warn_mv, (unsigned)g_ov_warn_mv,
             (unsigned)g_oc_trip_cnt);

  /* 8) Application: command sources + mode manager + CAN. */
  Throttle_Init();
  Pot_Init();
  App_InputsInit();
  Mode_Init();
  App_CheckBootCalib();
  Can_Init();

  CLI_Printf("Type 'help' for commands.\r\n> ");
}

void Board_KickWatchdog(void) { s_spin_kick = HAL_GetTick(); }

/* Pump the safety-critical supervisory tasks during a long blocking operation
 * (e.g. motor learning) so protection stays live and the spin watchdog does
 * not trip while a calibration is legitimately spinning the motor. */
void Board_ServiceDuringBlocking(void)
{
  Protect_Task();
  Board_KickWatchdog();
  Can_Task();
  CLI_Poll();
}

void Board_Loop(void)
{
  static uint32_t last = 0;
  uint32_t now = HAL_GetTick();
  if (now - last >= 250u)          /* 2 Hz heartbeat + slow telemetry */
  {
    last = now;
    /* Rev. 2.0 has one LED (PC9). Protect_Task() owns it while faulted and
     * blinks it fast, so the heartbeat stands down rather than fighting it. */
    if (!g_fault) LED_Toggle();
    /* Refresh DRV + sensing snapshots so SWD reads stay live. */
    for (uint8_t a = 0; a <= DRV_REG_CSA_CTRL; a++) g_drv_regs[a] = DRV_ReadReg(a);
    g_nfault = (uint8_t)HAL_GPIO_ReadPin(DRV_NFAULT_PORT, DRV_NFAULT_PIN);
    sense_refresh();
  }
  /* Spin watchdog: if a one-shot motion command isn't refreshed (e.g. comms
   * lost), stop the motor automatically. The drive path kicks every loop. */
  if (g_foc_mode != FOC_MODE_IDLE && (HAL_GetTick() - s_spin_kick > SPIN_WATCHDOG_MS))
  {
    FOC_Stop();
    Motor_PwmDisable();
  }
  Protect_Task();
  Hall_Task();
  Throttle_Update();
  Pot_Update();
  Mode_Task();
  App_Task();
  Can_Task();
  g_heartbeat++;
  CLI_Poll();
  CLI_Periodic();
}
