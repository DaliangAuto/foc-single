/**
 ******************************************************************************
 * @file    motor.c
 * @brief   [L1/core] Motor executive: safe enable sequencing (per-enable
 *          current-zero recalibration) + 20 kHz ISR chain.
 ******************************************************************************
 */
#include "motor.h"
#include "app_config.h"
#include "bsp_pwm.h"
#include "bsp_adc.h"
#include "bsp_pins.h"
#include "bsp_drv8323.h"
#include "foc.h"
#include "foc_hall.h"
#include "foc_speed.h"
#include "protect.h"
#include "scope.h"
#include "sys.h"

#define MOTOR_CATCH_MIN_EHZ  10.0f   /* above this a re-enable must fly-start */

volatile uint16_t g_inj_raw[3] = {0};
volatile uint16_t g_iz[3]      = {ADC_CURR_ZERO_CNT, ADC_CURR_ZERO_CNT, ADC_CURR_ZERO_CNT};
volatile uint32_t g_isr_cnt    = 0;
volatile uint16_t g_hall_seen  = 0;
volatile uint8_t  g_asc_active = 0;
/* Safe-state ASC engage/release thresholds (peak phase BEMF per-unit of Vbus).
 * Live-tunable (CLI 'ascpu') like the other protection limits. */
volatile float    g_asc_engage_pu  = BRAKE_ASC_ENGAGE_PU;
volatile float    g_asc_release_pu = BRAKE_ASC_RELEASE_PU;

static uint8_t s_enabled = 0;

/* Per-enable zero recalibration: accumulated in the 20 kHz ISR while MOE is
 * still off (outputs disabled -> guaranteed zero phase current). */
static volatile uint32_t s_zc_acc[3] = {0};
static volatile uint16_t s_zc_cnt    = 0;

void Motor_Init(void)
{
  /* TIM1 (PWM/dead-time/TRGO2) initialised by CubeMX MX_TIM1_Init. */
  BspAdc_InjectedInit();
  DRV_ConfigureFoc();
}

/* Re-measure the current-sense zero offsets with the ADC streaming but MOE
 * off. Cures cold-start offset drift that otherwise makes the current loop
 * mis-read (the "phantom tens-of-amps" failure: loop sees small current,
 * drives huge real current, DRV VDS-OCP trips). Falls back to the persisted
 * zeros if a fresh reading is implausible. */
/* Returns 1 if all three fresh zeros were plausible. An implausible reading
 * while the rotor is coasting means real current is flowing with MOE off
 * (body-diode conduction: BEMF at/above the bus) - not safe to engage. */
static uint8_t motor_rezero(void)
{
  s_zc_acc[0] = s_zc_acc[1] = s_zc_acc[2] = 0;
  s_zc_cnt = MOTOR_ZC_SAMPLES;                 /* ISR counts down */
  uint32_t t0 = HAL_GetTick();
  while (s_zc_cnt && (HAL_GetTick() - t0) < 20u) { }
  if (s_zc_cnt) { Sys_Log("zero recal timeout (ISR not running?)\r\n"); return 0; }

  uint8_t ok = 1;
  for (int i = 0; i < 3; i++)
  {
    uint16_t z = (uint16_t)(s_zc_acc[i] / MOTOR_ZC_SAMPLES);
    int32_t dev = (int32_t)z - ADC_CURR_ZERO_CNT;
    if (dev < 0) dev = -dev;
    if (dev <= MOTOR_ZC_MAX_DEV) g_iz[i] = z;
    else
    {
      ok = 0;
      Sys_Log("zero recal ch%d implausible (%u), keeping %u\r\n",
              i, (unsigned)z, (unsigned)g_iz[i]);
    }
  }
  return ok;
}

uint8_t Motor_PwmEnable(void)
{
  if (s_enabled) return 1;
  if (g_fault) return 0;          /* refuse to energize while faulted */

  /* Start gate: known battery platform + bus above the UV fault level.
   * Prevents launching into a collapsing/absent supply (drags a current-
   * limited bench supply down, then misdetects the cell count on recovery). */
  if (g_cells == 0 || g_vbus_mv < g_uv_fault_mv)
  {
    Sys_Log("start blocked: VBUS %u mV < %u mV (platform %uS)\r\n",
            (unsigned)g_vbus_mv, (unsigned)g_uv_fault_mv, (unsigned)g_cells);
    return 0;
  }

  /* Zero-vector first so the very first switching produces no net voltage. */
  BspPwm_SetDuty(BSP_PWM_HALF, BSP_PWM_HALF, BSP_PWM_HALF);
  BspPwm_GatesToAf();

  /* Run the timer + injected ADC with MOE still OFF: outputs stay disabled
   * (DRV inputs pulled down -> FETs off, zero current) while the sampling
   * pipeline settles, then re-zero the current sense. */
  BspAdc_InjectedStart();
  BspPwm_StartAll();
  HAL_Delay(2);                    /* CSA/ADC settle */

  /* Flying start: engaging the bridge onto an already-spinning rotor with a
   * zero vector is a phase short against full BEMF (trips DRV VDS-OCP).
   * Safe-catch envelope: flux estimate known and estimated BEMF comfortably
   * inside the voltage budget; otherwise refuse and let the rotor coast
   * down first. While coasting the floating phase nodes swing through the
   * CSA common-mode range, so a zero recal would read garbage - skip it and
   * keep the zeros from the last standstill enable (seconds old). */
  float spd = g_hall_speed_hz;
  uint8_t catching = (spd > MOTOR_CATCH_MIN_EHZ || spd < -MOTOR_CATCH_MIN_EHZ);
  if (catching)
  {
    float vbus = (float)g_vbus_mv * 0.001f;
    float w = spd * 6.28318531f;
    float bemf_pu = (vbus > 5.0f) ? ((w < 0 ? -w : w) * g_flux_wb / vbus) : 1.0f;
    if (g_flux_wb <= 1e-4f || bemf_pu >= 0.35f)
    {
      Sys_Log("start blocked: rotor at %d eHz (bemf %d milli-pu) - coast down first\r\n",
              (int)spd, (int)(bemf_pu * 1000.0f));
      BspPwm_StopAll();
      BspAdc_InjectedStop();
      BspPwm_ForceGatesOff();
      return 0;
    }
  }
  else
  {
    motor_rezero();                /* ~3 ms @ 64 samples, standstill only */
  }

  Protect_OnEnable();              /* OC blanking window starts now */
  if (catching)
  {
    Sys_Log("flying start: %d eHz, flux=%d uWb\r\n",
            (int)spd, (int)(g_flux_wb * 1e6f));
    /* preload + matched duty + MOE atomically: the PI must never run on
     * floating-bridge (garbage) current readings */
    __disable_irq();
    FOC_CatchSpin();
    BspPwm_MoeOn();
    __enable_irq();
  }
  else
  {
    BspPwm_MoeOn();
  }

  s_enabled = 1;
  return 1;
}

/* True freewheel/off: MOE off, timer/ADC stopped, gates GPIO-low. Bridge open,
 * motor coasts. This is the safe standstill state and the low-speed shutdown. */
void Motor_PwmDisable(void)
{
  FOC_Stop();
  BspPwm_MoeOff();
  BspPwm_StopAll();
  BspAdc_InjectedStop();

  BspPwm_ForceGatesOff();   /* gates back to GPIO low - safe */
  s_enabled = 0;
  g_asc_active = 0;
}

/* Peak phase back-EMF as a per-unit of the bus (line-line reaches the bus, i.e.
 * body-diode rectification starts, at ~0.577). 0 if flux not yet learned. */
static float motor_bemf_pu(void)
{
  float vb = (float)g_vbus_mv * 0.001f;
  if (vb < 5.0f || g_flux_wb <= 1e-4f) return 0.0f;
  float w = g_hall_omega;
  if (w < 0.0f) w = -w;
  return w * g_flux_wb / vb;
}

/* Engage the Active Short Circuit: all legs low-side ON. Registers only (no
 * settle/rezero) so it is safe from any context and instantaneous. Comes either
 * from a live enabled bridge (fault while driving) or from an already-open one
 * (fault after a coast) - bring the timer/ADC up in the latter case. */
static void motor_asc(void)
{
  if (g_asc_active) return;                 /* already shorting */
  BspPwm_SetDuty(0u, 0u, 0u);
  if (!s_enabled)
  {
    BspPwm_GatesToAf();
    BspAdc_InjectedStart();
    BspPwm_StartAll();
  }
  g_foc_mode = FOC_MODE_BRAKE;              /* ISR keeps writing 0,0,0 */
  Protect_OnEnable();                       /* blank OC over the engage transient */
  BspPwm_MoeOn();
  s_enabled = 1;
  g_asc_active = 1;
}

/* Should a shutdown use ASC (short) instead of freewheel (open)? Only while the
 * back-EMF would actually back-charge the bus - high estimated BEMF, or the bus
 * already pumped above the OV-warn level (covers a back-charge OV before the
 * flux estimate is known). Never on a hard-cut fault. Tracking the live
 * condition (not the OV latch) means it self-releases once the rotor slows and
 * the bus recovers - so it can't keep re-shorting a wheel-locking brake at low
 * speed. */
static uint8_t motor_should_asc(void)
{
  if (g_fault & (FLT_OC | FLT_NFAULT)) return 0;   /* overcurrent / DRV: hard cut */
  if (motor_bemf_pu() >= g_asc_engage_pu) return 1;
  if (g_vbus_mv > g_ov_warn_mv)           return 1;   /* bus still pumped */
  return 0;
}

/* EV-standard shutdown safe state: ASC-high / freewheel-low. */
void Motor_SafeStop(void)
{
  if (motor_should_asc()) motor_asc();
  else                    Motor_PwmDisable();
}

/* Poll (from Protect_Task): once an engaged ASC has bled the rotor below the
 * back-charge envelope, drop it to a true freewheel. */
void Motor_SafeStateService(void)
{
  if (!g_asc_active) return;
  float aspd = g_hall_speed_hz; if (aspd < 0.0f) aspd = -aspd;
  uint8_t bemf_safe = (motor_bemf_pu() < g_asc_release_pu) &&
                      (g_vbus_mv <= g_ov_warn_mv);
  if (bemf_safe || aspd < BRAKE_RELEASE_EHZ)
    Motor_PwmDisable();               /* out of the envelope -> true freewheel */
}

uint8_t Motor_IsEnabled(void) { return s_enabled; }

void Motor_CalibrateZero(void)
{
  uint32_t acc[3] = {0};
  const int N = 256;
  for (int i = 0; i < N; i++)
  {
    acc[0] += g_inj_raw[0];
    acc[1] += g_inj_raw[1];
    acc[2] += g_inj_raw[2];
    HAL_Delay(1);
  }
  g_iz[0] = (uint16_t)(acc[0] / N);
  g_iz[1] = (uint16_t)(acc[1] / N);
  g_iz[2] = (uint16_t)(acc[2] / N);
}

/* ---- 20 kHz control ISR (ADC1 injected conversion complete) ---- */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *h)
{
  if (h->Instance == ADC1)
  {
    g_inj_raw[0] = (uint16_t)HAL_ADCEx_InjectedGetValue(h, ADC_INJECTED_RANK_1);
    g_inj_raw[1] = (uint16_t)HAL_ADCEx_InjectedGetValue(h, ADC_INJECTED_RANK_2);
    g_inj_raw[2] = (uint16_t)HAL_ADCEx_InjectedGetValue(h, ADC_INJECTED_RANK_3);
    g_isr_cnt++;

    /* per-enable zero recalibration window (MOE off, zero current) */
    if (s_zc_cnt)
    {
      s_zc_acc[0] += g_inj_raw[0];
      s_zc_acc[1] += g_inj_raw[1];
      s_zc_acc[2] += g_inj_raw[2];
      s_zc_cnt--;
    }

    Protect_FastOC();
    Speed_Update();          /* 1 kHz outer loop (feeds Iq reference) */
    FOC_Update();
    Scope_Sample();

    /* Sample hall at full ISR rate so no state is missed by slow telemetry. */
    uint8_t hs = 0;
    if (HAL_GPIO_ReadPin(HALL_A_PORT, HALL_A_PIN)) hs |= 0x01u;
    if (HAL_GPIO_ReadPin(HALL_B_PORT, HALL_B_PIN)) hs |= 0x02u;
    if (HAL_GPIO_ReadPin(HALL_C_PORT, HALL_C_PIN)) hs |= 0x04u;
    g_hall_seen |= (uint16_t)(1u << hs);
  }
}
