/**
 ******************************************************************************
 * @file    app_drive.c
 * @brief   [L2/app] Operating-mode state machine + command-source selection +
 *          torque drive path.
 ******************************************************************************
 */
#include "app_drive.h"
#include "app_config.h"
#include "bsp_pins.h"
#include "app_throttle.h"
#include "app_pot.h"
#include "app_can.h"
#include "app_cli.h"
#include "app_main.h"
#include "foc.h"
#include "foc_hall.h"
#include "foc_speed.h"
#include "foc_commission.h"
#include "motor.h"
#include "protect.h"
#include <math.h>

volatile uint8_t g_op_mode     = MODE_IDLE;
volatile uint8_t g_learn_state = 0;
volatile uint8_t g_in_dir = 0, g_in_mode = 0, g_in_brake = 0;
volatile uint8_t g_drive_on = 0;
volatile uint8_t g_srcmap_speed = 0;   /* command mapping: 0 torque, 1 speed */
volatile float   g_brake_max_ehz = BRAKE_MAX_EHZ_DEF;  /* short-brake speed ceiling */
volatile uint8_t g_board_side = BOARD_SIDE_DEFAULT;    /* left/right (CLI 'side') */

/* +Iq spins the two mirror-mounted hub motors in opposite vehicle directions.
 * Bench-measured (2026-07-07): +Iq drives the RIGHT wheel forward and the LEFT
 * wheel backward, so the LEFT board is the one inverted -> a forward command
 * (gear F) drives both wheels forward. If a wheel still turns the wrong way on
 * the real car, flip that board's 'side'. */
int8_t Board_DirSign(void)
{
  return (g_board_side == BOARD_SIDE_RIGHT) ? (int8_t)+1 : (int8_t)-1;
}

static uint8_t s_learn_pending = 0;
/* Zero-throttle arm gate: after entering a run mode the command is forced to 0
 * until it is first seen released (< arm level). Prevents a floating/stuck-high
 * input from auto-starting the motor (commercial power-on throttle check). */
static uint8_t s_armed = 0;

static const char *s_names[MODE_COUNT] = {
  "idle", "learn", "pwm", "analog", "pot", "can"
};

const char *Mode_Name(op_mode_t m)
{
  return (m < MODE_COUNT) ? s_names[m] : "?";
}

void Mode_Init(void)
{
  g_op_mode = MODE_IDLE;
  g_learn_state = 0;
  s_learn_pending = 0;
  Throttle_ForceSource(THR_SRC_NONE);
}

uint8_t Mode_IsRunMode(void)
{
  return (g_op_mode >= MODE_RUN_PWM && g_op_mode <= MODE_RUN_CAN);
}

void Mode_RequestLearn(void) { s_learn_pending = 1; }

uint8_t Mode_Set(op_mode_t m)
{
  if (m >= MODE_COUNT) return 0;

  if (m >= MODE_RUN_PWM && !Hall_IsCalibrated())
  {
    CLI_Printf("not calibrated - run 'learn' first\r\n");
    return 0;
  }

  /* leaving any state: stop the motor cleanly before switching source */
  App_SetDrive(0);

  switch (m)
  {
    case MODE_RUN_PWM:    Throttle_ForceSource(THR_SRC_PWM);    break;
    case MODE_RUN_ANALOG: Throttle_ForceSource(THR_SRC_ANALOG); break;
    default:              Throttle_ForceSource(THR_SRC_NONE);   break;
  }

  g_op_mode = (uint8_t)m;
  s_armed = 0;          /* require throttle release before driving */

  if (m == MODE_LEARN)
  {
    Mode_RequestLearn();
  }
  else if (m >= MODE_RUN_PWM)
  {
    App_SetDrive(1);    /* source live, but gated until throttle seen at 0 */
  }
  return 1;
}

float Mode_GetCommand(int8_t *dir)
{
  int8_t d = g_in_dir ? -1 : +1;          /* DIR switch reverses local sources */
  float c;
  switch (g_op_mode)
  {
    case MODE_RUN_PWM:
    case MODE_RUN_ANALOG: c = Throttle_Get(); break;
    case MODE_RUN_POT:    c = Pot_Get();      break;
    case MODE_RUN_CAN:
      /* Vehicle CAN mode: direction comes from the commanded gear (F/R) and
       * this board's mirror sign, not the DIR switch. N / not-allowed / stale
       * command -> zero. Brake is handled separately in App_Task. */
      if (!Can_VehFresh() || !g_veh_allow || g_veh_gear == 0u) {
        c = 0.0f;
      } else {
        c = g_can_throttle;
        d = (int8_t)(((g_veh_gear == 2u) ? -1 : +1) * Board_DirSign());
      }
      break;
    default:              if (dir) *dir = d; return 0.0f;
  }
  if (dir) *dir = d;
  /* arm gate: hold at 0 until the command is first seen released */
  if (!s_armed) { if (c < DRIVE_ARM_LEVEL) s_armed = 1; return 0.0f; }
  return c;
}

void Mode_Task(void)
{
  if (s_learn_pending)
  {
    s_learn_pending = 0;
    g_learn_state = 1;
    Commission_Learn();
    g_learn_state = 0;
    g_op_mode = MODE_IDLE;      /* land in IDLE; user selects a run mode */
  }
}

/* --- reserved button hooks (no MCU pin on this board rev) --- */
void Mode_ButtonShort(void)
{
  /* cycle run modes; from IDLE/LEARN jump to the first run mode */
  op_mode_t next;
  if (g_op_mode < MODE_RUN_PWM || g_op_mode >= MODE_RUN_CAN) next = MODE_RUN_PWM;
  else next = (op_mode_t)(g_op_mode + 1);
  Mode_Set(next);
}

void Mode_ButtonLong(void) { Mode_RequestLearn(); }

/* ------------------------------------------------------------------ */
/* Discrete inputs + drive path                                        */
/* ------------------------------------------------------------------ */

/* Inputs are active-low (external 10k pull-up; switch closes to GND). */
static uint8_t read_active_low(GPIO_TypeDef *port, uint16_t pin)
{
  return (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) ? 1u : 0u;
}

void App_InputsInit(void)
{
  GPIO_InitTypeDef g = {0};
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;                 /* safe level when unconnected */
  g.Pin  = IN_DIR_PIN;   HAL_GPIO_Init(IN_DIR_PORT,   &g);
  g.Pin  = IN_MODE_PIN;  HAL_GPIO_Init(IN_MODE_PORT,  &g);
  g.Pin  = IN_BRAKE_PIN; HAL_GPIO_Init(IN_BRAKE_PORT, &g);
}

void App_SetDrive(uint8_t on)
{
  g_drive_on = on ? 1u : 0u;
  if (!g_drive_on)
  {
    Speed_Stop();
    FOC_Stop();
    Motor_SafeStop();   /* ASC if still spinning fast (no floating back-charge) */
  }
}

void App_CheckBootCalib(void)
{
  /* Hold MODE (PC7 discrete input) at boot to (re)learn the motor. The
   * dedicated function button is not wired to the MCU on this board rev. */
  if (read_active_low(IN_MODE_PORT, IN_MODE_PIN))
  {
    CLI_Printf("MODE held at boot -> learn requested\r\n");
    Mode_RequestLearn();
  }
}

/* Dissipative dynamic brake: while the BRAKE input is held, short the windings
 * low-side so the rotor's kinetic energy dumps as heat in the motor (no regen).
 * Owns enable/disable so the brake works whether or not we were already driving.
 * Returns with the motor short-braking, coasting, or stopped+disabled. */
static void App_BrakeTask(void)
{
  float aspd = fabsf(g_hall_speed_hz);

  if (aspd < BRAKE_RELEASE_EHZ)          /* effectively stopped */
  {
    if (Motor_IsEnabled()) { FOC_Stop(); Motor_PwmDisable(); }
    return;                              /* a short holds no torque at rest */
  }

  Speed_Stop();                          /* take the outer speed loop out */

  /* Above the ceiling the short current can exceed OC / DRV VDS-OCP: coast
   * (zero-torque, no regen) and let the rotor bleed down into the brake band. */
  if (aspd > g_brake_max_ehz)
  {
    if (Motor_IsEnabled())
    {
      if (g_foc_mode != FOC_MODE_CLOSED) FOC_SetClosed(0.0f);
      FOC_UpdateTorque(0.0f);
    }
    return;
  }

  if (!Motor_IsEnabled())
  {
    /* engage to brake; the enable path is BEMF-envelope gated, so from a free
     * high-speed coast the short only latches once slowed enough to catch
     * safely. Backoff so a blocked enable doesn't spam every loop pass. */
    static uint32_t s_bk_retry = 0;
    uint32_t now = HAL_GetTick();
    if (now - s_bk_retry < 250u) return;
    s_bk_retry = now;
    if (!Motor_PwmEnable()) return;
  }
  if (g_foc_mode != FOC_MODE_BRAKE) FOC_SetBrake();
}

void App_Task(void)
{
  g_in_dir   = read_active_low(IN_DIR_PORT,   IN_DIR_PIN);
  g_in_mode  = read_active_low(IN_MODE_PORT,  IN_MODE_PIN);
  g_in_brake = read_active_low(IN_BRAKE_PORT, IN_BRAKE_PIN);

  /* drive only in a run mode with the master enable set */
  if (!g_drive_on || !Mode_IsRunMode()) return;

  /* refuse to drive if not safe / not calibrated: take the safe state (ASC if
   * the back-EMF would otherwise back-charge the bus, else freewheel). */
  if (!Protect_Ok() || !Hall_IsCalibrated())
  {
    if (Motor_IsEnabled()) Motor_SafeStop();
    return;
  }

  /* BRAKE input overrides all command sources: dissipative dynamic brake. */
  if (g_in_brake)
  {
    App_BrakeTask();
    Board_KickWatchdog();
    return;
  }

  /* Vehicle CAN brake flag (fresh 0x210 with the brake bit) brakes the same
   * way as the hardware BRAKE input. */
  if (g_op_mode == MODE_RUN_CAN && Can_VehFresh() && g_veh_brake)
  {
    App_BrakeTask();
    Board_KickWatchdog();
    return;
  }

  int8_t dir;
  float  cmd = Mode_GetCommand(&dir);                 /* 0..1 (slew-limited) */

  uint8_t want_drive = g_srcmap_speed ? (cmd > 0.02f)
                                      : (cmd * ((float)g_iq_max_ma / 1000.0f) > DRIVE_EPS_A);

  if (want_drive)
  {
    if (!Motor_IsEnabled())
    {
      /* start-gate backoff: while blocked (fault / VBUS / coasting above the
       * flying-start envelope), retry a few times a second instead of every
       * loop pass - each attempt costs ~5ms and a log line. */
      static uint32_t s_retry = 0;
      uint32_t now = HAL_GetTick();
      if (now - s_retry < 250u) return;
      s_retry = now;
      if (!Motor_PwmEnable()) return;
    }
    /* (re)enter closed-loop torque from IDLE, a released BRAKE short, or a
     * fresh enable - anything but an already-running closed loop. */
    if (g_foc_mode != FOC_MODE_CLOSED) FOC_SetClosed(0.0f);
    if (g_srcmap_speed)
    {
      Speed_SetRef((float)dir * cmd * DRIVE_SPD_MAX_EHZ);  /* cmd -> speed */
    }
    else
    {
      float iq = (float)dir * cmd * ((float)g_iq_max_ma / 1000.0f);
      FOC_UpdateTorque(iq);                                /* cmd -> torque */
    }
  }
  else if (Motor_IsEnabled())
  {
    Speed_Stop();                        /* released: never regen-hold */
    if (fabsf(g_hall_speed_hz) < 0.5f)
    {
      FOC_Stop(); Motor_PwmDisable();   /* stopped: idle, ready to relaunch */
    }
    else
    {
      /* coast at zero torque; convert a just-released BRAKE short to CLOSED */
      if (g_foc_mode != FOC_MODE_CLOSED) FOC_SetClosed(0.0f);
      FOC_UpdateTorque(0.0f);
    }
  }

  Board_KickWatchdog();                 /* live command -> refresh auto-stop */
}
