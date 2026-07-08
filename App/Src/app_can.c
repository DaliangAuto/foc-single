/**
 ******************************************************************************
 * @file    app_can.c
 * @brief   [L2/app] CAN protocol: vehicle-drive RX + status/telemetry uplink,
 *          plus the legacy byte-command RX (bench / CLI harness).
 *
 *  Two roles share one 1 Mbit/s bus with the DlaBoard control board:
 *
 *   RX 0x210  vehicle drive request (broadcast to both single boards):
 *     [0:1] throttle_permille u16 LE 0..1000   [2:3] steer (ignored here)
 *     [4]   flags bit0=allow_drive bit1=brake  [5] gear 0=N 1=F 2=R
 *     [6]   seq                                 [7] timeout_10ms (0=default)
 *   RX 0x101  legacy byte commands (cmd1..cmd6) - kept for the bench/CLI.
 *
 *   TX 0x211/0x213  status  (LEFT/RIGHT), @VEH_STATUS_PERIOD_MS:
 *     [0]   health (this side's bits: run/edge_ok/nfault_ok + cmd_recent)
 *     [1]   seq   [2:3] LEFT wheel rpm s16 LE   [4:5] RIGHT wheel rpm s16 LE
 *     [6]   echoed cmd flags   [7] bit7=valid, bit0-3=gear
 *   TX 0x212/0x214  bus telemetry (LEFT/RIGHT), @CAN_TELEM_PERIOD_MS:
 *     [0:1] vbus_mV u16 LE   [2:3] ibus_cA s16 LE (10mA/LSB)   [4] seq
 ******************************************************************************
 */
#include "app_can.h"
#include "app_config.h"
#include "bsp_can.h"
#include "app_drive.h"
#include "foc.h"
#include "foc_hall.h"
#include "motor.h"
#include "protect.h"

volatile float    g_can_throttle = 0.0f;
volatile uint32_t g_can_cmd_stamp = 0;
volatile uint8_t  g_veh_gear = 0, g_veh_allow = 0, g_veh_brake = 0;

static volatile uint16_t s_veh_timeout_ms = VEH_CAN_TIMEOUT_MS;
static uint8_t s_veh_seq = 0;

void Can_Init(void)
{
  /* Accept the vehicle drive broadcast (0x210) and the legacy command id
   * (0x101, also used by the loopback self-test). */
  BspCan_Init(CAN_ID_VEH_DRIVE, CAN_ID_CMD);
}

uint8_t Can_VehFresh(void)
{
  return (g_can_cmd_stamp != 0u &&
          (HAL_GetTick() - g_can_cmd_stamp) <= s_veh_timeout_ms) ? 1u : 0u;
}

/* --- RX ------------------------------------------------------------------ */

static void handle_veh_drive(const uint8_t *d)
{
  uint16_t thr = (uint16_t)(d[0] | (d[1] << 8));
  if (thr > 1000u) thr = 1000u;
  g_can_throttle = (float)thr / 1000.0f;         /* 0..1                     */
  g_veh_allow    = (d[4] & 0x01u) ? 1u : 0u;
  g_veh_brake    = (d[4] & 0x02u) ? 1u : 0u;
  g_veh_gear     = (d[5] <= 2u) ? d[5] : 0u;      /* 0=N 1=F 2=R              */
  s_veh_timeout_ms = (d[7] != 0u) ? (uint16_t)((uint16_t)d[7] * 10u)
                                  : VEH_CAN_TIMEOUT_MS;
  g_can_cmd_stamp = HAL_GetTick();
  /* steer (d[2:3]) intentionally ignored: equal torque, servo does steering */
#if CAN_VEH_AUTOMODE
  /* CAN presence takes control: switch into CAN mode once. Mode_Set stops the
   * motor and re-arms (needs the command seen at 0 first), so with throttle
   * starting at 0 there is no jump. Guarded so we do not re-stop every frame,
   * and gated on calibration so an uncalibrated board does not reject-and-log
   * on every incoming frame (it cannot drive until 'learn' anyway). */
  if (g_op_mode != MODE_RUN_CAN && Hall_IsCalibrated()) Mode_Set(MODE_RUN_CAN);
#endif
}

static void handle_cmd(const uint8_t *d)      /* legacy 0x101 byte commands */
{
  switch (d[0])
  {
    case 1: App_SetDrive(d[1]); break;                       /* drive on/off */
    case 2: g_iq_max_ma = (uint16_t)(d[1] | (d[2] << 8)); break; /* iqmax mA */
    case 3: Mode_RequestLearn(); break;                      /* (re)learn    */
    case 4: Protect_Clear(); break;
    case 5: {                                                /* throttle     */
      uint16_t pm = (uint16_t)(d[1] | (d[2] << 8));
      if (pm > 1000u) pm = 1000u;
      g_can_throttle = (float)pm / 1000.0f;
      /* Present the legacy throttle as a forward, drive-allowed vehicle
       * command so the shared CAN-mode drive path treats it the same. */
      g_veh_allow = 1u; g_veh_gear = 1u; g_veh_brake = 0u;
      s_veh_timeout_ms = CAN_CMD_TIMEOUT_MS;
      g_can_cmd_stamp = HAL_GetTick();
    } break;
    case 6: Mode_Set((op_mode_t)d[1]); break;                /* select mode  */
    default: break;
  }
}

/* --- TX ------------------------------------------------------------------ */

static void veh_send_status(void)
{
  uint8_t d[8] = {0};
  uint8_t is_right = (g_board_side == BOARD_SIDE_RIGHT) ? 1u : 0u;

  /* electrical Hz -> wheel mechanical rpm (signed, vehicle-forward +). The
   * current loop is pole-pair agnostic; Pn is only needed for this report. */
  int32_t rpm = (int32_t)(g_hall_speed_hz * 60.0f / (float)MOTOR_POLE_PAIRS
                          * (float)Board_DirSign());
  if (rpm > 32000) rpm = 32000; else if (rpm < -32000) rpm = -32000;
  int16_t r = (int16_t)rpm;

  uint8_t run    = (Motor_IsEnabled() && g_foc_mode == FOC_MODE_CLOSED) ? 1u : 0u;
  uint8_t edgeok = Hall_IsCalibrated() ? 1u : 0u;
  uint8_t nfok   = Protect_Ok() ? 1u : 0u;
  uint8_t recent = Can_VehFresh();

  if (is_right) {
    /* foc2 health bits + rpm in the [4:5] slot */
    d[0] = (uint8_t)((run ? 0x02u : 0u) | (edgeok ? 0x08u : 0u) |
                     (nfok ? 0x20u : 0u) | (recent ? 0x40u : 0u));
    d[4] = (uint8_t)(r & 0xFF); d[5] = (uint8_t)((r >> 8) & 0xFF);
  } else {
    /* foc1 health bits + rpm in the [2:3] slot */
    d[0] = (uint8_t)((run ? 0x01u : 0u) | (edgeok ? 0x04u : 0u) |
                     (nfok ? 0x10u : 0u) | (recent ? 0x40u : 0u));
    d[2] = (uint8_t)(r & 0xFF); d[3] = (uint8_t)((r >> 8) & 0xFF);
  }
  d[1] = s_veh_seq++;
  d[6] = (uint8_t)((g_veh_brake ? 0x02u : 0u) | (g_veh_allow ? 0x01u : 0u));
  d[7] = (uint8_t)(0x80u | (g_veh_gear & 0x0Fu));   /* valid + last gear */
  BspCan_Send(is_right ? CAN_ID_VEH_STATUS_R : CAN_ID_VEH_STATUS_L, d);
}

static void veh_send_telem(void)
{
  uint8_t d[8] = {0};
  int32_t ica = (int32_t)(g_ibus_a * 100.0f);       /* A -> cA (10mA/LSB) */
  if (ica > 32000) ica = 32000; else if (ica < -32000) ica = -32000;
  d[0] = (uint8_t)(g_vbus_mv & 0xFF);
  d[1] = (uint8_t)(g_vbus_mv >> 8);
  d[2] = (uint8_t)((int16_t)ica & 0xFF);
  d[3] = (uint8_t)(((int16_t)ica >> 8) & 0xFF);
  d[4] = s_veh_seq;                                 /* shared heartbeat */
  BspCan_Send((g_board_side == BOARD_SIDE_RIGHT) ? CAN_ID_VEH_TELEM_R
                                                 : CAN_ID_VEH_TELEM_L, d);
}

void Can_Task(void)
{
  static uint32_t last_st = 0, last_tl = 0;
  uint32_t id; uint8_t d[8];
  while (BspCan_Recv(&id, d))
  {
    if      (id == CAN_ID_VEH_DRIVE) handle_veh_drive(d);
    else if (id == CAN_ID_CMD)       handle_cmd(d);
  }
  uint32_t now = HAL_GetTick();
  if (now - last_st >= VEH_STATUS_PERIOD_MS) { last_st = now; veh_send_status(); }
  if (now - last_tl >= CAN_TELEM_PERIOD_MS)  { last_tl = now; veh_send_telem(); }
}

uint8_t Can_SelfTest(void)
{
  return BspCan_SelfTest(CAN_ID_CMD);
}
