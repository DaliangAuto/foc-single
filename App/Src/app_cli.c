/**
 ******************************************************************************
 * @file    app_cli.c
 * @brief   [L2/app] Command-table CLI: tokenizing parser (whole-word match,
 *          no prefix aliasing), help generated from the table.
 ******************************************************************************
 */
#include "app_cli.h"

#if APP_CLI_ENABLE

#include "app_main.h"
#include "app_config.h"
#include "app_drive.h"
#include "app_throttle.h"
#include "app_pot.h"
#include "app_can.h"
#include "bsp_uart.h"
#include "bsp_can.h"
#include "bsp_pins.h"
#include "bsp_pwm.h"
#include "bsp_adc.h"
#include "bsp_drv8323.h"
#include "bsp_flash.h"
#include "sys.h"
#include "motor.h"
#include "foc.h"
#include "foc_hall.h"
#include "foc_speed.h"
#include "foc_commission.h"
#include "scope.h"
#include "persist.h"
#include "protect.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define CLI_LINE_MAX 64
#define CLI_ARGC_MAX 6

static char     s_line[CLI_LINE_MAX];
static uint16_t s_len = 0;
static uint8_t  s_mon = 0;         /* periodic telemetry stream on/off */

void CLI_Printf(const char *fmt, ...)
{
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n > 0)
  {
    if (n > (int)sizeof(buf)) n = (int)sizeof(buf);
    BspUart_Write((const uint8_t *)buf, (uint16_t)n);
  }
}

uint16_t CLI_TxFree(void) { return BspUart_TxFree(); }

static void cli_log_sink(const char *msg) { CLI_Printf("%s", msg); }

/* ------------------------------------------------------------------ */
/* Command handlers                                                    */
/* ------------------------------------------------------------------ */
typedef struct
{
  const char *name;
  void (*fn)(int argc, char **argv);
  const char *help;
} cli_cmd_t;

static int argi(int argc, char **argv, int idx, int dflt)
{
  return (idx < argc) ? (int)strtol(argv[idx], 0, 10) : dflt;
}

static void cmd_ver(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("FOC_single (STM32G473 + DRV8323) - layered fw\r\n");
}

static void cmd_clk(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("SYSCLK = %lu Hz   HCLK = %lu Hz\r\n",
             (unsigned long)HAL_RCC_GetSysClockFreq(),
             (unsigned long)HAL_RCC_GetHCLKFreq());
}

static void cmd_pwm(int argc, char **argv)
{
  if (argc >= 2 && strcmp(argv[1], "on") == 0)
  {
    if (Motor_PwmEnable())
      CLI_Printf("PWM ENABLED (50%% zero-vector). ISR=%lu zero=%u/%u/%u\r\n",
                 (unsigned long)g_isr_cnt,
                 (unsigned)g_iz[0], (unsigned)g_iz[1], (unsigned)g_iz[2]);
    else
      CLI_Printf("enable blocked (fault/VBUS gate)\r\n");
  }
  else if (argc >= 2 && strcmp(argv[1], "off") == 0)
  {
    Motor_PwmDisable();
    CLI_Printf("PWM disabled, gates forced low.\r\n");
  }
  else CLI_Printf("usage: pwm on|off\r\n");
}

static void cmd_cal(int argc, char **argv)
{
  (void)argc; (void)argv;
  if (!Motor_IsEnabled())
  {
    CLI_Printf("enable PWM first ('pwm on')\r\n");
  }
  else
  {
    Motor_CalibrateZero();
    CLI_Printf("current zero offsets = %u / %u / %u\r\n",
               (unsigned)g_iz[0], (unsigned)g_iz[1], (unsigned)g_iz[2]);
  }
}

static void cmd_isr(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("ISR=%lu  inj raw=%u/%u/%u  zero=%u/%u/%u  en=%u\r\n",
             (unsigned long)g_isr_cnt,
             (unsigned)g_inj_raw[0], (unsigned)g_inj_raw[1], (unsigned)g_inj_raw[2],
             (unsigned)g_iz[0], (unsigned)g_iz[1], (unsigned)g_iz[2],
             (unsigned)Motor_IsEnabled());
}

static void cmd_spin(int argc, char **argv)
{
  if (argc >= 3)
  {
    int hz = argi(argc, argv, 1, 0);
    int mg = argi(argc, argv, 2, 0);
    if (mg < 0) mg = 0;
    if (mg > 150) mg = 150;        /* hard cap 0.150 modulation */
    if (!Motor_IsEnabled() && !Motor_PwmEnable()) { CLI_Printf("enable blocked (fault/VBUS gate)\r\n"); return; }
    FOC_SetOpenLoop((float)hz, (float)mg / 1000.0f);
    Board_KickWatchdog();
    CLI_Printf("open-loop spin: %d Hz elec, mag %d milli (auto-stop %us)\r\n",
               hz, mg, (unsigned)(SPIN_WATCHDOG_MS / 1000u));
  }
  else CLI_Printf("usage: spin <hz> <mag_milli 0..150>\r\n");
}

static void cmd_stop(int argc, char **argv)
{
  (void)argc; (void)argv;
  App_SetDrive(0);       /* also disengage the drive path - otherwise a held
                            throttle/pot re-enables the motor next loop */
  FOC_Stop();
  BspPwm_SetDuty(BSP_PWM_HALF, BSP_PWM_HALF, BSP_PWM_HALF);
  Motor_PwmDisable();
  CLI_Printf("STOP: drive off, PWM off, gates safe ('drive on' to re-engage)\r\n");
}

static void cmd_hseen(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("hall states seen:");
  for (uint8_t s = 1; s <= 6; s++)
  {
    if (g_hall_seen & (1u << s)) CLI_Printf(" %u", (unsigned)s);
  }
  if (g_hall_seen & ((1u << 0) | (1u << 7)))
  {
    CLI_Printf("  [INVALID 0/7 seen!]");
  }
  CLI_Printf("  (mask 0x%02X)\r\n", (unsigned)g_hall_seen);
  g_hall_seen = 0;
}

static void cmd_thr(int argc, char **argv)
{
  (void)argc; (void)argv;
  uint16_t mn, mx; Throttle_GetAnalogRange(&mn, &mx);
  CLI_Printf("throttle: araw=%u duty=%u pm src=%u out=%u pm  cal=%u..%u  (drive %s)\r\n",
             (unsigned)g_thr_araw, (unsigned)g_thr_duty_pm, (unsigned)g_thr_src,
             (unsigned)g_thr_out_pm, (unsigned)mn, (unsigned)mx, g_drive_on ? "ON" : "off");
  uint32_t hi, pe, age, ed; Throttle_GetPwmRaw(&hi, &pe, &age, &ed);
  uint8_t rc; uint16_t pwlo, pwhi; Throttle_GetPwmCal(&rc, &pwlo, &pwhi);
  CLI_Printf("  pwm-raw: high=%lu us period=%lu us age=%lu ms edges=%lu\r\n",
             (unsigned long)hi, (unsigned long)pe, (unsigned long)age, (unsigned long)ed);
  CLI_Printf("  pwm-dec: %s  pw-cal=%u..%u us (thrmin/thrmax to set)\r\n",
             rc ? "RC pulse-width" : "duty-cycle", (unsigned)pwlo, (unsigned)pwhi);
}

static void cmd_din(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("inputs: DIR=%u MODE=%u BRAKE=%u (1=active)\r\n",
             (unsigned)g_in_dir, (unsigned)g_in_mode, (unsigned)g_in_brake);
}

/* Dissipative dynamic brake: 'brake' shows state; 'brake on|off' is a bench
 * test (force / release the low-side short); 'brake max <ehz>' sets the engage
 * speed ceiling. On a wired system the BRAKE input drives this automatically. */
static void cmd_brake(int argc, char **argv)
{
  if (argc >= 2)
  {
    if (strcmp(argv[1], "on") == 0)
    {
      if (!Hall_IsCalibrated()) { CLI_Printf("not calibrated - run 'learn' first\r\n"); return; }
      if (!Motor_IsEnabled() && !Motor_PwmEnable()) { CLI_Printf("enable blocked (fault/VBUS/speed gate)\r\n"); return; }
      Speed_Stop();
      FOC_SetBrake();
      CLI_Printf("dynamic brake ENGAGED (3-phase low-side short)\r\n");
      return;
    }
    if (strcmp(argv[1], "off") == 0)
    {
      FOC_Stop(); Motor_PwmDisable();
      CLI_Printf("brake released (idle)\r\n");
      return;
    }
    if (strcmp(argv[1], "max") == 0 && argc >= 3)
    {
      g_brake_max_ehz = (float)argi(argc, argv, 2, (int)g_brake_max_ehz);
    }
  }
  CLI_Printf("brake: mode=%s  max=%d eHz  spd=%d eHz  in=%u  Ibrk~%d mA\r\n",
             (g_foc_mode == FOC_MODE_BRAKE) ? "SHORT" : "off",
             (int)g_brake_max_ehz, (int)g_hall_speed_hz,
             (unsigned)g_in_brake, (int)(g_iq_meas * 1000.0f));
}

static void cmd_drive(int argc, char **argv)
{
  if (argc >= 2 && strcmp(argv[1], "on") == 0)
  { App_SetDrive(1); CLI_Printf("drive ON (throttle->torque)\r\n"); }
  else if (argc >= 2 && strcmp(argv[1], "off") == 0)
  { App_SetDrive(0); CLI_Printf("drive off\r\n"); }
  else CLI_Printf("usage: drive on|off\r\n");
}

static void cmd_simthr(int argc, char **argv)
{
  if (argc >= 2)
  {
    int pm = argi(argc, argv, 1, -1);
    Throttle_Sim(pm);
    CLI_Printf("sim throttle=%d pm (-1=off)\r\n", pm);
  }
  else CLI_Printf("usage: simthr <permille | -1>\r\n");
}

static void cmd_iqmax(int argc, char **argv)
{
  if (argc >= 2)
  {
    int ma = argi(argc, argv, 1, 0);
    if (ma < 0) ma = 0;
    if (ma > 30000) ma = 30000;   /* 400W motor: allow up to ~28A (OC 55A) */
    g_iq_max_ma = (uint16_t)ma;
    CLI_Printf("iq_max=%u mA\r\n", (unsigned)g_iq_max_ma);
  }
  else CLI_Printf("usage: iqmax <ma>\r\n");
}

static void cmd_thrcal(int argc, char **argv)
{
  if (argc >= 3)
  {
    int mn = argi(argc, argv, 1, 0), mx = argi(argc, argv, 2, 0);
    Throttle_SetAnalogRange((uint16_t)mn, (uint16_t)mx);
    CLI_Printf("thr range %d..%d raw\r\n", mn, mx);
  }
  else CLI_Printf("usage: thrcal <min_raw> <max_raw>\r\n");
}

/* Live-capture endpoints: release the throttle -> thrmin; press full -> thrmax;
 * then 'save'. No need to read and re-type raw values. */
static void cmd_thrmin(int argc, char **argv)
{
  (void)argc; (void)argv;
  if (Throttle_CalMin())
  {
    uint8_t rc; uint16_t lo, hi; Throttle_GetPwmCal(&rc, &lo, &hi);
    CLI_Printf("thr min captured (PWM) -> pw-cal=%u..%u us  ('save' to keep)\r\n",
               (unsigned)lo, (unsigned)hi);
  }
  else
  {
    uint16_t mn, mx; Throttle_GetAnalogRange(&mn, &mx);
    CLI_Printf("thr min captured (analog) -> cal=%u..%u raw  ('save' to keep)\r\n",
               (unsigned)mn, (unsigned)mx);
  }
}

static void cmd_thrmax(int argc, char **argv)
{
  (void)argc; (void)argv;
  if (Throttle_CalMax())
  {
    uint8_t rc; uint16_t lo, hi; Throttle_GetPwmCal(&rc, &lo, &hi);
    CLI_Printf("thr max captured (PWM) -> pw-cal=%u..%u us  ('save' to keep)\r\n",
               (unsigned)lo, (unsigned)hi);
  }
  else
  {
    uint16_t mn, mx; Throttle_GetAnalogRange(&mn, &mx);
    CLI_Printf("thr max captured (analog) -> cal=%u..%u raw  ('save' to keep)\r\n",
               (unsigned)mn, (unsigned)mx);
  }
}

static void cmd_mode(int argc, char **argv)
{
  if (argc >= 2)
  {
    op_mode_t m = MODE_COUNT;
    if      (strcmp(argv[1], "idle")   == 0) m = MODE_IDLE;
    else if (strcmp(argv[1], "learn")  == 0) m = MODE_LEARN;
    else if (strcmp(argv[1], "pwm")    == 0) m = MODE_RUN_PWM;
    else if (strcmp(argv[1], "analog") == 0) m = MODE_RUN_ANALOG;
    else if (strcmp(argv[1], "pot")    == 0) m = MODE_RUN_POT;
    else if (strcmp(argv[1], "can")    == 0) m = MODE_RUN_CAN;
    if (m == MODE_COUNT) CLI_Printf("modes: idle learn pwm analog pot can\r\n");
    else if (Mode_Set(m)) CLI_Printf("mode -> %s\r\n", Mode_Name(m));
  }
  else
  {
    CLI_Printf("mode=%s  drive=%s  calibrated=%u  learn=%u\r\n",
               Mode_Name((op_mode_t)g_op_mode), g_drive_on ? "on" : "off",
               (unsigned)Hall_IsCalibrated(), (unsigned)g_learn_state);
  }
}

static void cmd_pot(int argc, char **argv)
{
  (void)argc; (void)argv;
  uint16_t mn, mx; Pot_GetRange(&mn, &mx);
  CLI_Printf("pot: raw=%u out=%u pm  cal=%u..%u\r\n",
             (unsigned)g_pot_raw, (unsigned)g_pot_out_pm, (unsigned)mn, (unsigned)mx);
}

static void cmd_potcal(int argc, char **argv)
{
  if (argc >= 3)
  {
    int mn = argi(argc, argv, 1, 0), mx = argi(argc, argv, 2, 0);
    Pot_SetRange((uint16_t)mn, (uint16_t)mx);
    CLI_Printf("pot range %d..%d raw\r\n", mn, mx);
  }
  else CLI_Printf("usage: potcal <min_raw> <max_raw>\r\n");
}

/* Live-capture endpoints: knob to zero -> potmin; knob to full -> potmax;
 * then 'save'. Zero end may read higher than full (inverted) - that's fine. */
static void cmd_potmin(int argc, char **argv)
{
  (void)argc; (void)argv;
  Pot_CalMin();
  uint16_t mn, mx; Pot_GetRange(&mn, &mx);
  CLI_Printf("pot min captured -> cal=%u..%u raw  ('save' to keep)\r\n",
             (unsigned)mn, (unsigned)mx);
}

static void cmd_potmax(int argc, char **argv)
{
  (void)argc; (void)argv;
  Pot_CalMax();
  uint16_t mn, mx; Pot_GetRange(&mn, &mx);
  CLI_Printf("pot max captured -> cal=%u..%u raw  ('save' to keep)\r\n",
             (unsigned)mn, (unsigned)mx);
}

static void cmd_txdrop(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("cli tx drops = %lu\r\n", (unsigned long)g_uart_tx_drop);
}

static void cmd_can(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("CAN tx=%lu rx=%lu err=%lu\r\n",
             (unsigned long)g_can_tx, (unsigned long)g_can_rx, (unsigned long)g_can_err);
}

/* Wheel identity (left/right). Selects drive direction sign + status/telemetry
 * CAN IDs. Runtime + persisted: 'side right' then 'save'. */
static void cmd_side(int argc, char **argv)
{
  if (argc >= 2)
  {
    if      (strcmp(argv[1], "left")  == 0) g_board_side = BOARD_SIDE_LEFT;
    else if (strcmp(argv[1], "right") == 0) g_board_side = BOARD_SIDE_RIGHT;
    else { CLI_Printf("usage: side left|right\r\n"); return; }
  }
  uint8_t r = (g_board_side == BOARD_SIDE_RIGHT) ? 1u : 0u;
  CLI_Printf("side=%s dir=%+d status=0x%03X telem=0x%03X ('save' to persist)\r\n",
             r ? "right" : "left", (int)Board_DirSign(),
             (unsigned)(r ? CAN_ID_VEH_STATUS_R : CAN_ID_VEH_STATUS_L),
             (unsigned)(r ? CAN_ID_VEH_TELEM_R  : CAN_ID_VEH_TELEM_L));
}

static void cmd_prot(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("state=%u fault=0x%X warn=0x%X vbus=%u mV\r\n",
             (unsigned)g_sys_state, (unsigned)g_fault, (unsigned)g_warn,
             (unsigned)g_vbus_mv);
  CLI_Printf("  UVf=%u OVf=%u UVw=%u OVw=%u mV  OC=%u cnt\r\n",
             (unsigned)g_uv_fault_mv, (unsigned)g_ov_fault_mv,
             (unsigned)g_uv_warn_mv, (unsigned)g_ov_warn_mv, (unsigned)g_oc_trip_cnt);
  CLI_Printf("  safe-state: %s (ASC-high/freewheel-low)\r\n",
             g_asc_active ? "ASC SHORT" : "freewheel");
}

/* ASC safe-state thresholds (peak-BEMF per-unit of Vbus) + live bemf_pu. */
static void cmd_ascpu(int argc, char **argv)
{
  if (argc >= 2) g_asc_engage_pu  = (float)argi(argc, argv, 1, 500) / 1000.0f;
  if (argc >= 3) g_asc_release_pu = (float)argi(argc, argv, 2, 400) / 1000.0f;
  float vb = (float)g_vbus_mv * 0.001f;
  float w  = g_hall_omega; if (w < 0.0f) w = -w;
  float bemf = (vb > 5.0f) ? w * g_flux_wb / vb : 0.0f;
  CLI_Printf("ascpu: engage=%d rel=%d milli-pu  now bemf_pu=%d milli  ASC=%u\r\n",
             (int)(g_asc_engage_pu * 1000.0f), (int)(g_asc_release_pu * 1000.0f),
             (int)(bemf * 1000.0f), (unsigned)g_asc_active);
}

static void cmd_clear(int argc, char **argv)
{
  (void)argc; (void)argv;
  Protect_Clear();
  CLI_Printf("clear -> fault=0x%X\r\n", (unsigned)g_fault);
}

static void cmd_therm(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("therm=%d  iq_cont=%d mA  iq_limit=%d mA\r\n",
             (int)g_therm, (int)(g_iq_cont * 1000.0f), (int)(g_iq_limit * 1000.0f));
}

static void cmd_save(int argc, char **argv)
{
  (void)argc; (void)argv;
  uint8_t r = Persist_Save();
  CLI_Printf("save: %s (err=%u hal=0x%lX)\r\n", r ? "OK" : "FAILED",
             (unsigned)g_flash_err, (unsigned long)g_flash_hal);
  CLI_Printf("  optr=0x%lX bank=%lu page=%lu postErase=0x%lX\r\n",
             (unsigned long)g_flash_optr, (unsigned long)g_flash_bank,
             (unsigned long)g_flash_page, (unsigned long)g_flash_postera);
}

static void cmd_ovset(int argc, char **argv)
{
  if (argc >= 2) { g_ov_fault_mv = (uint16_t)argi(argc, argv, 1, 0); CLI_Printf("OVf=%u mV\r\n", (unsigned)g_ov_fault_mv); }
  else CLI_Printf("usage: ovset <mv>\r\n");
}

static void cmd_ocset(int argc, char **argv)
{
  if (argc >= 2) { g_oc_trip_cnt = (uint16_t)argi(argc, argv, 1, 0); CLI_Printf("OC=%u cnt\r\n", (unsigned)g_oc_trip_cnt); }
  else CLI_Printf("usage: ocset <cnt>\r\n");
}

static void cmd_cloff(int argc, char **argv)
{
  if (argc >= 2)
  {
    int deg = argi(argc, argv, 1, 0);
    g_cl_offset_rad = (float)deg * 0.01745329f;
    CLI_Printf("cl angle offset = %d deg\r\n", deg);
  }
  else CLI_Printf("usage: cloff <deg>\r\n");
}

static void cmd_hspd(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("hall state=%u dir=%d delta=%u tk speed=%d eHz edges=%lu\r\n",
             (unsigned)g_hall_state, (int)g_hall_dir, (unsigned)g_hall_delta,
             (int)g_hall_speed_hz, (unsigned long)g_hall_edges);
}

static void cmd_scarm(int argc, char **argv)
{
  int d = argi(argc, argv, 1, 1);
  if (d < 1) d = 1;
  Scope_Arm((uint16_t)d);
  CLI_Printf("scope armed: decim=%d window=%d ms\r\n", d, (d * 1000) / 20);
}

static void cmd_scst(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("scope: busy=%u count=%u\r\n",
             (unsigned)Scope_Busy(), (unsigned)Scope_Count());
}

static void cmd_scope(int argc, char **argv)
{
  (void)argc; (void)argv;
  uint16_t n = Scope_Count();
  CLI_Printf("scope n=%u decim=%u dt_us=%u\r\n",
             (unsigned)n, (unsigned)Scope_Decim(), (unsigned)(50u * Scope_Decim()));
  CLI_Printf("i,id_ma,iq_ma,iqref_ma,vd_m,vq_m,th_ddeg\r\n");
  for (uint16_t i = 0; i < n; i++)
  {
    /* pace: enqueue a line only when it fits, keep supervision alive */
    while (CLI_TxFree() < 64u) { Board_ServiceDuringBlocking(); }
    CLI_Printf("%u,%d,%d,%d,%d,%d,%d\r\n", (unsigned)i,
               (int)Scope_Data(0)[i], (int)Scope_Data(1)[i], (int)Scope_Data(2)[i],
               (int)Scope_Data(3)[i], (int)Scope_Data(4)[i], (int)Scope_Data(5)[i]);
  }
  CLI_Printf("scope end\r\n");
}

static void cmd_dcomp(int argc, char **argv)
{
  if (argc >= 2) g_delay_comp = (float)argi(argc, argv, 1, 0) / 1000.0f;
  CLI_Printf("delay comp = %d milli-periods\r\n", (int)(g_delay_comp * 1000.0f));
}

static void cmd_dtcomp(int argc, char **argv)
{
  if (argc >= 2)
  {
    int m = argi(argc, argv, 1, 0);
    if (m < -15) m = -15;
    if (m > 15)  m = 15;
    g_dt_comp = (float)m / 1000.0f;
  }
  CLI_Printf("deadtime comp = %d milli-duty\r\n", (int)(g_dt_comp * 1000.0f));
}

static void cmd_ibus(int argc, char **argv)
{
  if (argc >= 2)
  {
    int ma = argi(argc, argv, 1, 0);
    if (ma > 0) g_ibus_limit_a = (float)ma / 1000.0f;
  }
  CLI_Printf("ibus = %d mA (est), foldback limit = %d mA\r\n",
             (int)(g_ibus_a * 1000.0f), (int)(g_ibus_limit_a * 1000.0f));
}

static void cmd_iqslew(int argc, char **argv)
{
  if (argc >= 2) { int a = argi(argc, argv, 1, 0); if (a > 0) g_iq_slew    = (float)a / FOC_PWM_HZ; }
  if (argc >= 3) { int a = argi(argc, argv, 2, 0); if (a > 0) g_iq_slew_dn = (float)a / FOC_PWM_HZ; }
  CLI_Printf("iq slew: up=%d down=%d A/s\r\n",
             (int)(g_iq_slew * FOC_PWM_HZ), (int)(g_iq_slew_dn * FOC_PWM_HZ));
}

static void cmd_hcorr(int argc, char **argv)
{
  if (argc >= 2)
  {
    int m = argi(argc, argv, 1, 0);
    if (m < 0) m = 0;
    if (m > 1000) m = 1000;
    g_hall_corr = (float)m / 1000.0f;
  }
  CLI_Printf("hall edge phase-correct gain = %d milli\r\n",
             (int)(g_hall_corr * 1000.0f));
}

static void cmd_haff(int argc, char **argv)
{
  if (argc >= 2)
  {
    int m = argi(argc, argv, 1, 1000);
    if (m < 0) m = 0;
    if (m > 2000) m = 2000;
    g_hall_accel_ff = (float)m / 1000.0f;
  }
  CLI_Printf("hall accel-FF gain = %d milli  (accel=%d rad/s2 omega=%d mrad/s)\r\n",
             (int)(g_hall_accel_ff * 1000.0f), (int)g_hall_accel,
             (int)(g_hall_omega * 1000.0f));
}

static void cmd_hnavg(int argc, char **argv)
{
  if (argc >= 2)
  {
    int n = argi(argc, argv, 1, g_hall_navg);
    if (n < 1) n = 1;
    if (n > 6) n = 6;
    g_hall_navg = (uint8_t)n;
  }
  CLI_Printf("hall omega avg depth = %u edges  (omega=%d mrad/s speed=%d eHz)\r\n",
             (unsigned)g_hall_navg, (int)(g_hall_omega * 1000.0f),
             (int)g_hall_speed_hz);
}

static void cmd_learn(int argc, char **argv)
{
  (void)argc; (void)argv;
  /* full motor commission; runs in the main-loop mode task, not here */
  Mode_RequestLearn();
  CLI_Printf("learn requested (runs now; keep shaft free)\r\n");
}

static void cmd_calibol(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("open-loop hall calibration (both dirs, ~4s)...\r\n");
  uint8_t ok = Hall_CalibrateOpenLoop(0.06f);
  CLI_Printf("calibol %s, offset=%d deg\r\n", ok ? "OK" : "FAILED",
             (int)(g_cl_offset_rad * 57.2958f));
  if (ok) CLI_Printf("save %s\r\n", Persist_Save() ? "OK" : "FAILED");
}

static void cmd_hmap(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("calibrated=%u  angle[1..6] deg:", (unsigned)Hall_IsCalibrated());
  for (uint8_t s = 1; s <= 6; s++)
    CLI_Printf(" %d", (int)(g_hall_angle[s] * 57.2958f));
  CLI_Printf("\r\n");
}

static void cmd_rl(int argc, char **argv)
{
  (void)argc; (void)argv;
  if (g_fault) { CLI_Printf("rl: faulted, clear first\r\n"); return; }
  float R, L;
  if (Commission_MeasureRL(&R, &L))
    CLI_Printf("RL: R=%d mOhm L=%d uH -> kp=%d m ki=%d (bw %dHz)\r\n",
               (int)(R * 1000.0f), (int)(L * 1.0e6f),
               (int)(g_kp * 1000.0f), (int)g_ki, (int)FOC_IBW_HZ);
  else
    CLI_Printf("rl: measurement failed\r\n");
}

static void cmd_cl(int argc, char **argv)
{
  /* direct hall-commutated closed loop - starts from standstill, updates
   * torque seamlessly if already running ('clc' is a legacy alias) */
  if (argc >= 2)
  {
    int iq = argi(argc, argv, 1, 0);
    if (!Hall_IsCalibrated()) { CLI_Printf("not calibrated - run 'learn' first\r\n"); return; }
    if (!Motor_IsEnabled() && !Motor_PwmEnable()) { CLI_Printf("enable blocked (fault/VBUS gate)\r\n"); return; }
    Speed_Stop();   /* cl is pure torque: take the speed loop out of the loop
                     * (else a prior 'spd' leaves the outer loop overriding Iq) */
    if (g_foc_mode == FOC_MODE_CLOSED)
    {
      FOC_UpdateTorque((float)iq / 1000.0f); /* seamless keep-alive */
      CLI_Printf("cl update: Iq*=%d mA\r\n", iq);
    }
    else
    {
      FOC_SetClosed((float)iq / 1000.0f);
      CLI_Printf("closed-loop (direct start): Iq*=%d mA\r\n", iq);
    }
    Board_KickWatchdog();
  }
  else CLI_Printf("usage: cl <iq_ma>\r\n");
}

static void cmd_spd(int argc, char **argv)
{
  if (argc >= 2)
  {
    int ehz = argi(argc, argv, 1, 0);
    if (!Hall_IsCalibrated()) { CLI_Printf("not calibrated - run 'learn' first\r\n"); return; }
    if (!Motor_IsEnabled() && !Motor_PwmEnable()) { CLI_Printf("enable blocked (fault/VBUS gate)\r\n"); return; }
    if (g_foc_mode != FOC_MODE_CLOSED) FOC_SetClosed(0.0f);
    Speed_SetRef((float)ehz);
    Board_KickWatchdog();
    CLI_Printf("speed loop: ref=%d eHz\r\n", ehz);
  }
  else
  {
    CLI_Printf("speed: active=%u ref=%d fb=%d eHz  iq*=%d mA\r\n",
               (unsigned)g_spd_active, (int)g_spd_ref_hz, (int)g_spd_fb_hz,
               (int)(g_iq_ref * 1000.0f));
  }
}

static void cmd_spi(int argc, char **argv)
{
  if (argc >= 3)
  {
    g_spd_kp = (float)argi(argc, argv, 1, 0) / 1000.0f;
    g_spd_ki = (float)argi(argc, argv, 2, 0) / 1000.0f;
  }
  CLI_Printf("speed gains: kp=%d ki=%d milli (A per eHz / A per eHz*s)\r\n",
             (int)(g_spd_kp * 1000.0f), (int)(g_spd_ki * 1000.0f));
}

static void cmd_srcmap(int argc, char **argv)
{
  if (argc >= 2)
  {
    if      (strcmp(argv[1], "torque") == 0) g_srcmap_speed = 0;
    else if (strcmp(argv[1], "speed")  == 0) g_srcmap_speed = 1;
    else { CLI_Printf("usage: srcmap torque|speed\r\n"); return; }
  }
  CLI_Printf("command mapping = %s (full cmd -> %s)\r\n",
             g_srcmap_speed ? "speed" : "torque",
             g_srcmap_speed ? "120 eHz" : "iqmax");
}

static void cmd_iq(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("mode=%u theta=%d deg\r\n", (unsigned)g_foc_mode, (int)(g_theta * 57.2958f));
  CLI_Printf("  Id %d/%d mA  Iq %d/%d mA (meas/ref)\r\n",
             (int)(g_id_meas * 1000.0f), (int)(g_id_ref * 1000.0f),
             (int)(g_iq_meas * 1000.0f), (int)(g_iq_ref * 1000.0f));
  CLI_Printf("  Vd %d Vq %d milli  Kp %d Ki %d milli\r\n",
             (int)(g_vd * 1000.0f), (int)(g_vq * 1000.0f),
             (int)(g_kp * 1000.0f), (int)(g_ki * 1000.0f));
  CLI_Printf("  flux=%d uWb  ibus=%d mA\r\n",
             (int)(g_flux_wb * 1e6f), (int)(g_ibus_a * 1000.0f));
}

static void cmd_idq(int argc, char **argv)
{
  if (argc >= 3)
  {
    int id = argi(argc, argv, 1, 0), iq = argi(argc, argv, 2, 0);
    if (!Motor_IsEnabled() && !Motor_PwmEnable()) { CLI_Printf("enable blocked (fault/VBUS gate)\r\n"); return; }
    FOC_SetCurrentFixed((float)id / 1000.0f, (float)iq / 1000.0f);
    Board_KickWatchdog();
    CLI_Printf("current(fixed angle): Id*=%d mA Iq*=%d mA\r\n", id, iq);
  }
  else CLI_Printf("usage: idq <id_ma> <iq_ma>\r\n");
}

static void cmd_if(int argc, char **argv)
{
  if (argc >= 3)
  {
    int hz = argi(argc, argv, 1, 0), iq = argi(argc, argv, 2, 0);
    if (!Motor_IsEnabled() && !Motor_PwmEnable()) { CLI_Printf("enable blocked (fault/VBUS gate)\r\n"); return; }
    FOC_SetIf((float)hz, (float)iq / 1000.0f);
    Board_KickWatchdog();
    CLI_Printf("I-f mode: %d Hz, Iq*=%d mA (Id*=0)\r\n", hz, iq);
  }
  else CLI_Printf("usage: if <hz> <iq_ma>\r\n");
}

static void cmd_pi(int argc, char **argv)
{
  if (argc >= 3)
  {
    int kp = argi(argc, argv, 1, 0), ki = argi(argc, argv, 2, 0);
    FOC_SetGains((float)kp / 1000.0f, (float)ki / 1000.0f);
    CLI_Printf("gains: Kp=%d Ki=%d milli\r\n", kp, ki);
  }
  else CLI_Printf("usage: pi <kp_milli> <ki_milli>\r\n");
}

static void cmd_vbus(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("VBUS = %u mV  (raw %u, %uS platform)\r\n",
             (unsigned)g_vbus_mv, (unsigned)g_vbus_raw, (unsigned)g_cells);
}

static void cmd_iabc(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("Iabc raw = %u / %u / %u\r\n",
             (unsigned)g_ia_raw, (unsigned)g_ib_raw, (unsigned)g_ic_raw);
  CLI_Printf("Iabc mA  = %d / %d / %d (zero=%u/%u/%u)\r\n",
             (int)(ADC_PhaseAmps(g_ia_raw, g_iz[0]) * 1000.0f),
             (int)(ADC_PhaseAmps(g_ib_raw, g_iz[1]) * 1000.0f),
             (int)(ADC_PhaseAmps(g_ic_raw, g_iz[2]) * 1000.0f),
             (unsigned)g_iz[0], (unsigned)g_iz[1], (unsigned)g_iz[2]);
}

static void cmd_hall(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("Hall state = %u %s\r\n", (unsigned)g_hall,
             (g_hall == 0 || g_hall == 7) ? "(INVALID!)" : "(ok)");
}

static void cmd_mon(int argc, char **argv)
{
  (void)argc; (void)argv;
  s_mon ^= 1u;
  CLI_Printf("telemetry stream %s\r\n", s_mon ? "ON" : "OFF");
}

static void cmd_drv(int argc, char **argv)
{
  (void)argc; (void)argv;
  static const char *names[7] = {
    "0x00 FAULT_STAT1", "0x01 VGS_STAT2  ", "0x02 DRIVER_CTRL",
    "0x03 GATE_HS    ", "0x04 GATE_LS    ", "0x05 OCP_CTRL   ",
    "0x06 CSA_CTRL   "
  };
  CLI_Printf("--- DRV8323 registers ---\r\n");
  for (uint8_t a = 0; a <= DRV_REG_CSA_CTRL; a++)
  {
    CLI_Printf("  %s = 0x%03X\r\n", names[a], DRV_ReadReg(a));
  }
}

static void cmd_fault(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("nFAULT pin = %d (1 = no fault)\r\n",
             (int)HAL_GPIO_ReadPin(DRV_NFAULT_PORT, DRV_NFAULT_PIN));
  CLI_Printf("FAULT_STAT1 = 0x%03X   VGS_STAT2 = 0x%03X\r\n",
             DRV_ReadReg(DRV_REG_FAULT_STAT1),
             DRV_ReadReg(DRV_REG_FAULT_STAT2));
}

static void cmd_help(int argc, char **argv);   /* fwd decl (uses the table) */

/* Whole-word matched command table ('clk' can never be eaten by 'cl'). */
static const cli_cmd_t s_cmds[] = {
  /* modes / drive */
  { "mode",      cmd_mode,      "mode [idle|learn|pwm|analog|pot|can]" },
  { "learn",     cmd_learn,     "commission motor (zero+map+R/L+gains+save)" },
  { "calib",     cmd_learn,     "alias of learn" },
  { "drive",     cmd_drive,     "drive on|off - master enable" },
  { "iqmax",     cmd_iqmax,     "iqmax <ma> - drive torque cap" },
  /* closed loop / tests */
  { "cl",        cmd_cl,        "cl <iq_ma> - closed-loop torque (direct start)" },
  { "clc",       cmd_cl,        "alias of cl" },
  { "spd",       cmd_spd,       "spd [ehz] - speed loop set/status" },
  { "spi",       cmd_spi,       "spi <kp_m> <ki_m> - speed-loop gains" },
  { "srcmap",    cmd_srcmap,    "srcmap torque|speed - command mapping" },
  { "idq",       cmd_idq,       "idq <id> <iq> - fixed-angle current" },
  { "if",        cmd_if,        "if <hz> <iq> - I-f current spin" },
  { "spin",      cmd_spin,      "spin <hz> <mag> - open-loop voltage" },
  { "stop",      cmd_stop,      "stop motor, gates safe" },
  /* tuning */
  { "pi",        cmd_pi,        "pi <kp_m> <ki_m> - current-loop gains" },
  { "cloff",     cmd_cloff,     "cloff <deg> - commutation offset" },
  { "hcorr",     cmd_hcorr,     "hcorr <milli> - hall edge correction" },
  { "hnavg",     cmd_hnavg,     "hnavg [1..6] - omega moving-avg depth" },
  { "haff",      cmd_haff,      "haff [milli] - omega accel feed-forward gain" },
  { "dcomp",     cmd_dcomp,     "dcomp <milli> - delay compensation" },
  { "dtcomp",    cmd_dtcomp,    "dtcomp <milli> - deadtime compensation" },
  { "ibus",      cmd_ibus,      "ibus [ma] - bus current est / foldback limit" },
  { "iqslew",    cmd_iqslew,    "iqslew <up> [down] - Iq accel/release ramp A/s" },
  /* commissioning */
  { "cal",       cmd_cal,       "current-zero calibration only" },
  { "calibol",   cmd_calibol,   "open-loop hall calibration (fallback)" },
  { "rl",        cmd_rl,        "measure R/L + autotune gains" },
  { "hmap",      cmd_hmap,      "hall angle map" },
  { "save",      cmd_save,      "persist calibration to flash" },
  /* sources */
  { "pot",       cmd_pot,       "pot telemetry" },
  { "potcal",    cmd_potcal,    "potcal <min> <max> raw range" },
  { "potmin",    cmd_potmin,    "potmin - capture pot zero endpoint" },
  { "potmax",    cmd_potmax,    "potmax - capture pot full endpoint" },
  { "thr",       cmd_thr,       "throttle telemetry" },
  { "thrcal",    cmd_thrcal,    "thrcal <min> <max> raw range" },
  { "thrmin",    cmd_thrmin,    "thrmin - capture throttle released endpoint" },
  { "thrmax",    cmd_thrmax,    "thrmax - capture throttle full endpoint" },
  { "simthr",    cmd_simthr,    "simthr <pm|-1> - simulated throttle" },
  { "din",       cmd_din,       "discrete inputs DIR/MODE/BRAKE" },
  { "brake",     cmd_brake,     "brake [on|off|max <ehz>] - dissipative dynamic brake" },
  /* telemetry */
  { "iq",        cmd_iq,        "current-loop state" },
  { "vbus",      cmd_vbus,      "bus voltage" },
  { "iabc",      cmd_iabc,      "phase currents" },
  { "hall",      cmd_hall,      "hall state" },
  { "hspd",      cmd_hspd,      "hall speed/dir/edges" },
  { "hseen",     cmd_hseen,     "hall states seen since last query" },
  { "isr",       cmd_isr,       "20kHz ISR + injected raw" },
  { "mon",       cmd_mon,       "toggle periodic telemetry stream" },
  { "clk",       cmd_clk,       "clock frequencies" },
  { "pwm",       cmd_pwm,       "pwm on|off - zero-vector PWM" },
  /* protection */
  { "prot",      cmd_prot,      "protection state + thresholds" },
  { "clear",     cmd_clear,     "clear latched fault" },
  { "therm",     cmd_therm,     "I2t state + live current limit" },
  { "ovset",     cmd_ovset,     "ovset <mv> - OV fault level" },
  { "ocset",     cmd_ocset,     "ocset <cnt> - OC trip counts" },
  { "ascpu",     cmd_ascpu,     "ascpu [eng] [rel] milli-pu - ASC safe-state thresholds" },
  { "fault",     cmd_fault,     "DRV fault registers" },
  { "drv",       cmd_drv,       "DRV8323 register dump" },
  /* scope */
  { "scarm",     cmd_scarm,     "scarm [decim] - arm on-board scope" },
  { "scst",      cmd_scst,      "scope status" },
  { "scope",     cmd_scope,     "dump scope CSV" },
  /* comms / misc */
  { "can",       cmd_can,       "CAN counters" },
  { "side",      cmd_side,      "side [left|right] - wheel identity (then 'save')" },
  { "txdrop",    cmd_txdrop,    "CLI TX drop counter" },
  { "ver",       cmd_ver,       "firmware version" },
  { "help",      cmd_help,      "this list" },
};
#define CLI_NCMDS  (sizeof(s_cmds) / sizeof(s_cmds[0]))

static void cmd_help(int argc, char **argv)
{
  (void)argc; (void)argv;
  CLI_Printf("commands:\r\n");
  for (unsigned i = 0; i < CLI_NCMDS; i++)
  {
    /* pace so the 1KB TX ring never overflows on this long listing */
    while (CLI_TxFree() < 64u) { Board_ServiceDuringBlocking(); }
    CLI_Printf("  %-9s %s\r\n", s_cmds[i].name, s_cmds[i].help);
  }
}

static void dispatch_line(char *line)
{
  char *argv[CLI_ARGC_MAX];
  int argc = 0;
  char *p = line;
  while (*p && argc < CLI_ARGC_MAX)
  {
    while (*p == ' ') *p++ = '\0';
    if (!*p) break;
    argv[argc++] = p;
    while (*p && *p != ' ') p++;
  }
  if (argc == 0) return;

  for (unsigned i = 0; i < CLI_NCMDS; i++)
  {
    if (strcmp(argv[0], s_cmds[i].name) == 0)
    {
      s_cmds[i].fn(argc, argv);
      return;
    }
  }
  CLI_Printf("unknown: '%s' (try 'help')\r\n", argv[0]);
}

/* ------------------------------------------------------------------ */
/* Line editing / polling                                              */
/* ------------------------------------------------------------------ */
static void process_char(uint8_t ch)
{
  if (ch == '\r' || ch == '\n')
  {
    CLI_Printf("\r\n");
    s_line[s_len] = '\0';
    if (s_len > 0)
    {
      dispatch_line(s_line);
    }
    s_len = 0;
    CLI_Printf("> ");
  }
  else if (ch == 0x08 || ch == 0x7F)   /* backspace / delete */
  {
    if (s_len > 0) { s_len--; CLI_Printf("\b \b"); }
  }
  else if (ch >= 0x20 && s_len < CLI_LINE_MAX - 1)
  {
    s_line[s_len++] = (char)ch;
    BspUart_Write(&ch, 1);              /* echo (queued, non-blocking) */
  }
}

void CLI_Init(void)
{
  BspUart_Init();
  g_sys_log_fn = cli_log_sink;   /* core-layer progress reports -> CLI */
}

void CLI_Poll(void)
{
  int16_t c;
  while ((c = BspUart_GetByte()) >= 0)
  {
    process_char((uint8_t)c);
  }
}

/* Rate-limited streams; called from the main loop. */
void CLI_Periodic(void)
{
  static uint32_t last = 0;
  if (!s_mon) return;
  uint32_t now = HAL_GetTick();
  if (now - last < 250u) return;
  last = now;
  CLI_Printf("VBUS %u mV | Iabc %u/%u/%u | hall %u\r\n",
             (unsigned)g_vbus_mv, (unsigned)g_ia_raw, (unsigned)g_ib_raw,
             (unsigned)g_ic_raw, (unsigned)g_hall);
}

#endif /* APP_CLI_ENABLE */
