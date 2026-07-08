/**
 ******************************************************************************
 * @file    foc_commission.c
 * @brief   [L1/core] Motor self-commissioning: zero + hall map + R/L +
 *          current-loop gain autotune + persist.
 ******************************************************************************
 */
#include "foc_commission.h"
#include "app_config.h"
#include "foc.h"
#include "foc_hall.h"
#include "motor.h"
#include "scope.h"
#include "persist.h"
#include "protect.h"
#include "sys.h"

/* Fit R and L from a captured d-axis voltage-step response in the scope
 * buffer (channel 0 = Id in mA). Vd_volts is the applied step (d-axis).
 *   steady:  Id_ss = Vd/R           -> R = Vd / Id_ss
 *   dynamic: Id(t) = Id_ss(1-e^-t/tau), tau = L/R, t63 at 63.2% -> L = R*tau */
void Commission_FitStep(float vd_volts, float *R_out, float *L_out, float *idss_out)
{
  uint16_t n = Scope_Count();
  const int16_t *id_ma = Scope_Data(0);
  *R_out = 0.0f; *L_out = 0.0f; *idss_out = 0.0f;
  if (n < 50u || !id_ma) return;

  /* steady Id = mean of the last 20% of the window */
  uint16_t k0 = (uint16_t)((uint32_t)n * 4u / 5u);
  long acc = 0; uint16_t cnt = 0;
  for (uint16_t i = k0; i < n; i++) { acc += id_ma[i]; cnt++; }
  float idss_ma = (cnt ? (float)acc / (float)cnt : 0.0f);
  if (idss_ma < 100.0f) return;                 /* too little current to fit */
  float idss = idss_ma / 1000.0f;
  float R = vd_volts / idss;

  /* first sample reaching 63.2% of steady -> time constant tau ~= t63 */
  float thr = 0.632f * idss_ma;
  uint16_t i63 = 0;
  for (uint16_t i = 0; i < n; i++) { if ((float)id_ma[i] >= thr) { i63 = i; break; } }
  float dt  = 50e-6f * (float)Scope_Decim();
  float tau = (float)i63 * dt;

  *R_out = R; *L_out = R * tau; *idss_out = idss;
}

/* Self-measure phase R and L (works for any motor, no scope/nameplate needed).
 *   R: current-controlled d-axis align at Id=COMMISSION_R_A (current-limited),
 *      steady Vd -> R = Vd_pu*Vbus / Id.
 *   L: d-axis voltage step + scope fit (t63 -> tau=L/R -> L).
 * Stores the params and autotunes the current loop on success.
 * Leaves the motor stopped. */
uint8_t Commission_MeasureRL(float *R_out, float *L_out)
{
  float vbus = (float)g_vbus_mv / 1000.0f;
  if (!Motor_PwmEnable()) return 0;
  FOC_SetAlign(0.0f, COMMISSION_R_A);             /* hold Id @ 0 deg */
  for (int i = 0; i < 500; i++) { Sys_Service(); HAL_Delay(1); }
  float vd_pu = g_vd, id = g_id_meas;
  float R1 = (id > 0.1f) ? (vd_pu * vbus / id) : 0.0f;
  FOC_Stop();                                     /* let current decay */
  for (int i = 0; i < 60; i++) { Sys_Service(); HAL_Delay(1); }
  float vd_step = (R1 > 0.0f) ? (R1 * COMMISSION_L_A / vbus) : 0.04f;
  if (vd_step > 0.30f) vd_step = 0.30f;
  Scope_Arm(1);
  FOC_SetVoltFixed(0.0f, vd_step);                /* d-axis voltage step */
  for (int i = 0; i < 90; i++) { Sys_Service(); HAL_Delay(1); }
  FOC_Stop();
  Motor_PwmDisable();
  float R2, L, idss;
  Commission_FitStep(vd_step * vbus, &R2, &L, &idss);
  if (R2 <= 1e-4f || L <= 1e-7f) return 0;
  *R_out = R2; *L_out = L;
  /* store params and auto-tune the current loop from them */
  g_motor_r = R2; g_motor_l = L;
  FOC_AutoTuneGains(R2, L, FOC_IBW_HZ, vbus);
  return 1;
}

/* Full one-shot commissioning. Blocking; call from the main-loop mode task
 * (never from the CLI parser directly). */
uint8_t Commission_Learn(void)
{
  Sys_Log("LEARN: commissioning motor (keep shaft free)...\r\n");

  /* 1) current-sense zero at zero vector */
  if (!Motor_PwmEnable()) { Sys_Log("LEARN ABORT: motor enable blocked\r\n"); return 0; }
  FOC_Stop();                 /* zero vector */
  Sys_DelayServiced(300);
  Motor_CalibrateZero();
  Sys_Log("  zero = %u/%u/%u\r\n",
          (unsigned)g_iz[0], (unsigned)g_iz[1], (unsigned)g_iz[2]);

  /* 2) hall<->angle map (rotor-frame align sweep; open-loop fallback) */
  uint8_t ok = Hall_CalibrateAlign(COMMISSION_ALIGN_A);
  if (!ok)
  {
    Sys_Log("  align sweep failed -> open-loop fallback\r\n");
    ok = Hall_CalibrateOpenLoop(0.06f);
  }
  Motor_PwmDisable();

  Sys_Log("  map[1..6] deg: %d %d %d %d %d %d  offset=%d deg\r\n",
          (int)(g_hall_angle[1] * 57.2958f), (int)(g_hall_angle[2] * 57.2958f),
          (int)(g_hall_angle[3] * 57.2958f), (int)(g_hall_angle[4] * 57.2958f),
          (int)(g_hall_angle[5] * 57.2958f), (int)(g_hall_angle[6] * 57.2958f),
          (int)(g_cl_offset_rad * 57.2958f));

  /* 3) self-measure R,L and auto-tune the current loop */
  if (ok)
  {
    float R, L;
    if (Commission_MeasureRL(&R, &L))
      Sys_Log("  R=%d mOhm L=%d uH -> kp=%d m ki=%d\r\n",
              (int)(R * 1000.0f), (int)(L * 1.0e6f),
              (int)(g_kp * 1000.0f), (int)g_ki);
    else
      Sys_Log("  RL measure failed (keeping default gains)\r\n");
  }

  /* 4) persist */
  if (ok) Sys_Log("LEARN OK, save %s\r\n", Persist_Save() ? "OK" : "FAILED");
  else    Sys_Log("LEARN FAILED (not saved)\r\n");

  return ok;
}
