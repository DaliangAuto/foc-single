/**
 ******************************************************************************
 * @file    foc_speed.c
 * @brief   [L1/core] Speed PI outer loop, 1 kHz (20x decimated in the ISR).
 ******************************************************************************
 */
#include "foc_speed.h"
#include "app_config.h"
#include "foc.h"
#include "foc_hall.h"
#include "protect.h"

volatile float g_spd_kp     = SPD_KP_DEF;
volatile float g_spd_ki     = SPD_KI_DEF;
volatile float g_spd_ref_hz = 0.0f;
volatile float g_spd_fb_hz  = 0.0f;
volatile uint8_t g_spd_active = 0;

static float    s_integ = 0.0f;   /* integrator [A] */
static float    s_ramp  = 0.0f;   /* slew-limited internal reference */
static uint16_t s_decim = 0;

void Speed_SetRef(float ehz)
{
  if (!g_spd_active)
  {
    s_integ = g_iq_ref;       /* bumpless: carry the present torque */
    g_spd_fb_hz = g_hall_speed_hz;
    s_ramp = g_hall_speed_hz; /* ramp starts from the present speed */
    g_spd_active = 1;
  }
  g_spd_ref_hz = ehz;
}

void Speed_Stop(void)
{
  g_spd_active = 0;
  g_spd_ref_hz = 0.0f;
  s_ramp  = 0.0f;
  s_integ = 0.0f;
}

/* Called every control ISR; runs the PI at 1 kHz. Feedback is the hall
 * electrical speed (works for any motor - no pole-pair knowledge needed).
 * Output feeds the current loop's Iq reference (which adds its own slew
 * limit and thermal/bus-current clamps). */
void Speed_Update(void)
{
  if (!g_spd_active) return;
  if (g_foc_mode != FOC_MODE_CLOSED) { Speed_Stop(); return; }
  if (++s_decim < SPD_DECIM) return;
  s_decim = 0;

  const float dt = (float)SPD_DECIM / FOC_PWM_HZ;   /* 1 ms */
  g_spd_fb_hz += SPD_FB_ALPHA * (g_hall_speed_hz - g_spd_fb_hz);

  /* slew-limit the reference so the tracking error stays small - a step
   * command must not become a full-torque launch (which drags a current-
   * limited supply into collapse). */
  float dmax = SPD_REF_SLEW_HZ_S * dt;
  float dr = g_spd_ref_hz - s_ramp;
  if      (dr >  dmax) s_ramp += dmax;
  else if (dr < -dmax) s_ramp -= dmax;
  else                 s_ramp  = g_spd_ref_hz;

  float err = s_ramp - g_spd_fb_hz;

  /* live torque budget: thermal/foldback limit and the drive cap */
  float lim = g_iq_limit;
  float cap = (float)g_iq_max_ma / 1000.0f;
  if (cap < lim) lim = cap;

  s_integ += g_spd_ki * err * dt;
  if (s_integ >  lim) s_integ =  lim;      /* anti-windup */
  if (s_integ < -lim) s_integ = -lim;

  float iq = g_spd_kp * err + s_integ;
  if (iq >  lim) iq =  lim;
  if (iq < -lim) iq = -lim;

  /* Regen policy: coast-down. No torque opposing the commanded direction -
   * a battery-less (current-limited bench) bus cannot absorb regen energy;
   * active braking during deceleration collapsed the supply on test. The
   * motor freewheels down to the new reference instead. */
  if (s_ramp >= 0.0f) { if (iq < 0.0f) { iq = 0.0f; if (s_integ < 0.0f) s_integ = 0.0f; } }
  else                { if (iq > 0.0f) { iq = 0.0f; if (s_integ > 0.0f) s_integ = 0.0f; } }

  FOC_UpdateTorque(iq);
}
