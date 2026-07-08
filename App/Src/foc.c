/**
 ******************************************************************************
 * @file    foc.c
 * @brief   [L1/core] FOC transforms + SVPWM + open-loop voltage + Id/Iq PI
 *          current loop.
 ******************************************************************************
 */
#include "foc.h"
#include "motor.h"
#include "bsp_pwm.h"
#include "bsp_adc.h"
#include "foc_hall.h"
#include "protect.h"
#include <math.h>

#define TWO_PI        6.28318531f
#define SQRT3_2       0.86602540f
#define INV_SQRT3     0.57735027f

volatile foc_mode_t g_foc_mode = FOC_MODE_IDLE;
volatile float g_theta   = 0.0f;
volatile float g_id_meas = 0.0f, g_iq_meas = 0.0f;
volatile float g_id_ref  = 0.0f, g_iq_ref  = 0.0f;
volatile float g_vd = 0.0f, g_vq = 0.0f;
volatile float g_kp = FOC_KP_DEFAULT, g_ki = FOC_KI_DEFAULT;
/* Measured motor electrical parameters (set by commissioning, persisted). */
volatile float g_motor_r = 0.0f;   /* phase resistance [ohm]   */
volatile float g_motor_l = 0.0f;   /* phase inductance [H]     */

/* delay comp: predict theta forward by g_delay_comp PWM periods to cancel the
 * sample->apply latency (sampling + PWM update ~ 1.5 periods). Gated to
 * |omega| > FOC_DCOMP_MIN_RADS so standstill hall noise can't couple in. */
volatile float   g_delay_comp = FOC_DELAY_COMP_DEF;

/* Bus-current estimate (LPF) + soft foldback limit. Squeezing |Iq| keeps a
 * current-limited supply alive instead of letting it collapse into a UV trip. */
volatile float g_ibus_a       = 0.0f;
volatile float g_ibus_limit_a = PROT_IBUS_LIMIT_A_DEF;

/* Dead-time compensation: the 500ns dead band distorts each leg's effective
 * duty by ~1% with the sign of its phase current - at light load (current
 * hovering around zero) this crossover distortion dominates the audible
 * 6*f_elec current ripple. Feed-forward the correction per leg, ramped
 * linearly through a +-DT_COMP_ILIN zone so the sign estimate can't chatter.
 * Live-tunable via CLI dtcomp (milli-duty, negative flips the sign). */
volatile float g_dt_comp = 0.008f;      /* duty fraction (~80% of 500ns/50us;
                                           scope A/B: id ripple 87->74mA,
                                           sector-locked 38->26mA @60eHz) */
#define DT_COMP_ILIN  0.3f              /* linear ramp zone around zero [A]   */

static inline float dtc_sat(float i)
{
  float s = i * (1.0f / DT_COMP_ILIN);
  if (s >  1.0f) s =  1.0f;
  if (s < -1.0f) s = -1.0f;
  return s;
}

/* Online flux-linkage estimate [Wb], learned while running closed-loop:
 * psi = (vq*Vbus - R*iq) / omega. Used to preload the q-axis voltage when
 * (re-)engaging onto an already-spinning rotor (flying start) - without it,
 * the first PWM cycles apply ~zero volts against full BEMF, which is a
 * phase short (tripped DRV VDS-OCP on test). RAM-only; re-learned within
 * ~50 ms of any closed-loop run. */
volatile float g_flux_wb = 0.0f;
/* Iq soft-ramp: bound the current-reference slew so no command source (CLI or
 * throttle) can hard-step current at standstill -> no startup surge / DRV trip. */
volatile float   g_iq_slew    = FOC_IQ_SLEW_A_PER_S / FOC_PWM_HZ;     /* accel A/ISR */
volatile float   g_iq_slew_dn = FOC_IQ_SLEW_DN_A_PER_S / FOC_PWM_HZ;  /* release A/ISR */
static volatile float s_iq_target = 0.0f;  /* slew destination for g_iq_ref */

/* Closed-loop hall-angle offset: 0 for the rotor-frame align calibration,
 * +90 deg for the legacy open-loop voltage calibration. Set by learn. */
volatile float g_cl_offset_rad = 1.5707963f;

static volatile float s_step = 0.0f;   /* rad per ISR (open-loop angle rate) */
static volatile float s_vmag = 0.0f;   /* open-loop voltage magnitude */
static volatile float s_id_i = 0.0f;   /* PI integrators */
static volatile float s_iq_i = 0.0f;
static volatile float s_align_theta = 0.0f;  /* forced angle for ALIGN mode */
static volatile float s_vfix_theta  = 0.0f;   /* forced angle for VOLT_FIX    */
static volatile float s_vfix_vd     = 0.0f;   /* forced d-axis voltage (pu)   */

static inline float clampf(float x, float lo, float hi)
{
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static void reset_pi(void) { s_id_i = 0.0f; s_iq_i = 0.0f; }

static void apply_svpwm(float valpha, float vbeta);   /* fwd decl */

void FOC_SetGains(float kp, float ki) { g_kp = kp; g_ki = ki; }

/* Auto-tune the Id/Iq PI from measured R,L for a target bandwidth via pole-zero
 * cancellation (zero at R/L). The plant is 1/(sL+R); volts-gains are
 * Kp_v=L*w, Ki_v=R*w. Our PI output is per-unit-Vbus, so divide by Vbus. */
void FOC_AutoTuneGains(float R, float L, float bw_hz, float vbus_v)
{
  if (vbus_v < 5.0f)  vbus_v = 24.0f;   /* guard against a bad Vbus reading */
  if (R < 1e-4f || L < 1e-7f) return;   /* implausible params -> keep gains */
  float w = TWO_PI * bw_hz;
  g_kp = L * w / vbus_v;
  g_ki = R * w / vbus_v;
}

void FOC_SetOpenLoop(float freq_hz, float mag)
{
  s_step    = TWO_PI * freq_hz * FOC_DT;
  s_vmag    = clampf(mag, 0.0f, FOC_MAG_MAX);
  g_foc_mode = FOC_MODE_VOLT_OL;
}

void FOC_SetCurrentFixed(float id_a, float iq_a)
{
  g_id_ref = clampf(id_a, -FOC_IREF_MAX, FOC_IREF_MAX);
  s_iq_target = clampf(iq_a, -FOC_IREF_MAX, FOC_IREF_MAX);
  if (g_foc_mode != FOC_MODE_CURR_FIX) { reset_pi(); g_theta = 0.0f; }
  s_step = 0.0f;
  g_foc_mode = FOC_MODE_CURR_FIX;
}

void FOC_SetIf(float freq_hz, float iq_a)
{
  g_id_ref = 0.0f;
  s_iq_target = clampf(iq_a, -FOC_IREF_MAX, FOC_IREF_MAX);
  s_step   = TWO_PI * freq_hz * FOC_DT;
  if (g_foc_mode != FOC_MODE_IF) { reset_pi(); }
  g_foc_mode = FOC_MODE_IF;
}

void FOC_SetAlign(float theta_rad, float id_a)
{
  s_align_theta = theta_rad;
  g_id_ref = clampf(id_a, -FOC_IREF_MAX, FOC_IREF_MAX);
  s_iq_target = 0.0f;
  if (g_foc_mode != FOC_MODE_ALIGN) { reset_pi(); }
  g_foc_mode = FOC_MODE_ALIGN;
}

/* Fixed-angle open-loop d-axis voltage (commissioning: R/L measurement).
 * No torque at alignment (Vq=0), so the rotor locks and stays put. */
void FOC_SetVoltFixed(float theta_rad, float vd)
{
  s_vfix_theta = theta_rad;
  s_vfix_vd    = clampf(vd, -FOC_VOUT_MAX, FOC_VOUT_MAX);
  g_foc_mode   = FOC_MODE_VOLT_FIX;
}

/* Direct hall-commutated closed-loop start. Works from standstill: the hall
 * sector centre gives absolute rotor position within +-30 deg, which is
 * plenty for full starting torque (commercial hall-FOC practice; there is no
 * open-loop I-f/V-f in the normal run path). The Iq soft-ramp bounds the
 * launch current slew. */
void FOC_SetClosed(float iq_a)
{
  g_id_ref = 0.0f;
  s_iq_target = clampf(iq_a, -FOC_IREF_MAX, FOC_IREF_MAX);
  if (g_foc_mode != FOC_MODE_CLOSED) { reset_pi(); }
  g_foc_mode = FOC_MODE_CLOSED;
}

/* Dynamic (rheostatic) brake: command the three-phase LOW-SIDE short. All
 * three legs at 0% duty keeps the bottom FETs on continuously, shorting the
 * motor terminals together. The rotor's own BEMF drives a current through the
 * winding resistance + FET Rds(on); the kinetic energy is dissipated AS HEAT
 * IN THE MOTOR, and the terminal voltage stays ~0 so NO energy is pushed back
 * to the bus (dissipative, not regenerative - no bus pumping / OV risk).
 *
 * Steady short current settles at I = psi*omega / sqrt(R^2 + (omega*L)^2),
 * which saturates toward psi/L at high speed (no unbounded inrush - the step
 * is from ~0 coast current, first-order rise, no overshoot). At high enough
 * speed that ceiling can still exceed the OC/DRV VDS-OCP limits, so the drive
 * layer speed-gates engagement; hardware OC/nFAULT remain the final net. */
void FOC_SetBrake(void)
{
  g_id_ref = 0.0f; g_iq_ref = 0.0f; s_iq_target = 0.0f;
  reset_pi();
  g_vd = 0.0f; g_vq = 0.0f;
  g_foc_mode = FOC_MODE_BRAKE;
}

/* Flying start: enter CLOSED at zero torque with the q-axis integrator
 * preloaded to the estimated BEMF, and write the matched duty directly
 * (pure feedforward - phase-current readings are common-mode garbage while
 * the bridge floats, so the PI must NOT run before MOE is on). Call inside
 * a critical section immediately before enabling MOE. */
void FOC_CatchSpin(void)
{
  float vbus = (float)g_vbus_mv * 0.001f;
  if (vbus < 5.0f) vbus = 24.0f;
  s_id_i = 0.0f;
  s_iq_i = clampf(g_hall_omega * g_flux_wb / vbus, -FOC_VOUT_MAX, FOC_VOUT_MAX);
  g_id_ref = 0.0f; g_iq_ref = 0.0f; s_iq_target = 0.0f;

  g_theta = Hall_SyncTheta() + g_cl_offset_rad;   /* hard angle re-sync */
  if (g_theta >= TWO_PI) g_theta -= TWO_PI;
  else if (g_theta < 0.0f) g_theta += TWO_PI;
  g_vd = 0.0f;
  g_vq = s_iq_i;
  float s = sinf(g_theta), c = cosf(g_theta);
  apply_svpwm(g_vd * c - g_vq * s, g_vd * s + g_vq * c);

  g_foc_mode = FOC_MODE_CLOSED;
}

/* Live torque-reference update during STARTUP/CLOSED drive. Does NOT change
 * mode or reset the integrators, so it is safe to call every supervisory
 * loop while the rotor is running. */
void FOC_UpdateTorque(float iq_a)
{
  s_iq_target = clampf(iq_a, -FOC_IREF_MAX, FOC_IREF_MAX);
}

void FOC_Stop(void)
{
  g_foc_mode = FOC_MODE_IDLE;
  s_vmag = 0.0f; g_id_ref = 0.0f; g_iq_ref = 0.0f; s_iq_target = 0.0f;
  reset_pi();
  g_vd = 0.0f; g_vq = 0.0f;
}

/* Clarke + Park of the two measured phase currents at angle (s,c). */
static void foc_measure_idq(float s, float c)
{
  float ia = ((float)g_inj_raw[0] - (float)g_iz[0]) * ADC_CURR_A_PER_CNT;
  float ib = ((float)g_inj_raw[1] - (float)g_iz[1]) * ADC_CURR_A_PER_CNT;
  float ialpha = ia;
  float ibeta  = (ia + 2.0f * ib) * INV_SQRT3;
  g_id_meas =  c * ialpha + s * ibeta;
  g_iq_meas = -s * ialpha + c * ibeta;
}

/* Id/Iq PI -> Vd/Vq -> inverse Park -> SVPWM, using current g_theta. */
static void current_loop_output(void)
{
  float s = sinf(g_theta), c = cosf(g_theta);
  foc_measure_idq(s, c);      /* re-derive Id/Iq at this (just-updated) angle */

  /* soft-ramp the current reference toward its target (no hard step).
   * Startup torque floor: near standstill with drive intent, raise the RAMP
   * TARGET to the breakaway floor so any rotor rest position breaks away (hall
   * gives only +-30 deg at standstill -> some rest positions make too little
   * torque and stall). Ramped through the existing slew (never stepped) so it
   * can't surge and collapse a current-limited supply. Released once turning
   * above START_OMEGA_RADS. Bounded by the drive cap and thermal limit. */
  float tgt = s_iq_target;
  if (g_hall_omega < START_OMEGA_RADS && g_hall_omega > -START_OMEGA_RADS &&
      (tgt > DRIVE_EPS_A || tgt < -DRIVE_EPS_A))
  {
    float fl  = START_IQ_FLOOR_A;
    float cap = (float)g_iq_max_ma / 1000.0f;
    if (fl > cap)        fl = cap;
    if (fl > g_iq_limit) fl = g_iq_limit;
    if (tgt > 0.0f) { if (tgt <  fl) tgt =  fl; }
    else            { if (tgt > -fl) tgt = -fl; }
  }
  /* asymmetric slew: ramp toward a LARGER |Iq| (accel/launch) at g_iq_slew;
   * ramp toward a SMALLER |Iq| (throttle release / decel) at the faster
   * g_iq_slew_dn so power lets off quickly. */
  float dref = tgt - g_iq_ref;
  float atgt = tgt      < 0.0f ? -tgt      : tgt;
  float aref = g_iq_ref < 0.0f ? -g_iq_ref : g_iq_ref;
  float rate = (atgt < aref) ? g_iq_slew_dn : g_iq_slew;
  if      (dref >  rate) g_iq_ref += rate;
  else if (dref < -rate) g_iq_ref -= rate;
  else                   g_iq_ref  = tgt;

  /* bus-current estimate: Ibus = P/Vbus = 1.5*(vd_pu*Id + vq_pu*Iq)
   * (per-unit voltages are already normalized to Vbus). LPF'd, then |Iq| is
   * squeezed proportionally when over the limit - soft foldback, no trip. */
  g_ibus_a += PROT_IBUS_LPF_ALPHA *
              (1.5f * (g_vd * g_id_meas + g_vq * g_iq_meas) - g_ibus_a);

  float iqr = clampf(g_iq_ref, -g_iq_limit, g_iq_limit);  /* thermal/cont limit */
  if (g_ibus_a > g_ibus_limit_a)
  {
    iqr *= g_ibus_limit_a / g_ibus_a;
  }

  /* bus-voltage foldback: as the bus sags from the UV warn level toward the
   * UV fault level, squeeze torque proportionally to zero. A current-limited
   * supply is ridden through softly instead of being dragged into collapse
   * (and hiccup latch-off) during the UV debounce window. */
  {
    uint16_t vw = g_uv_warn_mv, vf = g_uv_fault_mv;
    if (g_vbus_mv < vw && vw > vf)
    {
      float k = (float)(g_vbus_mv - vf) / (float)(vw - vf);
      if (k < 0.0f) k = 0.0f;
      iqr *= k;
    }
  }

  /* PI with circular voltage limiting, d-axis priority (flux/orientation
   * first), and integrator anti-windup synchronized to the live limits. */
  const float vmax = FOC_VOUT_MAX;
  float ed = g_id_ref - g_id_meas;
  float eq = iqr - g_iq_meas;
  s_id_i = clampf(s_id_i + g_ki * ed * FOC_DT, -vmax, vmax);
  g_vd = clampf(g_kp * ed + s_id_i, -vmax, vmax);
  float vqmax = sqrtf(vmax * vmax - g_vd * g_vd);
  s_iq_i = clampf(s_iq_i + g_ki * eq * FOC_DT, -vqmax, vqmax);
  g_vq = clampf(g_kp * eq + s_iq_i, -vqmax, vqmax);

  apply_svpwm(g_vd * c - g_vq * s, g_vd * s + g_vq * c);
}

/* Inverse Clarke + min-max (SVPWM) centering -> set CCRs. */
static void apply_svpwm(float valpha, float vbeta)
{
  float va = valpha;
  float vb = -0.5f * valpha + SQRT3_2 * vbeta;
  float vc = -0.5f * valpha - SQRT3_2 * vbeta;
  float vmax = va, vmin = va;
  if (vb > vmax) { vmax = vb; }
  if (vc > vmax) { vmax = vc; }
  if (vb < vmin) { vmin = vb; }
  if (vc < vmin) { vmin = vc; }
  float vcom = 0.5f * (vmax + vmin);
  float da = (va - vcom) + 0.5f;
  float db = (vb - vcom) + 0.5f;
  float dc = (vc - vcom) + 0.5f;

  /* dead-time compensation per leg (sign of the measured phase current) */
  if (g_dt_comp != 0.0f)
  {
    float ia = ((float)g_inj_raw[0] - (float)g_iz[0]) * ADC_CURR_A_PER_CNT;
    float ib = ((float)g_inj_raw[1] - (float)g_iz[1]) * ADC_CURR_A_PER_CNT;
    float ic = ((float)g_inj_raw[2] - (float)g_iz[2]) * ADC_CURR_A_PER_CNT;
    da += g_dt_comp * dtc_sat(ia);
    db += g_dt_comp * dtc_sat(ib);
    dc += g_dt_comp * dtc_sat(ic);
  }

  da = clampf(da, 0.0f, 1.0f);
  db = clampf(db, 0.0f, 1.0f);
  dc = clampf(dc, 0.0f, 1.0f);
  BspPwm_SetDuty((uint16_t)(da * BSP_PWM_ARR),
                 (uint16_t)(db * BSP_PWM_ARR),
                 (uint16_t)(dc * BSP_PWM_ARR));
}

void FOC_Update(void)
{
  switch (g_foc_mode)
  {
    case FOC_MODE_IDLE:
      g_vd = 0.0f; g_vq = 0.0f;
      BspPwm_SetDuty(BSP_PWM_HALF, BSP_PWM_HALF, BSP_PWM_HALF);
      return;

    case FOC_MODE_BRAKE:
      /* Dissipative dynamic brake: all legs low-side ON (0% duty) shorts the
       * windings; braking current circulates through Rs and dumps as heat, not
       * back to the bus. Measure Id/Iq at the hall angle for telemetry/scope
       * (Iq ~ the braking current) but run NO PI - the short is the actuator. */
      g_theta = Hall_GetAngleInterp() + g_cl_offset_rad;
      if (g_theta >= TWO_PI) g_theta -= TWO_PI;
      else if (g_theta < 0.0f) g_theta += TWO_PI;
      foc_measure_idq(sinf(g_theta), cosf(g_theta));
      g_vd = 0.0f; g_vq = 0.0f;
      BspPwm_SetDuty(0u, 0u, 0u);
      return;

    case FOC_MODE_VOLT_OL:
      g_theta += s_step;
      if (g_theta >= TWO_PI) g_theta -= TWO_PI;
      else if (g_theta < 0.0f) g_theta += TWO_PI;
      {
        float ss = sinf(g_theta), cc = cosf(g_theta);
        apply_svpwm(-s_vmag * ss, s_vmag * cc);
      }
      return;

    case FOC_MODE_IF:
      g_theta += s_step;
      if (g_theta >= TWO_PI) g_theta -= TWO_PI;
      else if (g_theta < 0.0f) g_theta += TWO_PI;
      current_loop_output();
      return;

    case FOC_MODE_CURR_FIX:
      current_loop_output();
      return;

    case FOC_MODE_ALIGN:
      g_theta = s_align_theta;
      current_loop_output();
      return;

    case FOC_MODE_VOLT_FIX:
    {
      g_theta = s_vfix_theta;
      float s = sinf(g_theta), c = cosf(g_theta);
      foc_measure_idq(s, c);              /* telemetry / scope only, no PI */
      g_vd = s_vfix_vd; g_vq = 0.0f;
      apply_svpwm(g_vd * c, g_vd * s);    /* Vq=0 -> valpha=Vd*c, vbeta=Vd*s */
      return;
    }

    case FOC_MODE_CLOSED:
      g_theta = Hall_GetAngleInterp() + g_cl_offset_rad;
      /* delay comp: predict where the rotor will be when this vector applies
       * (speed-gated: useless at standstill, and stray omega would hurt) */
      if (g_hall_omega > FOC_DCOMP_MIN_RADS || g_hall_omega < -FOC_DCOMP_MIN_RADS)
        g_theta += g_hall_omega * (g_delay_comp * FOC_DT);
      if (g_theta >= TWO_PI) g_theta -= TWO_PI;
      else if (g_theta < 0.0f) g_theta += TWO_PI;
      current_loop_output();
      /* online flux estimate for flying start (only meaningful at speed) */
      {
        float w = g_hall_omega;
        if (w > 60.0f || w < -60.0f)
        {
          float vbus = (float)g_vbus_mv * 0.001f;
          if (vbus > 5.0f)
          {
            float psi = (g_vq * vbus - g_motor_r * g_iq_meas) / w;
            g_flux_wb += 0.001f * (psi - g_flux_wb);
          }
        }
      }
      return;

    default:
      return;
  }
}
