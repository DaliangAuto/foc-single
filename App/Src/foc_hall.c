/**
 ******************************************************************************
 * @file    foc_hall.c
 * @brief   [L1/core] Hall state/speed capture + electrical-angle observer +
 *          hall-map calibration.
 *
 *   Angle estimation (the key to smooth low-speed commutation):
 *   60-deg hall sectors are too coarse to use raw at low speed (the angle
 *   would step 60 deg per commutation -> torque ripple / instability). So we
 *   EXTRAPOLATE inside a sector: on each edge the estimate is softly nudged
 *   toward the sector-boundary angle (PLL-style) and the signed electrical
 *   speed is latched; every FOC ISR the estimate advances by omega*dt with a
 *   loose +/-45 deg guard. Direction is latched from the hall sequence with
 *   a consistency filter so noise can't flip the sign mid-rotation.
 ******************************************************************************
 */
#include "foc_hall.h"
#include "bsp_pins.h"
#include "app_config.h"
#include "foc.h"
#include "sys.h"
#include "motor.h"
#include <math.h>

/* htim4 defined in main.c; TIM4 base + CH1/CH2/CH4 both-edge input capture
 * (filter 8) owned by CubeMX. */

volatile float g_hall_angle[8] = {0};      /* electrical angle per state */
static uint8_t s_calibrated = 0;
static float   s_last_angle  = 0.0f;

#define HALL_PI        3.14159265f
#define HALL_TWO_PI    6.28318531f
#define HALL_SECT_HALF  0.52359878f    /* 30 deg (sector half-width)          */
#define HALL_SECT_GUARD 0.78539816f    /* 45 deg loose safety clamp           */
#define HALL_EHZ_MAX    1500.0f        /* max plausible elec speed (glitch cut)*/
#define HALL_MIN_DELTA  11u            /* = TICK_HZ/(6*EHZ_MAX); shorter=bounce*/
#define HALL_MAX_STEP   HALL_SECT_HALF /* max NCO angle advance per ISR (30deg)*/
#define HALL_SECT       1.04719755f    /* 60 deg (full sector width)          */
#define HALL_FREEZE_LIM HALL_SECT      /* freeze NCO at far boundary (60 deg)  */

/* omega estimator: moving average of the last N edge PERIODS (mean speed over
 * N sectors). Replaces the old alpha=0.5 IIR that took 2-3 edges to converge
 * and systematically under-read omega under acceleration -> commutation lag
 * -> low-speed judder. Depth N is CLI-tunable ('hnavg'). AN4064 uses 6 (also
 * cancels hall-spacing nonuniformity); 2-3 is the responsiveness compromise. */
#define HALL_ACCEL_MAX  60000.0f  /* clamp on estimated elec accel [rad/s^2]   */

#define HALL_NAVG_MAX     6u
#define HALL_NAVG_DEFAULT 4u    /* N=2 min lag but too sensitive to hall-spacing
                                 * nonuniformity -> low-speed buzz on the bench;
                                 * N=4 averages that out and ran clean. N=6 lags
                                 * too much (worse than baseline). Runtime-tunable
                                 * via CLI 'hnavg'. */

/* Soft edge phase-correction gain [0..1]; 1.0 == hard snap. CLI 'hcorr'. */
volatile float g_hall_corr = HALL_CORR_DEFAULT;

/* Standstill detection: if no edge for this many FOC ISR ticks, fall back to
 * the sector centre (and zero the speed). 0.4 s @ 20 kHz. */
#define HALL_STANDSTILL_ISR  8000u

static float wrapf(float a)
{
  while (a >= HALL_PI)  a -= HALL_TWO_PI;
  while (a < -HALL_PI)  a += HALL_TWO_PI;
  return a;
}

volatile uint8_t  g_hall_state    = 0;
volatile uint16_t g_hall_delta    = 0;
volatile uint32_t g_hall_edges    = 0;
volatile int8_t   g_hall_dir      = 0;
volatile float    g_hall_speed_hz = 0.0f;
volatile float    g_hall_omega    = 0.0f;   /* electrical rad/s, signed, LPF */
volatile float    g_hall_accel    = 0.0f;   /* electrical rad/s^2 (edge-to-edge) */
volatile float    g_hall_accel_ff = 0.0f;   /* accel feed-forward gain (CLI 'haff').
                                              * DEFAULT OFF: bench A/B (clean gains)
                                              * showed FF over-predicts omega ->
                                              * theta overshoots to the freeze ->
                                              * jumps at the edge = a startup 60deg
                                              * staircase. OFF -> smooth (0 steps,
                                              * id spike 1168 vs 2617 with FF). Knob
                                              * kept for experiments. */

static volatile uint16_t s_last_edge = 0;
static volatile uint32_t s_edge_ms   = 0;   /* HAL tick of last valid edge */

/* angle-extrapolation state (written by edge ISR, advanced by FOC ISR).
 * The observer now tracks (entry-boundary, angle-since-entry) instead of a
 * loose guard around the sector centre: each edge hard-latches theta to the
 * exact boundary just crossed, then the NCO integrates omega away from that
 * boundary and FREEZES at the far boundary (60 deg) until the next edge. This
 * kills the low-speed stair-step (no boundary-guard sticking, no backward jump
 * from an over-estimated omega running theta into the next sector). */
static volatile float    s_theta_est     = 0.0f;
static volatile float    s_sect_entry    = 0.0f;   /* boundary angle at sector entry */
static volatile float    s_since         = 0.0f;   /* signed angle advanced since entry */
static volatile uint32_t s_isr_since_edge = 0;

/* omega moving-average-of-periods ring (see HALL_NAVG_* above) */
static volatile uint16_t s_dt_hist[HALL_NAVG_MAX] = {0};
static volatile uint8_t  s_dt_head = 0;   /* next write slot */
static volatile uint8_t  s_dt_fill = 0;   /* valid samples in ring (<= MAX)  */
volatile uint8_t         g_hall_navg = HALL_NAVG_DEFAULT;  /* CLI 'hnavg' 1..6 */

/* direction-lock consistency filter */
static int8_t  s_dir_cand = 0;
static uint8_t s_dir_cnt  = 0;

/* Forward state order for direction sensing. Defaults to the typical
 * 120-deg Gray sequence 1->3->2->6->4->5->1, but is REBUILT from the learned
 * angle map (Hall_BuildDirTable) so any hall wiring order works - "forward"
 * is defined as increasing electrical angle, consistent with the map. */
static uint8_t s_next_fwd[8] = {
  /*0*/ 0, /*1*/ 3, /*2*/ 6, /*3*/ 2, /*4*/ 5, /*5*/ 1, /*6*/ 4, /*7*/ 0
};

/* Derive the forward-successor table from the learned map: sort the six
 * sector-centre angles; the forward successor of a state is the state with
 * the next higher angle (cyclic). Called after calibration and after a
 * persisted map is loaded. */
void Hall_BuildDirTable(void)
{
  uint8_t order[6] = {1, 2, 3, 4, 5, 6};
  for (int i = 1; i < 6; i++)          /* insertion sort by map angle */
  {
    uint8_t k = order[i];
    int j = i - 1;
    while (j >= 0 && g_hall_angle[order[j]] > g_hall_angle[k])
    {
      order[j + 1] = order[j];
      j--;
    }
    order[j + 1] = k;
  }
  for (int i = 0; i < 6; i++)
    s_next_fwd[order[i]] = order[(i + 1) % 6];
}

uint8_t Hall_ReadState(void)
{
  uint8_t s = 0;
  if (HAL_GPIO_ReadPin(HALL_A_PORT, HALL_A_PIN)) s |= 0x01u;
  if (HAL_GPIO_ReadPin(HALL_B_PORT, HALL_B_PIN)) s |= 0x02u;
  if (HAL_GPIO_ReadPin(HALL_C_PORT, HALL_C_PIN)) s |= 0x04u;
  return s;
}

void Hall_Init(void)
{
  /* TIM4 configured by CubeMX MX_TIM4_Init; MspInit sets PB6/7/9 to AF2.
   * Re-apply the internal pull-up (not expressed in the .ioc) for the
   * open-collector hall sensors. IDR stays readable in AF mode. */
  GPIO_InitTypeDef gi = {0};
  gi.Mode      = GPIO_MODE_AF_PP;
  gi.Pull      = GPIO_PULLUP;
  gi.Speed     = GPIO_SPEED_FREQ_LOW;
  gi.Alternate = GPIO_AF2_TIM4;
  gi.Pin       = HALL_A_PIN | HALL_B_PIN | HALL_C_PIN;
  HAL_GPIO_Init(GPIOB, &gi);

  /* NVIC owned by App (TIM4 global IRQ left unchecked in CubeMX). */
  HAL_NVIC_SetPriority(TIM4_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(TIM4_IRQn);

  HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_1);
  HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_2);
  HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_4);

  g_hall_state = Hall_ReadState();
}

uint8_t Hall_IsCalibrated(void) { return s_calibrated; }
void    Hall_SetCalibrated(uint8_t v) { s_calibrated = v ? 1 : 0; }

/* Sector-centre angle (60-deg resolution). Used for standstill fallback and
 * as the calibration reference; live commutation uses Hall_GetAngleInterp. */
float Hall_GetAngle(void)
{
  uint8_t s = g_hall_state;
  if (s < 1 || s > 6) return s_last_angle;
  s_last_angle = g_hall_angle[s];
  return s_last_angle;
}

/* Extrapolated electrical angle. Call once per FOC ISR (fixed FOC_DT). */
float Hall_GetAngleInterp(void)
{
  uint8_t s = g_hall_state;
  if (s < 1 || s > 6) return s_theta_est;     /* invalid: hold */
  float center = g_hall_angle[s];

  if (s_isr_since_edge >= HALL_STANDSTILL_ISR)
  {
    /* stopped (or crawling slower than we can time): hold at sector centre
     * (min-error seed, +/-30 deg bound). Zero the edge-derived speed too - it
     * otherwise freezes at its last value forever (no edges at standstill),
     * which kept the drive path from ever disabling PWM (audible zero-vector
     * switching at rest) and could send the next enable down the flying-start
     * path on a stopped rotor. The first edge after this hard-latches theta to
     * the exact boundary (Hall_..CaptureCallback), collapsing the seed error. */
    g_hall_omega    = 0.0f;
    g_hall_speed_hz = 0.0f;
    g_hall_accel    = 0.0f;
    s_sect_entry = center;
    s_since      = 0.0f;
    s_theta_est  = center;
    return center;
  }
  s_isr_since_edge++;

  /* NCO: integrate the latched speed away from the entry boundary, and freeze
   * at the far boundary (60 deg) until the next edge. omega's sign == dir, so
   * s_since moves toward the far corner; clamp keeps theta inside the current
   * sector [entry, entry + dir*60deg] -> never overshoots into the next sector
   * and jumps back, never sticks mid-sector on a stale guard.
   *   Acceleration feed-forward: omega latched at the edge is stale by the far
   * end of the sector under hard accel -> theta lags -> the clamp snaps it at
   * the next edge (audible per-edge tick). Extrapolate the in-sector speed as
   * omega + accel*t_since_edge to cancel the constant-accel lag. The far-boundary
   * freeze still bounds any over-prediction, so a noisy accel can't run away. */
  float t_since   = (float)s_isr_since_edge * FOC_DT;
  float omega_eff = g_hall_omega + g_hall_accel_ff * g_hall_accel * t_since;
  float inc = omega_eff * FOC_DT;
  if (inc >  HALL_MAX_STEP) inc =  HALL_MAX_STEP;   /* cap single-ISR jump */
  if (inc < -HALL_MAX_STEP) inc = -HALL_MAX_STEP;
  s_since += inc;
  /* freeze at the far boundary (60 deg); allow a small back-margin below the
   * entry so a soft-correct residual (theta trimmed to just behind the true
   * boundary at a running edge) is not clamped away into a per-edge snap. */
  if (g_hall_dir >= 0) { if (s_since < -HALL_SECT_HALF) s_since = -HALL_SECT_HALF;
                         if (s_since >  HALL_FREEZE_LIM)  s_since =  HALL_FREEZE_LIM; }
  else                 { if (s_since >  HALL_SECT_HALF) s_since =  HALL_SECT_HALF;
                         if (s_since < -HALL_FREEZE_LIM)  s_since = -HALL_FREEZE_LIM; }
  s_theta_est = wrapf(s_sect_entry + s_since);
  return s_theta_est;
}

/* Re-derive the observer angle exactly from the last hall edge: boundary
 * angle at the edge + omega * elapsed time. The NCO only advances while the
 * closed loop polls it, so after a coasting period the estimate lags by up
 * to a sector - a flying start needs this hard re-sync first. */
float Hall_SyncTheta(void)
{
  uint8_t s = g_hall_state;
  if (s < 1 || s > 6) return s_theta_est;
  uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  uint16_t dt  = (uint16_t)(now - s_last_edge);
  float boundary = wrapf(g_hall_angle[s] - (float)g_hall_dir * HALL_SECT_HALF);
  float adv = g_hall_omega * ((float)dt / HALL_TICK_HZ);
  if (adv >  HALL_FREEZE_LIM) adv =  HALL_FREEZE_LIM;   /* stay in sector */
  if (adv < -HALL_FREEZE_LIM) adv = -HALL_FREEZE_LIM;
  s_sect_entry = boundary;
  s_since      = adv;
  s_theta_est  = wrapf(boundary + adv);
  s_isr_since_edge = 0;
  return s_theta_est;
}

void TIM4_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim4);
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM4) return;

  uint8_t st = Hall_ReadState();
  if (st == g_hall_state) return;            /* dedup multi-channel edges */
  if (st < 1 || st > 6) { g_hall_state = st; return; }  /* ignore 0/7 */

  uint16_t now   = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  uint16_t delta = (uint16_t)(now - s_last_edge);
  s_last_edge = now;

  /* was the rotor stopped before this edge? (restart from standstill) */
  uint8_t restart = (s_isr_since_edge >= HALL_STANDSTILL_ISR);

  /* direction of THIS crossing, from the expected forward successor. */
  int8_t dir_prev = g_hall_dir;
  if (g_hall_state >= 1 && g_hall_state <= 6)
  {
    int8_t inst = (s_next_fwd[g_hall_state] == st) ? +1 : -1;
    if (restart)
    {
      /* Restart from standstill: the latched dir is stale and may be the
       * OPPOSITE of how the rotor actually breaks away. Using it to pick the
       * entry boundary (centre - dir*30) snaps theta to the WRONG side of the
       * sector (~60 deg off) -> a full-amplitude hard-latch jump -> audible
       * startup "clunk". Trust this edge's own transition instead. */
      g_hall_dir = inst; s_dir_cand = inst; s_dir_cnt = 2;
    }
    else
    {
      /* consistency filter so a single noisy edge can't flip the latched sign */
      if (inst == s_dir_cand) { if (s_dir_cnt < 4) s_dir_cnt++; }
      else { s_dir_cand = inst; s_dir_cnt = 1; }
      if (s_dir_cnt >= 2) g_hall_dir = inst;  /* latch after 2 agreeing edges */
    }
  }

  /* flush the omega history on a restart or a genuine reversal so stale
   * pre-stop / pre-reversal periods can't pollute the moving average. */
  if (restart || (g_hall_dir != dir_prev)) { s_dt_fill = 0; s_dt_head = 0; }

  if (delta >= HALL_MIN_DELTA)
  {
    g_hall_delta = delta;
    /* push this period into the ring, then average the most recent N periods
     * (N = g_hall_navg, clamped to what we have). Mean speed over N sectors:
     * converges in N edges, no IIR tail, and cancels hall-spacing ripple. */
    s_dt_hist[s_dt_head] = delta;
    s_dt_head = (uint8_t)((s_dt_head + 1u) % HALL_NAVG_MAX);
    if (s_dt_fill < HALL_NAVG_MAX) s_dt_fill++;
    uint8_t use = g_hall_navg;
    if (use < 1u) use = 1u;
    if (use > HALL_NAVG_MAX) use = HALL_NAVG_MAX;
    if (use > s_dt_fill) use = s_dt_fill;
    uint32_t sum = 0;
    for (uint8_t k = 1; k <= use; k++)
    {
      uint8_t idx = (uint8_t)((s_dt_head + HALL_NAVG_MAX - k) % HALL_NAVG_MAX);
      sum += s_dt_hist[idx];
    }
    float avg = (float)sum / (float)use;
    /* electrical Hz = 1 / (6 states * avg_period * tick_period) */
    float hz = (float)g_hall_dir * HALL_TICK_HZ / (6.0f * avg);
    float omega_new = HALL_TWO_PI * hz;
    /* acceleration = change in (averaged) omega over the elapsed edge period.
     * Fed forward by the NCO to keep theta level with the rotor under accel. */
    if (!restart)
    {
      float dt_edge = (float)delta / HALL_TICK_HZ;   /* most-recent period [s] */
      float a = (dt_edge > 1e-5f) ? (omega_new - g_hall_omega) / dt_edge : 0.0f;
      if (a >  HALL_ACCEL_MAX) a =  HALL_ACCEL_MAX;
      if (a < -HALL_ACCEL_MAX) a = -HALL_ACCEL_MAX;
      g_hall_accel = a;
    }
    else g_hall_accel = 0.0f;
    g_hall_speed_hz = hz;
    g_hall_omega    = omega_new;
  }
  /* else: implausibly short interval (contact bounce / double-latched edge) ->
   * keep the previous speed/omega instead of computing a huge spurious rate. */

  /* the rotor just crossed into sector 'st' at its trailing boundary
   * (= centre - dir*30deg). Re-anchor the NCO to the new sector.
   *  - RESTART edge (first after standstill): HARD-latch theta to the exact
   *    boundary, collapsing the +/-30deg seed error in one step.
   *  - RUNNING edge: SOFT-pull theta a fraction g_hall_corr toward the boundary
   *    instead of snapping. A hard snap every 60deg is a periodic torque impulse
   *    -> audible per-edge tick + judder; the soft pull trims accumulated NCO
   *    drift smoothly (a discrete PLL phase-correction). CLI 'hcorr' tunes it.
   * Guarded so the FOC ISR can't sample a half-updated (entry, since) pair. */
  {
    float boundary = wrapf(g_hall_angle[st] - (float)g_hall_dir * HALL_SECT_HALF);
    if (restart)
    {
      __disable_irq();
      s_since      = 0.0f;
      s_sect_entry = boundary;
      s_theta_est  = boundary;
      __enable_irq();
    }
    else
    {
      float theta_now = wrapf(s_sect_entry + s_since);
      float e         = wrapf(boundary - theta_now);        /* phase error */
      float theta_cor = wrapf(theta_now + g_hall_corr * e); /* gentle pull */
      __disable_irq();
      s_sect_entry = boundary;
      s_since      = wrapf(theta_cor - boundary);           /* small residual */
      s_theta_est  = theta_cor;
      __enable_irq();
    }
  }
  s_isr_since_edge = 0;
  s_edge_ms = HAL_GetTick();

  g_hall_state = st;
  g_hall_edges++;
}

/* Main-loop staleness backstop: the 20 kHz path above only runs while the
 * motor is enabled; with the bridge off a coasting-to-rest rotor would leave
 * g_hall_speed_hz frozen at its last value. Call from the main loop. */
void Hall_Task(void)
{
  if (HAL_GetTick() - s_edge_ms > 400u)
  {
    g_hall_omega    = 0.0f;
    g_hall_speed_hz = 0.0f;
  }
}

/* ----------------------------------------------------------------------- *
 *  Calibration (motor self-learning)
 * ----------------------------------------------------------------------- */

static void accumulate_state(float *ssum, float *csum, uint32_t *cnt, float th)
{
  uint8_t s = g_hall_state;
  if (s >= 1 && s <= 6)
  {
    ssum[s] += sinf(th);
    csum[s] += cosf(th);
    cnt[s]++;
  }
}

static uint8_t finalize_map(float *ssum, float *csum, uint32_t *cnt)
{
  uint8_t ok = 1;
  for (int s = 1; s <= 6; s++)
  {
    if (cnt[s] < 20u) ok = 0;
    else g_hall_angle[s] = atan2f(ssum[s], csum[s]);
  }
  if (ok) Hall_BuildDirTable();   /* direction sensing follows the new map */
  return ok;
}

/* Current-controlled alignment sweep: force the d-axis to a slowly rotating
 * angle with Id>0 (Iq=0 -> zero torque at alignment), sweep both directions
 * and record which hall state is active at each forced angle. The resulting
 * map is in the rotor frame (no 90-deg lead), so g_cl_offset_rad = 0.
 * ~1.5-2 A overcomes cogging (0.6 A demonstrably does not). */
uint8_t Hall_CalibrateAlign(float id_a)
{
  float ssum[8] = {0}, csum[8] = {0};
  uint32_t cnt[8] = {0};
  const int   steps   = 288;         /* 1.25 deg per step over one rev
                                        (finer -> more samples/state, lower
                                        atan2 averaging noise on the map) */
  const uint32_t step_ms = 16;       /* ~4.6 s per direction */

  if (!Motor_PwmEnable()) return 0;
  /* pre-align: park the rotor at angle 0 before sweeping */
  FOC_SetAlign(0.0f, id_a);
  Sys_DelayServiced(400);

  for (int pass = 0; pass < 2; pass++)
  {
    for (int i = 0; i < steps; i++)
    {
      int k = (pass == 0) ? i : (steps - 1 - i);
      float th = HALL_TWO_PI * (float)k / (float)steps;
      FOC_SetAlign(th, id_a);
      Sys_DelayServiced(step_ms);
      accumulate_state(ssum, csum, cnt, th);
    }
  }

  FOC_Stop();
  Motor_PwmDisable();

  uint8_t ok = finalize_map(ssum, csum, cnt);
  if (ok) { g_cl_offset_rad = 0.0f; s_calibrated = 1; }
  return ok;
}

/* Legacy fallback: open-loop voltage spin, both directions, vector-averaged.
 * The map leads the rotor d-axis by 90 deg, corrected by g_cl_offset_rad. */
uint8_t Hall_CalibrateOpenLoop(float mag)
{
  float ssum[8] = {0}, csum[8] = {0};
  uint32_t cnt[8] = {0};
  const float freq = 2.0f;
  const uint32_t dur_ms = 1600;

  if (!Motor_PwmEnable()) return 0;
  for (int pass = 0; pass < 2; pass++)
  {
    float f = (pass == 0) ? freq : -freq;
    FOC_SetOpenLoop(f, mag);
    Sys_DelayServiced(250);
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < dur_ms)
    {
      accumulate_state(ssum, csum, cnt, g_theta);
      Sys_DelayServiced(2);
    }
  }
  FOC_Stop();
  Motor_PwmDisable();

  uint8_t ok = finalize_map(ssum, csum, cnt);
  if (ok) { g_cl_offset_rad = 1.5707963f; s_calibrated = 1; }  /* +90 deg */
  return ok;
}
