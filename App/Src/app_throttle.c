/**
 ******************************************************************************
 * @file    app_throttle.c
 * @brief   [L2/app] Analog + PWM throttle acquisition and conditioning.
 ******************************************************************************
 */
#include "app_throttle.h"
#include "app_config.h"
#include "bsp_adc.h"
#include "bsp_pins.h"

/* htim2 defined in main.c; TIM2 CH4 both-edge input capture (filter 4) owned
 * by CubeMX. App owns the NVIC and the edge measurement. */

volatile uint16_t g_thr_araw    = 0;
volatile uint16_t g_thr_duty_pm = 0;
volatile uint8_t  g_thr_src     = THR_SRC_NONE;
volatile uint16_t g_thr_out_pm  = 0;

/* analog calibration (raw counts) - typical hall throttle 0.8..4.2V. */
static uint16_t s_amin = THR_AMIN_DEF;
static uint16_t s_amax = THR_AMAX_DEF;
/* PWM pulse-width calibration (us) - RC servo endpoints. */
static uint16_t s_pwmin = PWM_PW_MIN_US;
static uint16_t s_pwmax = PWM_PW_MAX_US;
static volatile uint8_t s_pwm_rc = 0;   /* last frame decoded as RC pulse-width */
static int      s_sim  = -1;     /* simulated permille, <0 = off */
static float    s_filt = 0.0f;   /* slew-limited output */
static uint8_t  s_force = THR_SRC_NONE;  /* THR_SRC_NONE = auto-detect */

/* PWM capture state */
static volatile uint32_t s_rise = 0, s_high = 0, s_period = 0;
static volatile uint32_t s_pwm_stamp = 0;   /* HAL tick of last edge */
volatile uint32_t g_pwm_edges = 0;          /* total CC4 edges seen (diagnostic) */

void Throttle_Init(void)
{
  BspAdc_Adc2Init();

  HAL_NVIC_SetPriority(TIM2_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_4);
}

/* TIM2 CC4 both-edge: measure high time and period from PA3. */
void TIM2_IRQHandler(void)
{
  if (TIM2->SR & TIM_SR_CC4IF)
  {
    uint32_t cc = TIM2->CCR4;                 /* reading clears the flag */
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3))  /* now high -> rising edge */
    {
      if (s_rise != 0) s_period = cc - s_rise;
      s_rise = cc;
    }
    else                                      /* now low -> falling edge */
    {
      s_high = cc - s_rise;
    }
    s_pwm_stamp = HAL_GetTick();
    g_pwm_edges++;
  }
}

/* Raw PWM-capture diagnostic: high time + period in us (TIM2 tick = 1 us),
 * ms since the last edge, and the total edge count. edges frozen -> no signal
 * on PA3 (wiring / receiver / common-ground); edges climbing -> signal present. */
void Throttle_GetPwmRaw(uint32_t *high_us, uint32_t *period_us,
                        uint32_t *age_ms, uint32_t *edges)
{
  if (high_us)   *high_us   = s_high;
  if (period_us) *period_us = s_period;
  if (age_ms)    *age_ms    = HAL_GetTick() - s_pwm_stamp;
  if (edges)     *edges     = g_pwm_edges;
}

/* PWM decode mode + pulse-width calibration endpoints (us). */
void Throttle_GetPwmCal(uint8_t *is_rc, uint16_t *pw_min, uint16_t *pw_max)
{
  if (is_rc)  *is_rc  = s_pwm_rc;
  if (pw_min) *pw_min = s_pwmin;
  if (pw_max) *pw_max = s_pwmax;
}

/* Restore persisted PWM pulse-width endpoints (us). Ignores an empty/未标定
 * blob (both zero) so a fresh flash keeps the RC-standard defaults. */
void Throttle_SetPwmRange(uint16_t pw_min, uint16_t pw_max)
{
  if (pw_min != 0u || pw_max != 0u) { s_pwmin = pw_min; s_pwmax = pw_max; }
}

void Throttle_SetAnalogRange(uint16_t min_raw, uint16_t max_raw)
{
  if (max_raw > min_raw) { s_amin = min_raw; s_amax = max_raw; }
}

void Throttle_GetAnalogRange(uint16_t *min_raw, uint16_t *max_raw)
{
  if (min_raw) *min_raw = s_amin;
  if (max_raw) *max_raw = s_amax;
}

/* Capture the present reading as the min (released) or max (full) endpoint.
 * Source-aware: in PWM mode it captures the live pulse width (us), otherwise
 * the analog raw - so thrmin/thrmax calibrate whichever throttle is active. */
/* Returns 1 if a PWM pulse-width endpoint was captured, 0 if an analog raw
 * endpoint. Captures pulse width whenever a LIVE RC-rate pulse is present
 * (checked directly here, independent of drive mode / momentary source
 * fallback), so calibration is reliable even in idle with a flaky signal. */
static uint8_t pwm_live(void)
{
  return (s_period > PWM_RC_PERIOD_US &&
          (HAL_GetTick() - s_pwm_stamp) < 200u) ? 1u : 0u;
}
uint8_t Throttle_CalMin(void)
{
  if (pwm_live()) { s_pwmin = (uint16_t)s_high; return 1u; }
  s_amin = g_thr_araw; return 0u;
}
uint8_t Throttle_CalMax(void)
{
  if (pwm_live()) { s_pwmax = (uint16_t)s_high; return 1u; }
  s_amax = g_thr_araw; return 0u;
}

void Throttle_Sim(int permille)
{
  s_sim = (permille < 0) ? -1 : (permille > 1000 ? 1000 : permille);
}

/* Restrict the throttle to one source, or THR_SRC_NONE for auto-detect.
 * Used by the mode manager to make "PWM" and "analog" distinct modes. */
void Throttle_ForceSource(uint8_t src) { s_force = src; }

static float deadband(float n)
{
  if (n < THR_DEADBAND_LO) return 0.0f;
  if (n > THR_DEADBAND_HI) return 1.0f;
  return (n - THR_DEADBAND_LO) / (THR_DEADBAND_HI - THR_DEADBAND_LO);
}

void Throttle_Update(void)
{
  static uint32_t last = 0;
  uint32_t now = HAL_GetTick();
  float dt = (last == 0) ? 0.0f : (float)(now - last) * 0.001f;
  last = now;

  /* raw acquisition */
  g_thr_araw = BspAdc_Read(&hadc2, THROTTLE_ADC_CH);

  uint8_t pwm_ok = 0;
  if ((now - s_pwm_stamp) < 100u && s_period > 100u && s_period < 1000000u)
  {
    uint32_t d = (s_high * 1000u) / s_period;
    if (d > 1000u) d = 1000u;
    g_thr_duty_pm = (uint16_t)d;
    pwm_ok = 1;
    /* long frame period => RC servo => decode pulse WIDTH, not duty cycle */
    s_pwm_rc = (s_period > PWM_RC_PERIOD_US) ? 1u : 0u;
  }
  else
  {
    g_thr_duty_pm = 0;
    s_pwm_rc = 0;
  }

  /* forced-source override (mode manager) */
  if (s_force == THR_SRC_ANALOG) pwm_ok = 0;

  float target;
  if (s_sim >= 0)
  {
    g_thr_src = THR_SRC_NONE;
    target = (float)s_sim / 1000.0f;
  }
  else if (pwm_ok)
  {
    g_thr_src = THR_SRC_PWM;
    if (s_pwm_rc)                            /* RC servo: map pulse width */
    {
      float span = (float)s_pwmax - (float)s_pwmin;
      if (span < 1.0f) span = 1.0f;          /* guard bad/uncalibrated range */
      float n = ((float)s_high - (float)s_pwmin) / span;
      if (n < 0.0f) n = 0.0f;
      if (n > 1.0f) n = 1.0f;
      target = deadband(n);
    }
    else                                     /* duty-cycle PWM throttle */
    {
      target = deadband((float)g_thr_duty_pm / 1000.0f);
    }
  }
  else if (s_force == THR_SRC_PWM)
  {
    g_thr_src = THR_SRC_PWM;        /* PWM selected but no signal -> 0 */
    target = 0.0f;
  }
  else
  {
    g_thr_src = THR_SRC_ANALOG;
    float span = (float)s_amax - (float)s_amin;
    if (span == 0.0f) span = 1.0f;         /* guard a not-yet-calibrated range */
    float n = ((float)g_thr_araw - (float)s_amin) / span;
    if (n < 0.0f) { n = 0.0f; }
    if (n > 1.0f) { n = 1.0f; }
    target = deadband(n);
  }

  /* slew limit */
  float maxd = THR_SLEW_PER_S * dt;
  float d = target - s_filt;
  if (d >  maxd) d =  maxd;
  if (d < -maxd) d = -maxd;
  s_filt += d;
  if (s_filt < 0.0f) { s_filt = 0.0f; }
  if (s_filt > 1.0f) { s_filt = 1.0f; }
  g_thr_out_pm = (uint16_t)(s_filt * 1000.0f);
}

float Throttle_Get(void) { return s_filt; }
