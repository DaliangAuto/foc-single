/**
 ******************************************************************************
 * @file    protect.c
 * @brief   [L1/core] Protection + fault state machine + bus-voltage sensing.
 ******************************************************************************
 */
#include "protect.h"
#include "app_config.h"
#include "bsp_pins.h"
#include "bsp_pwm.h"
#include "bsp_adc.h"
#include "motor.h"
#include "foc.h"
#include <math.h>

volatile uint16_t g_fault = 0;
volatile uint16_t g_warn  = 0;
volatile uint8_t  g_sys_state = ST_IDLE;

volatile uint16_t g_vbus_raw = 0;
volatile uint16_t g_vbus_mv  = 0;
volatile uint8_t  g_cells    = 0;

volatile uint16_t g_ov_fault_mv = PROT_HARD_OV_MV, g_ov_warn_mv = 53000;
volatile uint16_t g_uv_warn_mv  = PROT_HARD_UV_MV, g_uv_fault_mv = PROT_HARD_UV_MV;
volatile uint16_t g_oc_trip_cnt = PROT_OC_TRIP_CNT_DEF;   /* ~55 A */

/* I2t thermal model. Conservative framework; constants to be calibrated with
 * thermal data (no NTC on board). */
volatile float g_therm    = 0.0f;
volatile float g_iq_cont  = PROT_IQ_CONT_A_DEF;
volatile float g_iq_limit = PROT_IQ_CONT_A_DEF;

volatile uint16_t g_iq_max_ma = DRIVE_IQ_MAX_MA_DEF;

#define OC_WARN_CNT     1117u             /* ~45 A */

/* Boot-time battery platform detection (S = round(Vboot / 3.7V)).
 * Discard the first ADC reads and average several: the first conversions
 * after init can be unreliable and once mis-detected a 1S platform. */
void Protect_BootDetect(void)
{
  /* Wait for VBUS to stop ramping before sampling. On a cold power-up the buck
   * brings the MCU up at ~6.5V while VBUS is still rising to the pack voltage;
   * sampling mid-ramp under-counts cells -> OV threshold set too low. Bail out
   * on a timeout for a slow/oscillating supply (Protect_Task then corrects the
   * count at runtime once it settles). */
  uint16_t prev = 0;
  uint32_t t0 = HAL_GetTick();
  for (;;)
  {
    uint16_t mv = (uint16_t)(ADC_VbusVolts(BspAdc_ReadVbusRaw()) * 1000.0f);
    if (prev != 0)
    {
      int32_t d = (int32_t)mv - (int32_t)prev; if (d < 0) d = -d;
      if (d < (int32_t)(mv / 32u)) break;      /* two reads within ~3% -> settled */
    }
    prev = mv;
    if (HAL_GetTick() - t0 > 600u) break;       /* slow supply -> give up, timeout */
    HAL_Delay(10);
  }

  uint32_t acc = 0;
  for (int i = 0; i < 12; i++)
  {
    uint16_t r = BspAdc_ReadVbusRaw();
    if (i >= 4) acc += r;
    HAL_Delay(2);
  }
  g_vbus_raw = (uint16_t)(acc / 8u);
  g_vbus_mv  = (uint16_t)(ADC_VbusVolts(g_vbus_raw) * 1000.0f);
  float vb = ADC_VbusVolts(g_vbus_raw);
  if (g_vbus_mv < PROT_VBUS_DETECT_MIN_MV)
  {
    /* Bus too low to trust (collapsed supply / USB-only power): platform
     * unknown -> the motor start gate stays closed; re-detected in
     * Protect_Task once the bus recovers. Cures the "1S misdetection after
     * a dragged-down supply" incident. */
    g_cells = 0;
    return;
  }
  g_cells = (uint8_t)((vb / 3.7f) + 0.5f);
  if (g_cells < 1) g_cells = 1;
}

/* Compute UV/OV thresholds from the detected cell count (per-cell limits, with
 * absolute hard floor/cap). Split out so a runtime cell re-detect can recompute
 * without clearing the fault latch the way Protect_Init does. */
static void protect_apply_thresholds(void)
{
  uint32_t s = g_cells;
  if (s < 1) s = 1;
  uint32_t uvf = s * 3000u;  if (uvf < PROT_HARD_UV_MV) uvf = PROT_HARD_UV_MV;
  uint32_t ovf = s * 4350u;  if (ovf > PROT_HARD_OV_MV) ovf = PROT_HARD_OV_MV;
  g_uv_fault_mv = (uint16_t)uvf;
  g_uv_warn_mv  = (uint16_t)(s * 3300u);
  g_ov_warn_mv  = (uint16_t)(s * 4250u);
  g_ov_fault_mv = (uint16_t)ovf;
}

/* Set once the platform (cell count) has been confirmed on a settled bus. OV
 * latching is suppressed until then so a cold power-up caught mid-ramp - where
 * the cell count (and thus the OV threshold) is not yet trustworthy - cannot
 * false-trip. */
static volatile uint8_t s_platform_ok = 0;

void Protect_Init(void)
{
  protect_apply_thresholds();
  g_fault = 0; g_warn = 0; g_sys_state = ST_IDLE;
}

/* Latch a fault and take the motor to its safe state. Overcurrent / DRV faults
 * are a hard cut (MOE off, freewheel) - never re-short into them. Bus faults
 * (OV = bus pumped, UV = supply/contactor lost while spinning) take the
 * EV-standard ASC-high / freewheel-low safe state so the back-EMF is soaked in
 * the windings instead of force-rectifying into the bus / battery. */
static void trip(uint16_t bit)
{
  g_fault |= bit;
  g_sys_state = ST_FAULT;
  if (bit & (FLT_OC | FLT_NFAULT)) BspPwm_MoeOff();   /* instant gate cutoff */
  Motor_SafeStop();
}

static volatile uint16_t s_oc_settle = 0;   /* ISR samples to ignore after enable */
static volatile uint16_t s_oc_db = 0;       /* consecutive over-limit samples */
static volatile uint32_t s_uv_blank_ms = 0; /* UV trip suppressed until this tick */

void Protect_OnEnable(void)
{
  s_oc_settle = PROT_OC_BLANK_ISR;
  s_oc_db = 0;
  s_uv_blank_ms = HAL_GetTick() + START_UV_BLANK_MS;  /* startup UV blanking */
}

void Protect_FastOC(void)
{
  if (s_oc_settle) { s_oc_settle--; return; }

  int32_t da = (int32_t)g_inj_raw[0] - (int32_t)g_iz[0];
  int32_t db = (int32_t)g_inj_raw[1] - (int32_t)g_iz[1];
  int32_t dc = (int32_t)g_inj_raw[2] - (int32_t)g_iz[2];
  if (da < 0) da = -da;
  if (db < 0) db = -db;
  if (dc < 0) dc = -dc;
  int32_t lim = (int32_t)g_oc_trip_cnt;
  if (da > lim || db > lim || dc > lim)
  {
    if (++s_oc_db >= PROT_OC_DEBOUNCE) trip(FLT_OC);
  }
  else
  {
    s_oc_db = 0;
  }
}

void Protect_Task(void)
{
  /* refresh bus voltage every PROT_VBUS_PERIOD_MS (the polled read costs a
   * few us) and run the debounced UV/OV decisions on fresh samples only. */
  static uint32_t tvb = 0;
  static uint8_t  s_uv_cnt = 0, s_ov_cnt = 0;
  uint32_t tnow0 = HAL_GetTick();
  if (tnow0 - tvb >= PROT_VBUS_PERIOD_MS)
  {
    tvb = tnow0;
    g_vbus_raw = BspAdc_ReadVbusRaw();
    g_vbus_mv  = (uint16_t)(ADC_VbusVolts(g_vbus_raw) * 1000.0f);

    /* Cell-count detection is only trustworthy on a SETTLED bus. Track bus
     * stability; whenever a stable idle bus disagrees with g_cells, (re)detect
     * the platform and recompute thresholds (this also covers a boot on a
     * collapsed bus, and a boot-ramp under-count that BootDetect missed). While
     * detecting during a ramp the OV threshold stays ~7%+ above the live
     * voltage (det = round(V/3.7), OV = det*4350), so OV cannot false-trip; and
     * OV latching is suppressed outright until the platform is confirmed once. */
    static uint16_t s_prev_mv = 0;
    static uint8_t  s_stab = 0;
    int32_t dv = (int32_t)g_vbus_mv - (int32_t)s_prev_mv; if (dv < 0) dv = -dv;
    s_prev_mv = g_vbus_mv;
    if (g_vbus_mv >= PROT_VBUS_DETECT_MIN_MV && dv < (int32_t)(g_vbus_mv / 32u))
    {
      if (s_stab < 250) s_stab++;
    }
    else s_stab = 0;

    if (s_stab >= PROT_UVOV_DEBOUNCE && !Motor_IsEnabled())   /* settled + idle */
    {
      uint8_t det = (uint8_t)(((float)g_vbus_mv / 3700.0f) + 0.5f);
      if (det < 1) det = 1;
      if (det != g_cells)
      {
        g_cells = det;
        uint16_t keep = g_fault;
        protect_apply_thresholds();       /* recompute, keep any real latch */
        g_fault = keep;
        /* an OV latched under an old (too-low) boot-ramp threshold that the
         * corrected threshold no longer considers over -> clear the artifact */
        if ((g_fault & FLT_OV) && g_vbus_mv <= g_ov_fault_mv) g_fault &= ~FLT_OV;
        if (!g_fault) g_sys_state = Motor_IsEnabled() ? ST_RUN : ST_IDLE;
      }
      s_platform_ok = 1;                  /* thresholds now trustworthy */
    }

    /* debounced UV/OV (~25ms). OV only latches once the platform is confirmed
     * on a settled bus (else a cold-boot ramp / turn-on overshoot false-trips).
     * UV only faults while running (boot/idle sag is not a fault). */
    if (s_platform_ok && g_vbus_mv > g_ov_fault_mv)
    {
      if (++s_ov_cnt >= PROT_UVOV_DEBOUNCE) { s_ov_cnt = 0; trip(FLT_OV); }
    }
    else s_ov_cnt = 0;
    if (g_vbus_mv < g_uv_fault_mv && Motor_IsEnabled() &&
        (int32_t)(tnow0 - s_uv_blank_ms) >= 0)   /* past the startup blank window */
    {
      if (++s_uv_cnt >= PROT_UVOV_DEBOUNCE) { s_uv_cnt = 0; trip(FLT_UV); }
    }
    else s_uv_cnt = 0;
  }

  uint16_t w = 0;
  uint16_t vb = g_vbus_mv;

  /* nFAULT (active low) - poll path is the cleanup backstop; the EXTI below
   * already cut MOE within microseconds. */
  if (HAL_GPIO_ReadPin(DRV_NFAULT_PORT, DRV_NFAULT_PIN) == GPIO_PIN_RESET)
  {
    if (Motor_IsEnabled()) trip(FLT_NFAULT);
  }

  if (vb > g_ov_warn_mv) w |= FLT_OV;
  if (vb < g_uv_warn_mv) w |= FLT_UV;
  g_warn = w;

  /* release an engaged ASC safe-state once the rotor has slowed out of the
   * back-charge envelope (below which freewheeling is safe and ASC would only
   * add a wheel-locking brake torque). */
  Motor_SafeStateService();

  /* --- I2t thermal model + continuous-current foldback --- */
  static uint32_t tlast = 0;
  uint32_t tnow = HAL_GetTick();
  float dt = (tlast == 0) ? 0.0f : (float)(tnow - tlast) * 0.001f;
  tlast = tnow;
  float im = fabsf(g_iq_meas);
  g_therm += (im * im - g_therm / PROT_THERM_TAU_S) * dt;
  if (g_therm < 0.0f) g_therm = 0.0f;

  float therm_full = g_iq_cont * g_iq_cont * PROT_THERM_TAU_S;
  float lim = g_iq_cont;
  if (g_therm > 0.8f * therm_full)                        /* foldback last 20% */
  {
    float f = (therm_full - g_therm) / (0.2f * therm_full);
    if (f < 0.0f) f = 0.0f;
    if (f > 1.0f) f = 1.0f;
    lim = g_iq_cont * f;
  }
  /* regen foldback: bus rising toward OV (regen has nowhere to go) -> derate */
  if (vb > g_ov_warn_mv)
  {
    float r = (float)(g_ov_fault_mv - vb) / (float)(g_ov_fault_mv - g_ov_warn_mv);
    if (r < 0.0f) r = 0.0f;
    if (r > 1.0f) r = 1.0f;
    lim *= r;
  }
  g_iq_limit = lim;

  /* Status LED (PC9, active low): fast blink while faulted. When healthy the
   * LED belongs to the 2 Hz heartbeat in Board_Loop(), so leave it alone. */
  static uint32_t t = 0;
  if (g_fault)
  {
    if (HAL_GetTick() - t >= 100u) { t = HAL_GetTick(); LED_Toggle(); }
  }

  if (g_sys_state != ST_FAULT)
    g_sys_state = Motor_IsEnabled() ? ST_RUN : ST_IDLE;
}

/* nFAULT EXTI: the DRV pulls PB1 low on a hardware fault (VDS-OCP, gate
 * fault, UVLO...). Highest-priority ISR kills the gates within microseconds;
 * the Protect_Task poll then finishes the orderly teardown. */
void Protect_NfaultInit(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin  = DRV_NFAULT_PIN;
  g.Mode = GPIO_MODE_IT_FALLING;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(DRV_NFAULT_PORT, &g);
  __HAL_GPIO_EXTI_CLEAR_IT(DRV_NFAULT_PIN);
  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);   /* above the 20 kHz control ISR */
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);
}

void EXTI1_IRQHandler(void)
{
  __HAL_GPIO_EXTI_CLEAR_IT(DRV_NFAULT_PIN);
  if (Motor_IsEnabled())
  {
    BspPwm_MoeOff();                /* instant gate cutoff */
    FOC_Stop();
    g_fault |= FLT_NFAULT;
    g_sys_state = ST_FAULT;
  }
}

void Protect_Clear(void)
{
  /* only clear if the cause is gone */
  uint16_t vb = g_vbus_mv;
  uint8_t nf = (HAL_GPIO_ReadPin(DRV_NFAULT_PORT, DRV_NFAULT_PIN) == GPIO_PIN_SET);
  if (vb <= g_ov_fault_mv && vb >= g_uv_fault_mv && nf)
  {
    g_fault = 0;
    g_sys_state = ST_IDLE;
  }
}

uint8_t Protect_Ok(void) { return g_fault == 0; }
