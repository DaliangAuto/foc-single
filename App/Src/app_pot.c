/**
 ******************************************************************************
 * @file    app_pot.c
 * @brief   [L2/app] On-board potentiometer acquisition + conditioning.
 ******************************************************************************
 */
#include "app_pot.h"
#include "app_config.h"
#include "bsp_adc.h"
#include "bsp_pins.h"

volatile uint16_t g_pot_raw    = 0;
volatile uint16_t g_pot_out_pm = 0;

/* raw at knob zero / knob full; inverted (zero > full) is supported */
static uint16_t s_pmin = POT_MIN_DEF;    /* tune via CLI 'potcal' */
static uint16_t s_pmax = POT_MAX_DEF;
static float    s_filt = 0.0f;

void Pot_Init(void)
{
  BspAdc_Adc5Init();
}

/* min_raw = raw at knob zero, max_raw = raw at knob full. min > max is valid
 * and means the pot is wired inverted (wiper voltage falls as the knob is
 * turned up) - the mapping below handles it naturally. */
void Pot_SetRange(uint16_t min_raw, uint16_t max_raw)
{
  if (min_raw != max_raw) { s_pmin = min_raw; s_pmax = max_raw; }
}

void Pot_GetRange(uint16_t *min_raw, uint16_t *max_raw)
{
  if (min_raw) *min_raw = s_pmin;
  if (max_raw) *max_raw = s_pmax;
}

/* Capture the present reading as the zero (min) or full (max) endpoint - turn
 * the knob to each end and call, no need to read and re-type the raw value.
 * min > max (zero end reads higher) is fine: the mapping handles inversion. */
void Pot_CalMin(void) { s_pmin = g_pot_raw; }
void Pot_CalMax(void) { s_pmax = g_pot_raw; }

static float deadband(float n)
{
  if (n < POT_DEADBAND_LO) return 0.0f;
  if (n > POT_DEADBAND_HI) return 1.0f;
  return (n - POT_DEADBAND_LO) / (POT_DEADBAND_HI - POT_DEADBAND_LO);
}

void Pot_Update(void)
{
  static uint32_t last = 0;
  uint32_t now = HAL_GetTick();
  float dt = (last == 0) ? 0.0f : (float)(now - last) * 0.001f;
  last = now;

  g_pot_raw = BspAdc_Read(&hadc5, POT_ADC_CH);
  float span = (float)s_pmax - (float)s_pmin;
  if (span == 0.0f) span = 1.0f;           /* guard a not-yet-calibrated range */
  float n = ((float)g_pot_raw - (float)s_pmin) / span;
  if (n < 0.0f) n = 0.0f;
  if (n > 1.0f) n = 1.0f;
  float target = deadband(n);

  float maxd = POT_SLEW_PER_S * dt;
  float d = target - s_filt;
  if (d >  maxd) d =  maxd;
  if (d < -maxd) d = -maxd;
  s_filt += d;
  if (s_filt < 0.0f) s_filt = 0.0f;
  if (s_filt > 1.0f) s_filt = 1.0f;
  g_pot_out_pm = (uint16_t)(s_filt * 1000.0f);
}

float Pot_Get(void) { return s_filt; }
