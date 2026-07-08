/**
 ******************************************************************************
 * @file    scope.c
 * @brief   [L1/core] On-board 20 kHz scope buffer.
 ******************************************************************************
 */
#include "scope.h"
#include "foc.h"

static int16_t          s_sc[SCOPE_CH][SCOPE_N];
static uint16_t         s_sc_idx   = 0;
static volatile uint8_t s_sc_arm   = 0;
static uint16_t         s_sc_decim = 1, s_sc_dcnt = 0;

void Scope_Sample(void)
{
  if (!s_sc_arm) return;
  if (++s_sc_dcnt < s_sc_decim) return;
  s_sc_dcnt = 0;
  uint16_t i = s_sc_idx;
  if (i >= SCOPE_N) { s_sc_arm = 0; return; }
  s_sc[0][i] = (int16_t)(g_id_meas * 1000.0f);   /* mA */
  s_sc[1][i] = (int16_t)(g_iq_meas * 1000.0f);   /* mA */
  s_sc[2][i] = (int16_t)(g_iq_ref  * 1000.0f);   /* mA */
  s_sc[3][i] = (int16_t)(g_vd * 1000.0f);        /* milli-pu */
  s_sc[4][i] = (int16_t)(g_vq * 1000.0f);        /* milli-pu */
  s_sc[5][i] = (int16_t)(g_theta * 572.958f);    /* deci-degree 0..3600 */
  s_sc_idx = i + 1;
}

void Scope_Arm(uint16_t decim)
{
  s_sc_arm  = 0;
  s_sc_idx  = 0;
  s_sc_dcnt = 0;
  s_sc_decim = decim ? decim : 1u;
  s_sc_arm  = 1;
}

uint16_t Scope_Count(void) { return s_sc_idx; }
uint8_t  Scope_Busy(void)  { return s_sc_arm; }
uint16_t Scope_Decim(void) { return s_sc_decim; }

const int16_t *Scope_Data(uint8_t ch)
{
  return (ch < SCOPE_CH) ? s_sc[ch] : 0;
}
