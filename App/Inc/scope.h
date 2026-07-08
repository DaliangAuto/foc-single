/**
 ******************************************************************************
 * @file    scope.h
 * @brief   [L1/core] On-board high-rate scope: captures the FOC state at the
 *          20 kHz ISR rate into RAM so real current/angle waveforms can be
 *          inspected without an external instrument. Armed by the app layer,
 *          filled in the ISR, read out via the accessors (app_cli dumps CSV).
 ******************************************************************************
 */
#ifndef SCOPE_H
#define SCOPE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define SCOPE_N   1000u   /* samples per channel (50 ms @ 20 kHz, x decim) */
#define SCOPE_CH  6u      /* id_ma, iq_ma, iqref_ma, vd_m, vq_m, th_ddeg   */

void     Scope_Arm(uint16_t decim);  /* start capture; decim>=1 stretches window */
void     Scope_Sample(void);         /* call from the 20 kHz ISR */
uint16_t Scope_Count(void);
uint8_t  Scope_Busy(void);
uint16_t Scope_Decim(void);
const int16_t *Scope_Data(uint8_t ch);   /* NULL if ch out of range */

#ifdef __cplusplus
}
#endif

#endif /* SCOPE_H */
