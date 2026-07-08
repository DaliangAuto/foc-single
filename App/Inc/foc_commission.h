/**
 ******************************************************************************
 * @file    foc_commission.h
 * @brief   [L1/core] One-shot motor self-commissioning ("learn"): works for
 *          ANY brushless motor, no nameplate needed.
 *            1) current-sense zero at zero vector
 *            2) hall<->angle map (current-controlled align sweep, open-loop
 *               voltage fallback)
 *            3) phase R and L self-measurement (align + voltage step)
 *            4) current-loop gain autotune (kp=L*wc/Vbus, ki=R*wc/Vbus)
 *            5) persist to flash
 *          Blocking (seconds); pumps Sys_Service() so protection and the spin
 *          watchdog stay alive. Progress is reported through Sys_Log().
 ******************************************************************************
 */
#ifndef FOC_COMMISSION_H
#define FOC_COMMISSION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

uint8_t Commission_Learn(void);                       /* full learn; 1 = OK  */
uint8_t Commission_MeasureRL(float *R_out, float *L_out);  /* 1 on good fit  */
/* Fit R,L from the scope-captured d-axis step (channel 0 = Id in mA). */
void    Commission_FitStep(float vd_volts, float *R, float *L, float *idss);

#ifdef __cplusplus
}
#endif

#endif /* FOC_COMMISSION_H */
