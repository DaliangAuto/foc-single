/**
 ******************************************************************************
 * @file    foc_speed.h
 * @brief   [L1/core] Speed PI outer loop (current loop is the inner loop).
 *          Operates on electrical speed [eHz] from the hall observer so no
 *          pole-pair knowledge is required; output is the Iq reference,
 *          clamped to the live protection limit. Runs at 1 kHz (decimated
 *          inside the 20 kHz control ISR).
 ******************************************************************************
 */
#ifndef FOC_SPEED_H
#define FOC_SPEED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern volatile float g_spd_kp;      /* A per eHz of speed error */
extern volatile float g_spd_ki;      /* A per eHz*s */
extern volatile float g_spd_ref_hz;  /* commanded electrical speed [eHz] */
extern volatile float g_spd_fb_hz;   /* filtered feedback [eHz] */
extern volatile uint8_t g_spd_active;

void Speed_SetRef(float ehz);        /* enter/refresh speed mode */
void Speed_Stop(void);               /* leave speed mode (torque passthrough) */
void Speed_Update(void);             /* called at 1 kHz from the control ISR */

#ifdef __cplusplus
}
#endif

#endif /* FOC_SPEED_H */
