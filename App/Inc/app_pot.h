/**
 ******************************************************************************
 * @file    app_pot.h
 * @brief   [L2/app] On-board potentiometer command source (ADC5_IN1 / PA8),
 *          conditioned 0..1 with deadband + slew, like the throttle.
 ******************************************************************************
 */
#ifndef APP_POT_H
#define APP_POT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern volatile uint16_t g_pot_raw;     /* raw ADC count */
extern volatile uint16_t g_pot_out_pm;  /* conditioned output 0..1000 */

void  Pot_Init(void);
void  Pot_Update(void);                 /* call periodically (slow loop) */
float Pot_Get(void);                    /* conditioned 0..1 */
void  Pot_SetRange(uint16_t min_raw, uint16_t max_raw);
void  Pot_GetRange(uint16_t *min_raw, uint16_t *max_raw);
void  Pot_CalMin(void);                  /* capture present raw as zero endpoint */
void  Pot_CalMax(void);                  /* capture present raw as full endpoint */

#ifdef __cplusplus
}
#endif

#endif /* APP_POT_H */
