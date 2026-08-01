/**
 ******************************************************************************
 * @file    app_throttle.h
 * @brief   [L2/app] Throttle input: analog (ADC2_IN9/PC3) + PWM (TIM2_CH4/
 *          PA3), deadband + slew + source select. Output normalized 0..1.
 ******************************************************************************
 */
#ifndef APP_THROTTLE_H
#define APP_THROTTLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef enum { THR_SRC_NONE = 0, THR_SRC_ANALOG = 1, THR_SRC_PWM = 2 } thr_src_t;

extern TIM_HandleTypeDef htim2;

/* live values (for telemetry) */
extern volatile uint16_t g_thr_araw;     /* analog raw ADC count   */
extern volatile uint16_t g_thr_duty_pm;  /* PWM duty in per-mille  */
extern volatile uint8_t  g_thr_src;      /* active source          */
extern volatile uint16_t g_thr_out_pm;   /* processed output 0..1000 */

void  Throttle_Init(void);
void  Throttle_Update(void);             /* call periodically (slow loop) */
float Throttle_Get(void);                /* processed 0..1 */
void  Throttle_SetAnalogRange(uint16_t min_raw, uint16_t max_raw);
void  Throttle_GetAnalogRange(uint16_t *min_raw, uint16_t *max_raw);
uint8_t Throttle_CalMin(void);           /* capture min endpoint; 1=PWM us, 0=analog raw */
uint8_t Throttle_CalMax(void);           /* capture max endpoint; 1=PWM us, 0=analog raw */
void  Throttle_Sim(int permille);        /* inject test value, <0 to disable */
void  Throttle_ForceSource(uint8_t src); /* THR_SRC_NONE/ANALOG/PWM */
void  Throttle_GetPwmRaw(uint32_t *high_us, uint32_t *period_us,
                         uint32_t *age_ms, uint32_t *edges);  /* capture diagnostic */
void  Throttle_GetPwmCal(uint8_t *is_rc, uint16_t *pw_min, uint16_t *pw_max);
void  Throttle_SetPwmRange(uint16_t pw_min, uint16_t pw_max);  /* restore persisted us range */

#ifdef __cplusplus
}
#endif

#endif /* APP_THROTTLE_H */
