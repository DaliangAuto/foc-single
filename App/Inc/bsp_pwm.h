/**
 ******************************************************************************
 * @file    bsp_pwm.h
 * @brief   [L0/BSP] TIM1 three-phase complementary PWM.
 *          Center-aligned, ARR 4250 -> 20 kHz, RCR 1, deadtime ~500 ns,
 *          TRGO2 = OC4REF (injected-ADC trigger near counter top).
 *          Base init is owned by CubeMX MX_TIM1_Init; this module owns the
 *          runtime sequencing (duty, start/stop, MOE, gate safety).
 ******************************************************************************
 */
#ifndef BSP_PWM_H
#define BSP_PWM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define BSP_PWM_ARR       4250u          /* 170MHz/(2*4250) = 20 kHz        */
#define BSP_PWM_HALF      (BSP_PWM_ARR / 2u)
#define BSP_PWM_DEADTIME  85u            /* 85 * 5.88ns ~= 500 ns           */
#define BSP_PWM_CCR4_TRIG (BSP_PWM_ARR - 10u)

extern TIM_HandleTypeDef htim1;

void BspPwm_SetDuty(uint16_t a, uint16_t b, uint16_t c);  /* CCR1..3 */
/* Force all six gate-input pins to plain GPIO LOW: every FET commanded off
 * regardless of timer state. The safe state - call before waking the DRV. */
void BspPwm_ForceGatesOff(void);
void BspPwm_GatesToAf(void);      /* hand the 6 pins back to TIM1            */
void BspPwm_StartAll(void);       /* CH1..3 + complements + CH4 trigger      */
void BspPwm_StopAll(void);
void BspPwm_MoeOn(void);          /* master output enable                    */
void BspPwm_MoeOff(void);         /* instant gate cutoff (ISR-safe)          */

#ifdef __cplusplus
}
#endif

#endif /* BSP_PWM_H */
