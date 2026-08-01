/**
 ******************************************************************************
 * @file    bsp_adc.h
 * @brief   [L0/BSP] All four ADCs.
 *            ADC1 : injected group IN1/2/3 (phase currents), triggered by
 *                   TIM1 TRGO2 = OC4REF; also polled regular reads at rest.
 *            ADC2 : analog throttle IN9/PC3 (polled).
 *            ADC4 : VBUS (polled).
 *            ADC5 : on-board potentiometer (polled).
 *          Handles for ADC1/4/5 are defined in main.c (CubeMX); hadc2 is
 *          defined in bsp_adc.c because Rev. 2.0 leaves the ADC2 peripheral
 *          disabled in the .ioc. This module authoritatively re-inits them all
 *          so a CubeMX regen cannot break the configuration.
 ******************************************************************************
 */
#ifndef BSP_ADC_H
#define BSP_ADC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Hardware scaling (board design constants) */
#define ADC_VBUS_DIVIDER   21.0f
#define ADC_VREF           3.3f
#define ADC_FULL_SCALE     4096.0f
#define ADC_CURR_A_PER_CNT 0.0403f   /* 2 mOhm shunt, CSA x10 */
#define ADC_CURR_ZERO_CNT  2048      /* nominal zero-current code (1.65V) */

extern ADC_HandleTypeDef hadc1, hadc2, hadc4, hadc5;

void BspAdc_InjectedInit(void);   /* ADC1 base + 3-rank injected + NVIC     */
void BspAdc_InjectedStart(void);  /* start injected conversions (interrupt) */
void BspAdc_InjectedStop(void);
void BspAdc_Adc2Init(void);       /* throttle  */
void BspAdc_Adc4Init(void);       /* VBUS      */
void BspAdc_Adc5Init(void);       /* pot (also sets PA8 analog) */

uint16_t BspAdc_Read(ADC_HandleTypeDef *h, uint32_t ch);  /* generic polled */
uint16_t BspAdc_ReadVbusRaw(void);
uint16_t BspAdc_ReadThrottleRaw(void);         /* ADC2_IN9/PC3, long sample */
uint16_t BspAdc_ReadPhaseRaw(uint8_t phase);   /* 0=A,1=B,2=C (motor idle) */

static inline float ADC_VbusVolts(uint16_t raw)
{
  return (float)raw * (ADC_VREF / ADC_FULL_SCALE) * ADC_VBUS_DIVIDER;
}
static inline float ADC_PhaseAmps(uint16_t raw, uint16_t zero)
{
  return ((float)raw - (float)zero) * ADC_CURR_A_PER_CNT;
}

#ifdef __cplusplus
}
#endif

#endif /* BSP_ADC_H */
