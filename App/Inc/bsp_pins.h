/**
 ******************************************************************************
 * @file    bsp_pins.h
 * @brief   [L0/BSP] Single source of truth for the board pin map.
 *          Derived from docs/hardware/FOC_Single_规格书_V1.0 §5.2 and the
 *          firmware configuration table.
 ******************************************************************************
 */
#ifndef BSP_PINS_H
#define BSP_PINS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ------------------------------------------------------------------ */
/* Three-phase PWM (TIM1 advanced timer)                               */
/* ------------------------------------------------------------------ */
#define PWM_CH1_PORT      GPIOC      /* TIM1_CH1  */
#define PWM_CH1_PIN       GPIO_PIN_0 /* PC0       */
#define PWM_CH2_PORT      GPIOC      /* TIM1_CH2  */
#define PWM_CH2_PIN       GPIO_PIN_1 /* PC1       */
#define PWM_CH3_PORT      GPIOC      /* TIM1_CH3  */
#define PWM_CH3_PIN       GPIO_PIN_2 /* PC2       */
/* Complementary outputs: PB13=CH1N, PB14=CH2N, PB15=CH3N */

/* ------------------------------------------------------------------ */
/* Phase current sense -> DRV8323 CSA -> ADC1                          */
/* SOA=ADC1_IN1/PA0, SOB=ADC1_IN2/PA1, SOC=ADC1_IN3/PA2                */
/* ------------------------------------------------------------------ */
#define ISENSE_A_ADC_CH   ADC_CHANNEL_1
#define ISENSE_B_ADC_CH   ADC_CHANNEL_2
#define ISENSE_C_ADC_CH   ADC_CHANNEL_3

/* Bus voltage sense: ADC4_IN3 / PB12 */
#define VBUS_ADC_CH       ADC_CHANNEL_3

/* Throttle: analog ADC2_IN3/PA6, PWM capture TIM2_CH4/PA3 */
#define THROTTLE_ADC_CH   ADC_CHANNEL_3   /* on ADC2 */

/* On-board potentiometer: ADC5_IN1 / PA8 */
#define POT_ADC_CH        ADC_CHANNEL_1   /* on ADC5 */

/* ------------------------------------------------------------------ */
/* DRV8323 control (SPI1: SCK=PB3, MISO=PB4, MOSI=PB5, CS=PD2 sw)      */
/* ------------------------------------------------------------------ */
#define DRV_CS_PORT       GPIOD
#define DRV_CS_PIN        GPIO_PIN_2     /* PD2  software CS          */
#define DRV_ENABLE_PORT   GPIOC
#define DRV_ENABLE_PIN    GPIO_PIN_4     /* PC4  ENABLE               */
#define DRV_CAL_PORT      GPIOC
#define DRV_CAL_PIN       GPIO_PIN_5     /* PC5  CAL                  */
#define DRV_NFAULT_PORT   GPIOB
#define DRV_NFAULT_PIN    GPIO_PIN_1     /* PB1  nFAULT (also -> BKIN)*/

/* ------------------------------------------------------------------ */
/* Hall sensors: TIM4_CH1=PB6, TIM4_CH2=PB7, TIM4_CH4=PB9              */
/* ------------------------------------------------------------------ */
#define HALL_A_PORT       GPIOB
#define HALL_A_PIN        GPIO_PIN_6
#define HALL_B_PORT       GPIOB
#define HALL_B_PIN        GPIO_PIN_7
#define HALL_C_PORT       GPIOB
#define HALL_C_PIN        GPIO_PIN_9

/* ------------------------------------------------------------------ */
/* Discrete control inputs: DIR=PC6, MODE=PC7, BRAKE=PC8               */
/* ------------------------------------------------------------------ */
#define IN_DIR_PORT       GPIOC
#define IN_DIR_PIN        GPIO_PIN_6
#define IN_MODE_PORT      GPIOC
#define IN_MODE_PIN       GPIO_PIN_7
#define IN_BRAKE_PORT     GPIOC
#define IN_BRAKE_PIN      GPIO_PIN_8

/* ------------------------------------------------------------------ */
/* Buzzer + status LEDs (LED pins confirmed on bench)                  */
/* ------------------------------------------------------------------ */
#define BUZZER_PORT       GPIOA
#define BUZZER_PIN        GPIO_PIN_4
#define LED1_PORT         GPIOB
#define LED1_PIN          GPIO_PIN_0
#define LED2_PORT         GPIOB
#define LED2_PIN          GPIO_PIN_11

/* Communication:
 *  USART1 PA9/PA10  : USB CLI (CH340)
 *  USART3 PC10/PC11 : external UART (CN36, unused)
 *  FDCAN1 PA12/PA11 : classic CAN */

#ifdef __cplusplus
}
#endif

#endif /* BSP_PINS_H */
