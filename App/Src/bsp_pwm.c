/**
 ******************************************************************************
 * @file    bsp_pwm.c
 * @brief   [L0/BSP] TIM1 three-phase PWM runtime control + gate safety.
 ******************************************************************************
 */
#include "bsp_pwm.h"
#include "bsp_pins.h"

/* htim1 is defined in main.c; TIM1 base/PWM/dead-time/TRGO2 owned by CubeMX. */

void BspPwm_SetDuty(uint16_t a, uint16_t b, uint16_t c)
{
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, a);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, b);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, c);
}

void BspPwm_ForceGatesOff(void)
{
  GPIO_InitTypeDef g = {0};
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;

  /* High-side inputs: PC0/PC1/PC2 (TIM1_CH1/2/3) */
  g.Pin = PWM_CH1_PIN | PWM_CH2_PIN | PWM_CH3_PIN;
  HAL_GPIO_Init(GPIOC, &g);
  HAL_GPIO_WritePin(GPIOC, PWM_CH1_PIN | PWM_CH2_PIN | PWM_CH3_PIN, GPIO_PIN_RESET);

  /* Low-side inputs: PB13/PB14/PB15 (TIM1_CH1N/2N/3N) */
  g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
  HAL_GPIO_Init(GPIOB, &g);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);
}

void BspPwm_GatesToAf(void)
{
  GPIO_InitTypeDef g = {0};
  g.Mode  = GPIO_MODE_AF_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;

  /* PC0/1/2 = TIM1_CH1/2/3 (AF2) */
  g.Alternate = GPIO_AF2_TIM1;
  g.Pin = PWM_CH1_PIN | PWM_CH2_PIN | PWM_CH3_PIN;
  HAL_GPIO_Init(GPIOC, &g);

  /* PB13/PB14 = CH1N/CH2N (AF6) */
  g.Alternate = GPIO_AF6_TIM1;
  g.Pin = GPIO_PIN_13 | GPIO_PIN_14;
  HAL_GPIO_Init(GPIOB, &g);

  /* PB15 = CH3N (AF4) */
  g.Alternate = GPIO_AF4_TIM1;
  g.Pin = GPIO_PIN_15;
  HAL_GPIO_Init(GPIOB, &g);
}

void BspPwm_StartAll(void)
{
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4);   /* OC4REF -> TRGO2 (ADC trigger) */
}

void BspPwm_StopAll(void)
{
  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_3);
  HAL_TIM_OC_Stop(&htim1, TIM_CHANNEL_4);
}

void BspPwm_MoeOn(void)  { __HAL_TIM_MOE_ENABLE(&htim1);  }
void BspPwm_MoeOff(void) { __HAL_TIM_MOE_DISABLE(&htim1); }
