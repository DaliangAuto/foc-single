/**
 ******************************************************************************
 * @file    bsp_adc.c
 * @brief   [L0/BSP] ADC1 injected current sampling + polled ADC2/4/5.
 ******************************************************************************
 */
#include "bsp_adc.h"
#include "bsp_pins.h"

/* Handles for ADC1/4/5 are defined in main.c (CubeMX). All are App-
 * authoritative: re-inited here so a regen of MX_ADCx_Init cannot break
 * sampling.
 *
 * hadc2 is defined HERE rather than in main.c: the Rev. 2.0 .ioc assigns
 * PC3 to ADC2_IN9 but leaves the ADC2 peripheral itself disabled, so CubeMX
 * emits neither MX_ADC2_Init() nor the handle. Owning it in the BSP keeps the
 * throttle working regardless of how ADC2 is toggled in CubeMX. */
ADC_HandleTypeDef hadc2;

static void adc_base_init(ADC_HandleTypeDef *h, ADC_TypeDef *inst, uint32_t scan)
{
  h->Instance                   = inst;
  h->Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;  /* 42.5MHz <=60 */
  h->Init.Resolution            = ADC_RESOLUTION_12B;
  h->Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  h->Init.GainCompensation      = 0;
  h->Init.ScanConvMode          = scan;
  h->Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  h->Init.LowPowerAutoWait      = DISABLE;
  h->Init.ContinuousConvMode    = DISABLE;
  h->Init.NbrOfConversion       = 1;
  h->Init.DiscontinuousConvMode = DISABLE;
  h->Init.ExternalTrigConv      = ADC_SOFTWARE_START;
  h->Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
  h->Init.DMAContinuousRequests = DISABLE;
  h->Init.Overrun               = ADC_OVR_DATA_PRESERVED;
  h->Init.OversamplingMode      = DISABLE;
  if (HAL_ADC_Init(h) != HAL_OK) Error_Handler();
  HAL_ADCEx_Calibration_Start(h, ADC_SINGLE_ENDED);
}

void BspAdc_InjectedInit(void)
{
  adc_base_init(&hadc1, ADC1, ADC_SCAN_ENABLE);   /* scan needed: 3 inj ranks */

  ADC_InjectionConfTypeDef inj = {0};
  inj.InjectedNbrOfConversion       = 3;
  inj.InjectedSamplingTime          = ADC_SAMPLETIME_12CYCLES_5;
  inj.InjectedSingleDiff            = ADC_SINGLE_ENDED;
  inj.InjectedOffsetNumber          = ADC_OFFSET_NONE;
  inj.InjectedOffset                = 0;
  inj.InjectedDiscontinuousConvMode = DISABLE;
  inj.AutoInjectedConv              = DISABLE;
  inj.QueueInjectedContext          = DISABLE;
  inj.ExternalTrigInjecConv         = ADC_EXTERNALTRIGINJEC_T1_TRGO2;
  inj.ExternalTrigInjecConvEdge     = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;

  inj.InjectedChannel = ADC_CHANNEL_1; inj.InjectedRank = ADC_INJECTED_RANK_1;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj) != HAL_OK) Error_Handler();
  inj.InjectedChannel = ADC_CHANNEL_2; inj.InjectedRank = ADC_INJECTED_RANK_2;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj) != HAL_OK) Error_Handler();
  inj.InjectedChannel = ADC_CHANNEL_3; inj.InjectedRank = ADC_INJECTED_RANK_3;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj) != HAL_OK) Error_Handler();

  HAL_NVIC_SetPriority(ADC1_2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

void BspAdc_InjectedStart(void) { HAL_ADCEx_InjectedStart_IT(&hadc1); }
void BspAdc_InjectedStop(void)  { HAL_ADCEx_InjectedStop_IT(&hadc1);  }

void BspAdc_Adc2Init(void)
{
  /* PC3 -> analog (ADC2_IN9). MX_GPIO_Init already does this, but ADC2 is not
   * a generated peripheral any more, so keep the pin setup next to its owner. */
  GPIO_InitTypeDef g = {0};
  g.Pin  = GPIO_PIN_3;
  g.Mode = GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;
  __HAL_RCC_GPIOC_CLK_ENABLE();
  HAL_GPIO_Init(GPIOC, &g);

  __HAL_RCC_ADC12_CLK_ENABLE();
  adc_base_init(&hadc2, ADC2, ADC_SCAN_DISABLE);
}

void BspAdc_Adc4Init(void)
{
  /* ADC4 lives on the ADC345 group; its MSP isn't generated, so enable the
   * bus clock here. PB12 is already analog in MX_GPIO_Init. */
  __HAL_RCC_ADC345_CLK_ENABLE();
  adc_base_init(&hadc4, ADC4, ADC_SCAN_DISABLE);
}

void BspAdc_Adc5Init(void)
{
  /* PA8 -> analog (ADC5_IN1), not expressed in the .ioc. */
  GPIO_InitTypeDef g = {0};
  g.Pin  = GPIO_PIN_8;
  g.Mode = GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &g);

  __HAL_RCC_ADC345_CLK_ENABLE();
  adc_base_init(&hadc5, ADC5, ADC_SCAN_DISABLE);
}

static uint16_t adc_read_st(ADC_HandleTypeDef *h, uint32_t ch, uint32_t st)
{
  ADC_ChannelConfTypeDef s = {0};
  s.Channel      = ch;
  s.Rank         = ADC_REGULAR_RANK_1;
  s.SamplingTime = st;
  s.SingleDiff   = ADC_SINGLE_ENDED;
  s.OffsetNumber = ADC_OFFSET_NONE;
  s.Offset       = 0;
  if (HAL_ADC_ConfigChannel(h, &s) != HAL_OK) return 0;
  if (HAL_ADC_Start(h) != HAL_OK) return 0;
  uint16_t v = 0;
  if (HAL_ADC_PollForConversion(h, 5) == HAL_OK)
  {
    v = (uint16_t)HAL_ADC_GetValue(h);
  }
  HAL_ADC_Stop(h);
  return v;
}

uint16_t BspAdc_Read(ADC_HandleTypeDef *h, uint32_t ch)
{
  return adc_read_st(h, ch, ADC_SAMPLETIME_92CYCLES_5);  /* accuracy > speed */
}

uint16_t BspAdc_ReadVbusRaw(void)
{
  return BspAdc_Read(&hadc4, VBUS_ADC_CH);      /* ADC4_IN3 / PB12 */
}

uint16_t BspAdc_ReadThrottleRaw(void)
{
  /* ADC2_IN9 / PC3. The 10k-into-20k divider gives ~6.7 kOhm source
   * impedance; config table V2.0 section 4 requires >= 247.5 cycles or the
   * sample-and-hold cap does not fill and the reading sits low and jittery. */
  return adc_read_st(&hadc2, THROTTLE_ADC_CH, ADC_SAMPLETIME_247CYCLES_5);
}

uint16_t BspAdc_ReadPhaseRaw(uint8_t phase)
{
  uint32_t ch = ISENSE_A_ADC_CH;
  if (phase == 1) ch = ISENSE_B_ADC_CH;
  else if (phase == 2) ch = ISENSE_C_ADC_CH;
  return BspAdc_Read(&hadc1, ch);               /* ADC1_IN1/2/3 = PA0/1/2 */
}

/* ADC1 IRQ: HAL dispatches to HAL_ADCEx_InjectedConvCpltCallback (motor.c). */
void ADC1_2_IRQHandler(void)
{
  HAL_ADC_IRQHandler(&hadc1);
}
