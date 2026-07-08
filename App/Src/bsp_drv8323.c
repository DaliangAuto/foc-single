/**
 ******************************************************************************
 * @file    bsp_drv8323.c
 * @brief   [L0/BSP] DRV8323 SPI access + FOC configuration.
 ******************************************************************************
 */
#include "bsp_drv8323.h"
#include "bsp_pins.h"

/* hspi1 is defined in main.c; SPI1 (16-bit, mode 1, /64, soft NSS) is owned
 * by CubeMX MX_SPI1_Init. CS (PD2) is a plain GPIO driven here. */

static inline void drv_cs_low(void)  { HAL_GPIO_WritePin(DRV_CS_PORT, DRV_CS_PIN, GPIO_PIN_RESET); }
static inline void drv_cs_high(void) { HAL_GPIO_WritePin(DRV_CS_PORT, DRV_CS_PIN, GPIO_PIN_SET);   }

uint16_t DRV_ReadReg(uint8_t addr)
{
  uint16_t tx = (uint16_t)((1u << 15) | ((uint16_t)(addr & 0x0Fu) << 11));
  uint16_t rx = 0;
  drv_cs_low();
  HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)&tx, (uint8_t *)&rx, 1, 10);
  drv_cs_high();
  return rx & DRV_REG_DATA_MASK;
}

void DRV_WriteReg(uint8_t addr, uint16_t data)
{
  uint16_t tx = (uint16_t)(((uint16_t)(addr & 0x0Fu) << 11) | (data & DRV_REG_DATA_MASK));
  uint16_t rx = 0;
  drv_cs_low();
  HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)&tx, (uint8_t *)&rx, 1, 10);
  drv_cs_high();
}

/* FOC configuration (see docs/hardware 固件配置表 §5):
 *   DRIVER_CTRL 0x02 = 0x000 : 6x PWM mode (default)
 *   OCP_CTRL    0x05 = 0x019 : VDS_LVL=0.6V, OCP_DEG=4us, DEAD_TIME=50ns,
 *                              OCP_MODE=latch (hardware backstop - keep latch)
 *   CSA_CTRL    0x06 = 0x243 : CSA_GAIN=10V/V, VREF_DIV=/2 (bidir), SEN_LVL=1V
 */
void DRV_ConfigureFoc(void)
{
  DRV_WriteReg(DRV_REG_DRIVER_CTRL, 0x000);
  DRV_WriteReg(DRV_REG_OCP_CTRL,    0x019);
  DRV_WriteReg(DRV_REG_CSA_CTRL,    0x243);
}
