/**
 ******************************************************************************
 * @file    bsp_drv8323.h
 * @brief   [L0/BSP] TI DRV8323 three-phase gate driver: SPI register access
 *          + FOC configuration. SPI1: SCK=PB3, MISO=PB4, MOSI=PB5, CS=PD2
 *          (software). Frame = 16 bit, MSB first, mode 1 (CPOL=0, CPHA=1).
 ******************************************************************************
 */
#ifndef BSP_DRV8323_H
#define BSP_DRV8323_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Register addresses (4-bit field [14:11] of the SPI frame) */
#define DRV_REG_FAULT_STAT1   0x00u
#define DRV_REG_FAULT_STAT2   0x01u  /* VGS status */
#define DRV_REG_DRIVER_CTRL   0x02u
#define DRV_REG_GATE_HS       0x03u
#define DRV_REG_GATE_LS       0x04u
#define DRV_REG_OCP_CTRL      0x05u
#define DRV_REG_CSA_CTRL      0x06u

#define DRV_REG_DATA_MASK     0x07FFu /* 11-bit data field */

extern SPI_HandleTypeDef hspi1;

uint16_t DRV_ReadReg(uint8_t addr);
void     DRV_WriteReg(uint8_t addr, uint16_t data);

/* Write the FOC operating configuration (6x PWM, OCP, CSA gain). Call after
 * the DRV is awake (ENABLE high + t_wake). */
void     DRV_ConfigureFoc(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_DRV8323_H */
