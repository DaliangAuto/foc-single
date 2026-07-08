/**
 ******************************************************************************
 * @file    bsp_flash.h
 * @brief   [L0/BSP] Flash page erase + double-word program for the
 *          calibration page. STM32G4 cat-3 (G473) bank/page arithmetic.
 ******************************************************************************
 */
#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* diagnostics: 0 ok, 1 erase fail, 2 program fail */
extern volatile uint8_t  g_flash_err;
extern volatile uint32_t g_flash_hal;
extern volatile uint32_t g_flash_optr, g_flash_bank, g_flash_page, g_flash_postera;

/* Erase the page containing addr, then program n_dw double-words from dw.
 * Returns 1 on success. */
uint8_t BspFlash_EraseWrite(uint32_t addr, const uint64_t *dw, uint32_t n_dw);

#ifdef __cplusplus
}
#endif

#endif /* BSP_FLASH_H */
