/**
 ******************************************************************************
 * @file    bsp_flash.c
 * @brief   [L0/BSP] Calibration-page erase/program primitives.
 ******************************************************************************
 */
#include "bsp_flash.h"

volatile uint8_t  g_flash_err = 0;
volatile uint32_t g_flash_hal = 0;
volatile uint32_t g_flash_optr = 0, g_flash_bank = 0, g_flash_page = 0, g_flash_postera = 0;

uint8_t BspFlash_EraseWrite(uint32_t addr, const uint64_t *dw, uint32_t n_dw)
{
  /* STM32G4 cat-3 dual-bank boundary is fixed at 0x08040000 (max-512KB map);
   * a 256KB G473RC is entirely bank 1 (128 x 2KB pages). Getting this wrong
   * erases the wrong page -> PGS (0xA8). */
  uint32_t page, bank, page_sz;
  if (READ_BIT(FLASH->OPTR, FLASH_OPTR_DBANK))
  {
    page_sz = 2048u;
    if (addr < 0x08040000u) { bank = FLASH_BANK_1; page = (addr - 0x08000000u) / page_sz; }
    else                    { bank = FLASH_BANK_2; page = (addr - 0x08040000u) / page_sz; }
  }
  else
  {
    page_sz = 4096u; bank = FLASH_BANK_1; page = (addr - 0x08000000u) / page_sz;
  }

  g_flash_err = 0; g_flash_hal = 0;
  g_flash_optr = FLASH->OPTR; g_flash_bank = bank; g_flash_page = page;

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
  FLASH_EraseInitTypeDef er = {0};
  er.TypeErase = FLASH_TYPEERASE_PAGES;
  er.Banks = bank; er.Page = page; er.NbPages = 1;
  uint32_t err = 0;
  if (HAL_FLASHEx_Erase(&er, &err) != HAL_OK)
  {
    g_flash_err = 1; g_flash_hal = HAL_FLASH_GetError();
    HAL_FLASH_Lock(); return 0;
  }
  g_flash_postera = *(volatile uint32_t *)addr;   /* expect 0xFFFFFFFF */

  uint8_t ok = 1;
  for (uint32_t i = 0; i < n_dw; i++)
  {
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + i * 8u, dw[i]) != HAL_OK)
    { ok = 0; g_flash_err = 2; g_flash_hal = HAL_FLASH_GetError(); break; }
  }
  HAL_FLASH_Lock();
  return ok;
}
