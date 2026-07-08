/**
 ******************************************************************************
 * @file    app_main.h
 * @brief   [L2/app] Boot orchestration + main supervisory loop.
 *          Board_Init()/Board_Loop() are called from Core/Src/main.c.
 ******************************************************************************
 */
#ifndef APP_MAIN_H
#define APP_MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Live-debug snapshot (readable over SWD without the serial cable). */
extern volatile uint32_t g_heartbeat;   /* increments every main-loop pass */
extern volatile uint32_t g_sysclk_hz;
extern volatile uint16_t g_drv_regs[7];
extern volatile uint8_t  g_nfault;
extern volatile uint32_t g_magic;       /* 0xF0C51A11 marker in RAM */
extern volatile uint16_t g_ia_raw, g_ib_raw, g_ic_raw;
extern volatile uint8_t  g_hall;        /* 3-bit hall state snapshot */

void Board_Init(void);
void Board_Loop(void);
void Board_KickWatchdog(void);           /* refresh drive/spin auto-stop */
void Board_ServiceDuringBlocking(void);  /* pump supervision in long ops */

#ifdef __cplusplus
}
#endif

#endif /* APP_MAIN_H */
