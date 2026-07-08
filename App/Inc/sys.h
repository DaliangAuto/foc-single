/**
 ******************************************************************************
 * @file    sys.h
 * @brief   [L1/core] Tiny inversion-of-control glue so the core layer never
 *          includes app headers:
 *            - Sys_Service(): pumped during long blocking core operations
 *              (calibration); the app layer injects its supervisory pump
 *              (protection, watchdog, comms).
 *            - Sys_Log(): printf-style progress reporting; the app layer
 *              injects the CLI sink (or nothing in a production build).
 ******************************************************************************
 */
#ifndef SYS_H
#define SYS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern void (*g_sys_service_fn)(void);          /* set by app_main  */
extern void (*g_sys_log_fn)(const char *msg);   /* set by app_cli   */

void Sys_Service(void);                   /* safe no-op if unset */
void Sys_Log(const char *fmt, ...);       /* formats, then forwards */
void Sys_DelayServiced(uint32_t ms);      /* HAL_Delay that keeps servicing */

#ifdef __cplusplus
}
#endif

#endif /* SYS_H */
