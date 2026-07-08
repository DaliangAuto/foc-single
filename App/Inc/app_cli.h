/**
 ******************************************************************************
 * @file    app_cli.h
 * @brief   [L2/app] Command-table-driven CLI over the bsp_uart byte pipe.
 *          Fully non-blocking (interrupt TX ring; long actions are queued to
 *          the main-loop mode task, never executed in the parser).
 *
 *          APP_CLI_ENABLE=0 (app_config.h) compiles the whole CLI out for a
 *          production image; every call site degrades to a no-op.
 ******************************************************************************
 */
#ifndef APP_CLI_H
#define APP_CLI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "app_config.h"

#if APP_CLI_ENABLE

void     CLI_Init(void);      /* uart bring-up + log-sink registration */
void     CLI_Poll(void);      /* drain RX, echo, dispatch complete lines */
void     CLI_Periodic(void);  /* rate-limited streams ('mon') */
void     CLI_Printf(const char *fmt, ...);
uint16_t CLI_TxFree(void);

#else /* production build: no CLI */

static inline void     CLI_Init(void)     {}
static inline void     CLI_Poll(void)     {}
static inline void     CLI_Periodic(void) {}
static inline uint16_t CLI_TxFree(void)   { return 0xFFFFu; }
#define CLI_Printf(...) ((void)0)

#endif /* APP_CLI_ENABLE */

#ifdef __cplusplus
}
#endif

#endif /* APP_CLI_H */
