/**
 ******************************************************************************
 * @file    sys.c
 * @brief   [L1/core] Service/log callback glue.
 ******************************************************************************
 */
#include "sys.h"
#include <stdarg.h>
#include <stdio.h>

void (*g_sys_service_fn)(void) = 0;
void (*g_sys_log_fn)(const char *msg) = 0;

void Sys_Service(void)
{
  if (g_sys_service_fn) g_sys_service_fn();
}

void Sys_Log(const char *fmt, ...)
{
  if (!g_sys_log_fn) return;
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  g_sys_log_fn(buf);
}

void Sys_DelayServiced(uint32_t ms)
{
  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < ms)
  {
    Sys_Service();
    HAL_Delay(1);
  }
}
