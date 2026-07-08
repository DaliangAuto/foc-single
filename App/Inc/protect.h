/**
 ******************************************************************************
 * @file    protect.h
 * @brief   [L1/core] Protection + supervisor fault state machine.
 *          Owns bus-voltage sensing and battery-platform detection.
 *          Dynamic OV/UV (per detected cells) + hard floor/cap, fast software
 *          overcurrent (20 kHz ISR), nFAULT decode, I2t foldback, fault latch.
 ******************************************************************************
 */
#ifndef PROTECT_H
#define PROTECT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef enum
{
  FLT_NONE    = 0,
  FLT_OV      = 1 << 0,
  FLT_UV      = 1 << 1,
  FLT_OC      = 1 << 2,   /* software overcurrent */
  FLT_NFAULT  = 1 << 3,   /* DRV nFAULT asserted */
} fault_bits_t;

typedef enum { ST_IDLE = 0, ST_RUN = 1, ST_FAULT = 2 } sys_state_t;

extern volatile uint16_t g_fault;       /* latched fault bits */
extern volatile uint16_t g_warn;        /* live warning bits  */
extern volatile uint8_t  g_sys_state;

/* Bus sensing + platform (owned here; refreshed by Protect_Task) */
extern volatile uint16_t g_vbus_raw;
extern volatile uint16_t g_vbus_mv;
extern volatile uint8_t  g_cells;       /* detected battery cell count (S) */

/* thresholds (mV), computed from detected cell count */
extern volatile uint16_t g_ov_fault_mv, g_ov_warn_mv, g_uv_warn_mv, g_uv_fault_mv;
/* software OC trip level in ADC counts of deviation from zero */
extern volatile uint16_t g_oc_trip_cnt;

/* thermal / continuous-current limiting (I2t) */
extern volatile float g_therm;        /* thermal accumulator (A^2*s)          */
extern volatile float g_iq_cont;      /* continuous current limit [A]         */
extern volatile float g_iq_limit;     /* live allowed |Iq| [A] after foldback */

/* drive torque command cap [mA] (persisted; applied by the drive layer) */
extern volatile uint16_t g_iq_max_ma;

void     Protect_BootDetect(void);      /* settle + average VBUS, detect cells */
void     Protect_Init(void);            /* compute thresholds from g_cells */
void     Protect_NfaultInit(void);      /* DRV nFAULT -> EXTI instant cutoff */
void     Protect_Task(void);            /* slow checks + vbus refresh + LED */
void     Protect_FastOC(void);          /* fast OC check, from 20 kHz ISR */
void     Protect_OnEnable(void);        /* call when PWM is enabled (blanking) */
void     Protect_Clear(void);           /* clear latched fault (if cause gone) */
uint8_t  Protect_Ok(void);              /* 1 if no latched fault */

#ifdef __cplusplus
}
#endif

#endif /* PROTECT_H */
