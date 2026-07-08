/**
 ******************************************************************************
 * @file    motor.h
 * @brief   [L1/core] Motor executive: safe PWM enable/disable sequencing,
 *          current-zero calibration, and the 20 kHz control ISR entry
 *          (ADC1 injected conversion complete).
 *
 *   SAFETY: boot leaves outputs OFF (gates forced GPIO-low, MOE disabled).
 *           Motor_PwmEnable() starts at the 50% zero-vector.
 ******************************************************************************
 */
#ifndef MOTOR_H
#define MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Live current-sense telemetry (raw injected codes + calibrated zero). */
extern volatile uint16_t g_inj_raw[3];
extern volatile uint16_t g_iz[3];
extern volatile uint32_t g_isr_cnt;
extern volatile uint16_t g_hall_seen;   /* bit N set if hall state N observed */
extern volatile uint8_t  g_asc_active;  /* 1 = fault/shutdown ASC short engaged */
extern volatile float    g_asc_engage_pu, g_asc_release_pu;  /* ASC bemf_pu thresholds */

void    Motor_Init(void);          /* injected ADC + DRV config, MOE off */
/* Safe enable sequence: VBUS/platform start gate -> zero-vector + gates AF ->
 * ADC+timer running with MOE off -> settle -> per-enable current-zero
 * recalibration -> OC blanking -> MOE on. Returns 1 if enabled. */
uint8_t Motor_PwmEnable(void);
void    Motor_PwmDisable(void);    /* MOE off, gates->GPIO low (freewheel/safe) */
/* Shutdown SAFE STATE: freewheel at low speed, but hold an Active Short Circuit
 * (3-phase low-side short) when the back-EMF is high enough to back-charge the
 * bus - EV-standard ASC-high / freewheel-low. Hard-cut faults (OC/nFAULT)
 * always freewheel. Use this (not PwmDisable) on faults and drive-off. */
void    Motor_SafeStop(void);
void    Motor_SafeStateService(void);  /* drop ASC->freewheel once slowed; poll */
uint8_t Motor_IsEnabled(void);
void    Motor_CalibrateZero(void); /* average injected @ zero current -> g_iz */

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_H */
