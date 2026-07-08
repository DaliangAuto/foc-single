/**
 ******************************************************************************
 * @file    foc.h
 * @brief   [L1/core] FOC math: Clarke/Park, SVPWM, open-loop voltage,
 *          Id/Iq PI current loop. FOC_Update() runs in the 20 kHz ISR.
 *          Motor-agnostic: every motor-specific quantity (gains, R/L, hall
 *          map, offset) is learned by commissioning and persisted.
 ******************************************************************************
 */
#ifndef FOC_H
#define FOC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "app_config.h"

typedef enum
{
  FOC_MODE_IDLE = 0,   /* zero vector */
  FOC_MODE_VOLT_OL,    /* open-loop rotating voltage (diagnostics/calib) */
  FOC_MODE_CURR_FIX,   /* fixed angle, Id/Iq PI (PI tuning / align) */
  FOC_MODE_IF,         /* rotating angle, Id*=0 Iq* PI (current-mode spin) */
  FOC_MODE_ALIGN,      /* hold rotor at commanded angle with Id (calib) */
  FOC_MODE_CLOSED,     /* hall-angle closed-loop FOC (direct start)     */
  FOC_MODE_VOLT_FIX,   /* fixed-angle d-axis voltage (R/L commissioning) */
  FOC_MODE_BRAKE       /* dynamic brake: three-phase low-side short      */
} foc_mode_t;

extern volatile foc_mode_t g_foc_mode;
extern volatile float   g_theta;       /* electrical angle [rad] */
extern volatile float   g_id_meas, g_iq_meas;   /* measured [A] */
extern volatile float   g_id_ref,  g_iq_ref;    /* commanded [A] */
extern volatile float   g_vd, g_vq;             /* PI output (per-unit Vbus) */
extern volatile float   g_kp, g_ki;             /* current-loop gains */
extern volatile float   g_motor_r, g_motor_l;   /* measured phase R [ohm], L [H] */
extern volatile float   g_delay_comp;           /* angle-prediction PWM periods  */
extern volatile float   g_ibus_a;               /* bus-current estimate [A], LPF */
extern volatile float   g_ibus_limit_a;         /* soft foldback limit [A]       */
extern volatile float   g_flux_wb;              /* online flux estimate [Wb]     */
extern volatile float   g_dt_comp;              /* dead-time comp [duty frac]    */
extern volatile float   g_iq_slew;              /* Iq accel ramp [A per ISR]     */
extern volatile float   g_iq_slew_dn;           /* Iq release ramp [A per ISR]   */
extern volatile float   g_cl_offset_rad;        /* closed-loop hall-angle offset */

void FOC_SetGains(float kp, float ki);
void FOC_AutoTuneGains(float R, float L, float bw_hz, float vbus_v);
void FOC_SetOpenLoop(float freq_hz, float mag);     /* voltage open-loop */
void FOC_SetCurrentFixed(float id_a, float iq_a);   /* fixed-angle current */
void FOC_SetIf(float freq_hz, float iq_a);          /* rotating current-mode */
void FOC_SetAlign(float theta_rad, float id_a);     /* hold rotor at angle */
void FOC_SetVoltFixed(float theta_rad, float vd);   /* fixed-angle Vd (R/L)   */
void FOC_SetClosed(float iq_a);                     /* hall closed-loop torque
                                                       (direct from standstill) */
void FOC_SetBrake(void);                            /* dynamic brake: 3-phase
                                                       low-side short (dissipative,
                                                       no regen) */
void FOC_CatchSpin(void);                           /* flying start: BEMF preload */
void FOC_UpdateTorque(float iq_a);                  /* live Iq* (no mode reset) */
void FOC_Stop(void);
void FOC_Update(void);                              /* called from 20 kHz ISR */

#ifdef __cplusplus
}
#endif

#endif /* FOC_H */
