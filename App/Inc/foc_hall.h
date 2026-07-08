/**
 ******************************************************************************
 * @file    foc_hall.h
 * @brief   [L1/core] Hall sensors via TIM4 input capture (CH1/CH2/CH4 =
 *          PB6/PB7/PB9, both-edge): state, speed, and the extrapolated
 *          electrical-angle observer used for closed-loop commutation.
 *          Also hosts the hall<->angle map calibration (learn step).
 ******************************************************************************
 */
#ifndef FOC_HALL_H
#define FOC_HALL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define HALL_TICK_HZ   100000.0f     /* TIM4 = 100 kHz (10 us/tick) */

extern TIM_HandleTypeDef htim4;

extern volatile uint8_t  g_hall_state;     /* 1..6 valid, 0/7 fault       */
extern volatile uint16_t g_hall_delta;     /* ticks between last 2 edges  */
extern volatile uint32_t g_hall_edges;     /* total edge count            */
extern volatile int8_t   g_hall_dir;       /* +1 / -1 locked direction    */
extern volatile float    g_hall_speed_hz;  /* electrical Hz (signed)      */
extern volatile float    g_hall_omega;     /* electrical rad/s (signed, LPF) */
extern volatile float    g_hall_corr;      /* running-edge soft phase-pull gain 0..1 (CLI 'hcorr'); restart edge hard-latches */
extern volatile uint8_t  g_hall_navg;      /* omega moving-average depth 1..6 (CLI 'hnavg') */
extern volatile float    g_hall_accel;     /* electrical rad/s^2 (edge-to-edge) */
extern volatile float    g_hall_accel_ff;  /* accel feed-forward gain (CLI 'haff') */

extern volatile float g_hall_angle[8];     /* electrical angle (rad) per state */

void    Hall_Init(void);
void    Hall_Task(void);                   /* speed-staleness backstop (main loop) */
uint8_t Hall_ReadState(void);              /* read 3 pins -> 3-bit state   */
float   Hall_GetAngle(void);               /* sector-center angle (60 deg) */
float   Hall_GetAngleInterp(void);         /* extrapolated (call @20kHz)   */
float   Hall_SyncTheta(void);              /* hard re-sync from last edge  */
uint8_t Hall_IsCalibrated(void);
void    Hall_SetCalibrated(uint8_t v);

/* Calibration learns the hall-state -> electrical-angle map.
 *  - Align method: current-controlled forced-angle sweep; map is in the
 *    rotor (d-axis) frame, so the runtime offset g_cl_offset_rad becomes 0.
 *  - Open-loop method: bidirectional voltage spin (legacy fallback); the map
 *    leads the rotor by 90 deg, so g_cl_offset_rad is set to +pi/2.
 * Both return 1 on success and are safe to abort (no flash write on fail). */
uint8_t Hall_CalibrateAlign(float id_a);
uint8_t Hall_CalibrateOpenLoop(float mag);
/* Rebuild the forward-successor (direction) table from g_hall_angle so any
 * hall wiring order works. Called by calibration and persist-load. */
void    Hall_BuildDirTable(void);

#ifdef __cplusplus
}
#endif

#endif /* FOC_HALL_H */
