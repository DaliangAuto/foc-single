/**
 ******************************************************************************
 * @file    app_config.h
 * @brief   Single home for every tunable parameter and feature switch.
 *          Included by all layers (contains constants only - no code, no
 *          types - so the core layer may include it without breaking the
 *          "lower layers never depend on upper layers" rule).
 *
 *          Hardware-fixed scaling (shunt gain, VBUS divider, PWM ARR ...)
 *          lives with its driver in bsp_*.h; this file holds *policy*.
 ******************************************************************************
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ------------------------------------------------------------------ */
/* Feature switches                                                    */
/* ------------------------------------------------------------------ */
/* Build the USART1 CLI. Set to 0 for a production image: app_cli and all
 * printing compile out; control/protection behaviour is unchanged. */
#define APP_CLI_ENABLE        1

/* ------------------------------------------------------------------ */
/* Current loop / FOC core                                             */
/* ------------------------------------------------------------------ */
#define FOC_PWM_HZ            20000.0f
#define FOC_DT                (1.0f / FOC_PWM_HZ)   /* one PWM period        */
#define FOC_MAG_MAX           0.15f    /* open-loop voltage modulation cap   */
#define FOC_VOUT_MAX          0.577f   /* SVPWM linear ceiling 1/sqrt(3)     */
#define FOC_IREF_MAX          28.0f    /* current command hard clamp [A]: sized
                                        * above iqmax(25A) for the 400W motor;
                                        * OC(55A)/I2t(25A cont) still back it   */
#define FOC_IBW_HZ            1000.0f  /* current-loop bandwidth (autotune)  */
#define FOC_KP_DEFAULT        0.020f   /* pre-learn fallback gains           */
#define FOC_KI_DEFAULT        10.0f
/* Iq reference slew is ASYMMETRIC. Ramp UP (accel) at the baseline rate;
 * ramp DOWN (release/decel) fast so a throttle-off releases torque quickly.
 * (The old symmetric 30 A/s took 25A/30 ~= 0.83 s to release full torque.)
 * NOTE: the low-speed startup smoothness fix is being reworked - only the
 * release-slew change is kept here for now. */
#define FOC_IQ_SLEW_A_PER_S   30.0f    /* accel/launch ramp [A/s] (baseline) */
#define FOC_IQ_SLEW_DN_A_PER_S 400.0f  /* release/decel ramp [A/s] (faster)  */
#define FOC_DELAY_COMP_DEF    1.5f     /* sample->apply latency [PWM periods]*/

/* ------------------------------------------------------------------ */
/* Speed loop (outer PI around the current loop)                       */
/* ------------------------------------------------------------------ */
#define SPD_DECIM             20u      /* 20 kHz / 20 = 1 kHz               */
#define SPD_KP_DEF            0.02f    /* A per eHz of speed error          */
#define SPD_KI_DEF            0.1f     /* A per eHz*s                       */
#define SPD_FB_ALPHA          0.1f     /* feedback LPF per 1 kHz tick       */
#define SPD_REF_SLEW_HZ_S     80.0f    /* speed-reference ramp [eHz/s]: keeps
                                          the tracking error (and thus the
                                          launch current) small              */
/* Full-scale command -> this speed. Keep below the voltage-saturation onset
 * (~105 eHz no-load @ 32V): commanding speeds the bus cannot deliver leaves
 * the speed/current loops fighting the modulation ceiling across the top of
 * the knob travel - audible hum, poor regulation. */
#define DRIVE_SPD_MAX_EHZ     95.0f

/* ------------------------------------------------------------------ */
/* Hall observer                                                       */
/* ------------------------------------------------------------------ */
#define HALL_CORR_DEFAULT     0.25f    /* soft edge phase-correction gain    */

/* ------------------------------------------------------------------ */
/* Commissioning (learn)                                               */
/* ------------------------------------------------------------------ */
#define COMMISSION_ALIGN_A    2.0f     /* hall-map sweep current [A] (higher
                                          overcomes cogging -> steadier map)  */
#define COMMISSION_R_A        2.0f     /* R measurement align current [A]    */
#define COMMISSION_L_A        2.5f     /* L step target current [A]          */

/* ------------------------------------------------------------------ */
/* Protection                                                          */
/* ------------------------------------------------------------------ */
#define PROT_OC_TRIP_CNT_DEF  1365u    /* ~55 A in ADC counts                */
#define PROT_OC_BLANK_ISR     40u      /* OC blanking after enable (~2 ms)   */
#define PROT_OC_DEBOUNCE      4u       /* consecutive samples to trip        */
#define PROT_VBUS_DETECT_MIN_MV 9000u  /* below this the platform is unknown */
#define PROT_VBUS_PERIOD_MS   5u       /* bus-voltage sampling cadence       */
#define PROT_UVOV_DEBOUNCE    5u       /* consecutive samples to fault (25ms)*/
/* UV startup blanking: ignore under-voltage for this long after enable. The
 * inrush/breakaway current transient sags the on-board Vbus SENSE point (via
 * wiring/connector drop + bulk-cap discharge) even when the supply itself is
 * fine and never reports a fault - that false-tripped UV on startup. Real
 * supply collapse still faults once the window passes. */
#define START_UV_BLANK_MS     400u
/* Start gate: refuse to energize below the UV fault level (prevents dragging
 * a collapsing supply and the resulting cell-count misdetection). */
#define MOTOR_ZC_SAMPLES      64u      /* per-enable zero recal samples (~3ms)*/
#define MOTOR_ZC_MAX_DEV      300      /* max plausible zero deviation [cnt]  */
/* Bus-current soft foldback: squeeze |Iq| proportionally instead of tripping
 * when the estimated bus current exceeds the limit. Default sized for the
 * 3A-limited bench supply (x0.85 headroom); raise for a battery. */
#define PROT_IBUS_LIMIT_A_DEF 12.0f    /* 400W power gate: 400W/32V~=12.5A. Not
                                        * persisted, so this default IS the run
                                        * value each boot. Scales with Vbus
                                        * (~450W full / ~325W empty).           */
#define PROT_IBUS_LPF_ALPHA   0.01f    /* per-ISR LPF (tau ~5 ms @ 20 kHz)   */
/* Delay compensation only helps at speed; below this it just couples hall
 * omega noise into the angle. */
#define FOC_DCOMP_MIN_RADS    31.4f    /* |omega| gate ~5 eHz */
#define PROT_THERM_TAU_S      10.0f    /* I2t thermal time constant          */
#define PROT_IQ_CONT_A_DEF    25.0f    /* continuous |Iq| rating             */
#define PROT_HARD_UV_MV       18000u   /* absolute floor regardless of cells */
#define PROT_HARD_OV_MV       56000u   /* absolute cap                       */

/* ------------------------------------------------------------------ */
/* Drive / application                                                 */
/* ------------------------------------------------------------------ */
#define SPIN_WATCHDOG_MS      10000u   /* auto-stop if command not refreshed */
#define DRIVE_ARM_LEVEL       0.05f    /* throttle must drop below to arm    */
#define DRIVE_EPS_A           0.03f    /* command deadzone [A]               */
#define DRIVE_IQ_MAX_MA_DEF   25000u   /* 400W motor torque cap [mA] (peak
                                        * phase current). Persisted: a calibrated
                                        * board loads its saved value, so run
                                        * 'iqmax 25000; save' once after flashing */
/* Startup torque floor: near standstill with drive intent, guarantee this
 * minimum |Iq| in the commanded direction so any rotor rest position breaks
 * away. Hall gives only +-30 deg at standstill, so some rest positions make
 * too little torque -> stall ("hums but won't turn"). Released once turning
 * above START_OMEGA_RADS. Capped by the drive torque cap and thermal limit. */
#define START_IQ_FLOOR_A      2.8f     /* breakaway current floor [A]        */
#define START_OMEGA_RADS      50.0f    /* ~8 eHz: below this, apply the floor */

/* Dynamic (dissipative) brake: the BRAKE input shorts the three phases low-side
 * so the rotor's kinetic energy dissipates as heat in the windings (no regen /
 * no bus pumping). Braking current rises with speed and saturates near psi/L;
 * above BRAKE_MAX_EHZ that can exceed the OC / DRV VDS-OCP limits, so the drive
 * layer holds off the short (coasts) until the rotor slows into the band. Below
 * BRAKE_RELEASE_EHZ the rotor is effectively stopped -> release + idle (a short
 * makes zero torque at zero speed, so it never holds on a hill; it is a brake,
 * not a park lock). BRAKE_MAX_EHZ is live-tunable via the CLI 'brake' command;
 * default = full drive range (raise/lower per bench OC data). */
#define BRAKE_MAX_EHZ_DEF     95.0f    /* highest speed to engage the short   */
#define BRAKE_RELEASE_EHZ     0.5f     /* below this: stopped, drop the short */

/* Fault/shutdown SAFE STATE (EV-standard ASC-high / freewheel-low, per
 * ISO 26262 traction-inverter practice): when the bridge would otherwise go
 * open (fault teardown or drive-off) while the rotor spins fast enough that
 * the back-EMF would forward-bias the FET body diodes and pump the DC bus /
 * back-charge the battery, hold an Active Short Circuit (3-phase low-side
 * short) instead of freewheeling. Below the threshold, freewheeling is used
 * (ASC there makes a large brake torque that could lock the wheel). The
 * trigger is bus-relative (peak phase BEMF per-unit of Vbus) so it auto-scales
 * with pack voltage; line-line BEMF reaches the bus at ~0.577 pu (diode
 * rectification onset). Hard-cut faults (software OC / DRV nFAULT) always
 * freewheel - never re-short into an overcurrent / a latched gate driver. */
#define BRAKE_ASC_ENGAGE_PU   0.50f    /* bemf_pu >= this -> ASC on shutdown  */
#define BRAKE_ASC_RELEASE_PU  0.40f    /* bemf_pu <  this -> drop ASC to float*/

#define THR_DEADBAND_LO       0.05f
#define THR_DEADBAND_HI       0.95f
#define THR_SLEW_PER_S        3.0f
#define THR_AMIN_DEF          1240u    /* analog throttle raw at 0%          */
#define THR_AMAX_DEF          4000u    /* analog throttle raw at 100%        */
/* PWM throttle: an RC receiver sends a 1-2 ms servo pulse at ~50 Hz, whose
 * frame period is far longer than a duty-cycle PWM throttle's. A long period
 * therefore auto-selects pulse-WIDTH decoding (pulse us -> 0..100%) instead of
 * duty-cycle - decoding a 1-2 ms pulse as duty gives only 5-10% (all inside the
 * deadband, so full stick barely moves / neutral creeps). Endpoints default to
 * the RC standard and are recaptured by thrmin/thrmax while in PWM mode. */
#define PWM_RC_PERIOD_US      2500u    /* frame period above this -> pulse-width */
#define PWM_PW_MIN_US         1000u    /* pulse width mapped to 0%              */
#define PWM_PW_MAX_US         2000u    /* pulse width mapped to 100%            */

#define POT_DEADBAND_LO       0.04f
#define POT_DEADBAND_HI       0.97f
#define POT_SLEW_PER_S        3.0f
#define POT_MIN_DEF           60u
#define POT_MAX_DEF           4030u

/* ------------------------------------------------------------------ */
/* CAN application protocol                                            */
/* ------------------------------------------------------------------ */
#define CAN_ID_TELEM          0x100u
#define CAN_ID_CMD            0x101u
#define CAN_CMD_TIMEOUT_MS    500u
#define CAN_TELEM_PERIOD_MS   100u

/* ------------------------------------------------------------------ */
/* Vehicle integration: DlaBoard control board <-> two single boards   */
/* ------------------------------------------------------------------ */
/* One DlaBoard control board drives two of these single boards (one per
 * rear hub motor) over a shared 1 Mbit/s CAN bus. The control board sends
 * ONE broadcast drive request (0x210, vehicle-semantic: throttle + gear +
 * allow/brake flags; steer is handled by the front servo and ignored here),
 * so both boards receive the same command and apply equal torque. This
 * mirrors the FOC_double functional layer, split across two boards.
 *
 * BOARD_SIDE is a RUNTIME identity (g_board_side), set once per board with
 * the CLI 'side left|right' command and persisted to flash ('save'). One
 * firmware image serves both boards. The side selects (a) the drive direction
 * sign - the two hub motors are mirror-mounted, so +Iq spins them in opposite
 * vehicle directions and one side must be inverted - and (b) the status/
 * telemetry CAN IDs, so the two boards never collide on the bus. If a wheel
 * spins the wrong way / the car reverses, flip that board's 'side'. */
#define BOARD_SIDE_LEFT       0
#define BOARD_SIDE_RIGHT      1
#define BOARD_SIDE_DEFAULT    BOARD_SIDE_LEFT   /* until 'side'/flash sets it  */

#define CAN_ID_VEH_DRIVE      0x210u   /* control board -> both boards (RX)   */
#define CAN_ID_VEH_STATUS_L   0x211u   /* left  board -> control board (TX)   */
#define CAN_ID_VEH_TELEM_L    0x212u
#define CAN_ID_VEH_STATUS_R   0x213u   /* right board -> control board (TX)   */
#define CAN_ID_VEH_TELEM_R    0x214u
#define VEH_CAN_TIMEOUT_MS    300u     /* fallback if drive frame byte7 == 0  */
/* Auto-enter MODE_RUN_CAN on the first fresh drive frame (CAN presence takes
 * control, like the FOC_double arbitration). Set 0 for a bench image that
 * should stay in whatever mode the CLI selected. */
#define CAN_VEH_AUTOMODE      1
#define VEH_STATUS_PERIOD_MS  20u      /* status uplink cadence [ms]          */
#define MOTOR_POLE_PAIRS      15u      /* hub motor Pn=15 (matches FOC_double);
                                        * only used to report wheel rpm, never
                                        * by the current loop                 */

#endif /* APP_CONFIG_H */
