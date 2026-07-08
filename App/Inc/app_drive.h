/**
 ******************************************************************************
 * @file    app_drive.h
 * @brief   [L2/app] Drive orchestration: operating-mode state machine +
 *          command-source selection + discrete inputs (DIR/MODE/BRAKE) +
 *          throttle->torque drive with zero-command arm gate.
 *
 *   Modes:
 *     IDLE       - safe, motor off (boot default)
 *     LEARN      - auto-commission the connected motor, save, back to IDLE
 *     RUN_PWM    - command from PWM throttle (TIM2_CH4/PA3)
 *     RUN_ANALOG - command from analog throttle (ADC2_IN3/PA6)
 *     RUN_POT    - command from on-board potentiometer (ADC5_IN1/PA8)
 *     RUN_CAN    - command from CAN: vehicle drive frame 0x210 (throttle +
 *                  gear + allow/brake, with timeout), or legacy 0x101 cmd5.
 *                  Auto-entered on the first fresh 0x210 (see app_can.c).
 *
 *   The physical function button is NOT wired to the MCU on this board rev;
 *   Mode_ButtonShort/Long are reserved hooks for the next revision.
 ******************************************************************************
 */
#ifndef APP_DRIVE_H
#define APP_DRIVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef enum
{
  MODE_IDLE = 0,
  MODE_LEARN,
  MODE_RUN_PWM,
  MODE_RUN_ANALOG,
  MODE_RUN_POT,
  MODE_RUN_CAN,
  MODE_COUNT
} op_mode_t;

extern volatile uint8_t g_op_mode;       /* current op_mode_t */
extern volatile uint8_t g_learn_state;   /* 0 idle, 1 learn in progress */
extern volatile uint8_t g_in_dir, g_in_mode, g_in_brake;  /* 1 = active */
extern volatile uint8_t g_drive_on;
extern volatile uint8_t g_srcmap_speed;  /* 0: cmd->torque, 1: cmd->speed */
extern volatile float   g_brake_max_ehz; /* dissipative-brake speed ceiling [eHz] */
extern volatile uint8_t g_board_side;    /* BOARD_SIDE_LEFT / _RIGHT (CLI 'side') */

int8_t Board_DirSign(void);              /* +1 left / -1 right (mirror mount) */

void        Mode_Init(void);
void        Mode_Task(void);             /* runs pending learn; from main loop */
uint8_t     Mode_Set(op_mode_t m);       /* 1 if accepted */
void        Mode_RequestLearn(void);
uint8_t     Mode_IsRunMode(void);
float       Mode_GetCommand(int8_t *dir);/* normalized 0..1 + direction */
const char *Mode_Name(op_mode_t m);

void App_InputsInit(void);               /* DIR/MODE/BRAKE discrete inputs */
void App_Task(void);                     /* drive path; from main loop */
void App_SetDrive(uint8_t on);
void App_CheckBootCalib(void);           /* hold MODE at boot -> learn */

/* Reserved for the next board revision (button not wired this rev). */
void Mode_ButtonShort(void);             /* cycle run modes */
void Mode_ButtonLong(void);              /* enter LEARN */

#ifdef __cplusplus
}
#endif

#endif /* APP_DRIVE_H */
