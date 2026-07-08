/**
 ******************************************************************************
 * @file    app_can.h
 * @brief   [L2/app] CAN application protocol.
 *          TX 0x100 telemetry @ ~100ms; RX 0x101 commands:
 *            cmd1 drive on/off, cmd2 iqmax, cmd3 learn, cmd4 clear fault,
 *            cmd5 throttle 0..1000 (500ms timeout), cmd6 select op mode.
 ******************************************************************************
 */
#ifndef APP_CAN_H
#define APP_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern volatile float    g_can_throttle;    /* 0..1 command from CAN (cmd 5)  */
extern volatile uint32_t g_can_cmd_stamp;   /* HAL tick of last drive command */

/* Vehicle drive frame (0x210) fields, latched by the RX handler. */
extern volatile uint8_t  g_veh_gear;        /* 0=N 1=F 2=R                    */
extern volatile uint8_t  g_veh_allow;       /* allow_drive flag (bit0)        */
extern volatile uint8_t  g_veh_brake;       /* brake flag (bit1)              */

void    Can_Init(void);
void    Can_Task(void);            /* periodic telemetry + RX poll, from loop */
uint8_t Can_SelfTest(void);        /* internal-loopback self-test */
uint8_t Can_VehFresh(void);        /* 1 while a 0x210 frame is within timeout */

#ifdef __cplusplus
}
#endif

#endif /* APP_CAN_H */
