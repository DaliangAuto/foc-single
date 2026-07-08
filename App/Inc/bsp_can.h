/**
 ******************************************************************************
 * @file    bsp_can.h
 * @brief   [L0/BSP] FDCAN1 classic CAN @ 500 kbps: init, raw send/receive,
 *          internal-loopback self-test. No protocol - that is app_can (L2).
 ******************************************************************************
 */
#ifndef BSP_CAN_H
#define BSP_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern FDCAN_HandleTypeDef hfdcan1;

extern volatile uint32_t g_can_tx, g_can_rx, g_can_err;

/* Authoritative init (500 kbps classic CAN) + dual std-ID filter + start. */
void    BspCan_Init(uint32_t filter_id1, uint32_t filter_id2);
uint8_t BspCan_Send(uint32_t id, const uint8_t d[8]);       /* 1 on queued  */
uint8_t BspCan_Recv(uint32_t *id, uint8_t d[8]);            /* 1 if a frame */
uint8_t BspCan_SelfTest(uint32_t id);   /* internal loopback echo, 1 = PASS */

#ifdef __cplusplus
}
#endif

#endif /* BSP_CAN_H */
