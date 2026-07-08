/**
 ******************************************************************************
 * @file    bsp_can.c
 * @brief   [L0/BSP] FDCAN1 classic CAN raw driver.
 ******************************************************************************
 */
#include "bsp_can.h"

/* hfdcan1 defined in main.c. App-authoritative re-init: a CubeMX regen can
 * revert bit timing / filter count in MX_FDCAN1_Init, this restores them. */

volatile uint32_t g_can_tx = 0, g_can_rx = 0, g_can_err = 0;

static uint32_t s_fid1, s_fid2;

static void fdcan_reinit(void)
{
  hfdcan1.Instance                = FDCAN1;
  hfdcan1.Init.ClockDivider       = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat        = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode               = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause      = DISABLE;
  hfdcan1.Init.ProtocolException  = DISABLE;
  /* 170MHz/10 = 17MHz tq; (1+13+3)=17 tq/bit -> 1 Mbps, sample point 82%.
   * Must match the DlaBoard control board + FOC_double bus (all 1 Mbit/s). */
  hfdcan1.Init.NominalPrescaler     = 10;
  hfdcan1.Init.NominalSyncJumpWidth = 3;
  hfdcan1.Init.NominalTimeSeg1      = 13;
  hfdcan1.Init.NominalTimeSeg2      = 3;
  hfdcan1.Init.DataPrescaler        = 10;
  hfdcan1.Init.DataSyncJumpWidth    = 3;
  hfdcan1.Init.DataTimeSeg1         = 13;
  hfdcan1.Init.DataTimeSeg2         = 3;
  hfdcan1.Init.StdFiltersNbr        = 1;
  hfdcan1.Init.ExtFiltersNbr        = 0;
  hfdcan1.Init.TxFifoQueueMode      = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) Error_Handler();
}

static void can_config_filter_and_start(void)
{
  FDCAN_FilterTypeDef f = {0};
  f.IdType       = FDCAN_STANDARD_ID;
  f.FilterIndex  = 0;
  f.FilterType   = FDCAN_FILTER_DUAL;
  f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  f.FilterID1    = s_fid1;
  f.FilterID2    = s_fid2;
  HAL_FDCAN_ConfigFilter(&hfdcan1, &f);
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                               FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  HAL_FDCAN_Start(&hfdcan1);
}

void BspCan_Init(uint32_t filter_id1, uint32_t filter_id2)
{
  s_fid1 = filter_id1;
  s_fid2 = filter_id2;
  fdcan_reinit();
  can_config_filter_and_start();
}

uint8_t BspCan_Send(uint32_t id, const uint8_t d[8])
{
  FDCAN_TxHeaderTypeDef tx = {0};
  tx.Identifier          = id;
  tx.IdType              = FDCAN_STANDARD_ID;
  tx.TxFrameType         = FDCAN_DATA_FRAME;
  tx.DataLength          = FDCAN_DLC_BYTES_8;
  tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx.BitRateSwitch       = FDCAN_BRS_OFF;
  tx.FDFormat            = FDCAN_CLASSIC_CAN;
  tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  tx.MessageMarker       = 0;
  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, (uint8_t *)d) != HAL_OK)
  {
    g_can_err++;
    return 0;
  }
  g_can_tx++;
  return 1;
}

uint8_t BspCan_Recv(uint32_t *id, uint8_t d[8])
{
  if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) == 0) return 0;
  FDCAN_RxHeaderTypeDef rh;
  if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rh, d) != HAL_OK) return 0;
  g_can_rx++;
  if (id) *id = rh.Identifier;
  return 1;
}

uint8_t BspCan_SelfTest(uint32_t id)
{
  uint8_t ok = 0;
  HAL_FDCAN_Stop(&hfdcan1);
  hfdcan1.Init.Mode = FDCAN_MODE_INTERNAL_LOOPBACK;
  if (HAL_FDCAN_Init(&hfdcan1) == HAL_OK)
  {
    can_config_filter_and_start();
    uint8_t tx[8] = {0xA5, 0x5A, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    BspCan_Send(id, tx);
    uint32_t t0 = HAL_GetTick();
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) == 0 &&
           HAL_GetTick() - t0 < 20u) { }
    FDCAN_RxHeaderTypeDef rh; uint8_t rx[8] = {0};
    if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0 &&
        HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rh, rx) == HAL_OK)
    {
      ok = (rh.Identifier == id && rx[0] == 0xA5 && rx[7] == 0x66);
    }
  }
  /* restore NORMAL mode */
  HAL_FDCAN_Stop(&hfdcan1);
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  HAL_FDCAN_Init(&hfdcan1);
  can_config_filter_and_start();
  return ok;
}
