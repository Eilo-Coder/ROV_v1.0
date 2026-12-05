/**
  * @file    bsp_can.c
  * @brief   CAN1 收发实现
  */
#include "bsp_can.h"
#include "can.h"

void BSP_CAN_Init(void)
{
    CAN_FilterTypeDef filter = {0};

    filter.FilterBank = 0U;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0x0000U;
    filter.FilterIdLow = 0x0000U;
    filter.FilterMaskIdHigh = 0x0000U;
    filter.FilterMaskIdLow = 0x0000U;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14U;

    (void)HAL_CAN_ConfigFilter(&hcan1, &filter);
    (void)HAL_CAN_Start(&hcan1);
    (void)HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}

int8_t BSP_CAN_Send(uint32_t id, const uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef hdr = {0};
    uint32_t mailbox = 0U;

    if ((data == NULL) || (len > BSP_CAN_MAX_DLC)) { return -1; }

    hdr.StdId = id;
    hdr.IDE = CAN_ID_STD;
    hdr.RTR = CAN_RTR_DATA;
    hdr.DLC = len;

    if (HAL_CAN_AddTxMessage(&hcan1, &hdr, (uint8_t *)data, &mailbox) != HAL_OK)
    {
        return -1;
    }
    return 0;
}

uint8_t BSP_CAN_Receive(uint32_t *id, uint8_t *data, uint8_t *len)
{
    CAN_RxHeaderTypeDef hdr;

    if ((id == NULL) || (data == NULL) || (len == NULL)) { return 0U; }
    if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) == 0U) { return 0U; }
    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &hdr, data) != HAL_OK) { return 0U; }

    *id = hdr.StdId;
    *len = (uint8_t)hdr.DLC;
    return 1U;
}
