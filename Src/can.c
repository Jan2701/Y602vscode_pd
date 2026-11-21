#include <stdbool.h>
#include "can.h"
#include "stm32g4xx_hal.h"

#define CAN_RX_QUEUE_SIZE 16U

extern FDCAN_HandleTypeDef hfdcan1;

static CANFrame can_rx_queue[CAN_RX_QUEUE_SIZE];
static volatile uint32_t can_rx_head = 0U;
static volatile uint32_t can_rx_tail = 0U;

static uint32_t CAN_GetDataLength(uint32_t dlc)
{
  switch (dlc)
  {
    case FDCAN_DLC_BYTES_0: return 0U;
    case FDCAN_DLC_BYTES_1: return 1U;
    case FDCAN_DLC_BYTES_2: return 2U;
    case FDCAN_DLC_BYTES_3: return 3U;
    case FDCAN_DLC_BYTES_4: return 4U;
    case FDCAN_DLC_BYTES_5: return 5U;
    case FDCAN_DLC_BYTES_6: return 6U;
    case FDCAN_DLC_BYTES_7: return 7U;
    case FDCAN_DLC_BYTES_8: return 8U;
    default: return 0U;
  }
}

static uint32_t CAN_GetDataLengthCode(uint32_t data_length)
{
  switch (data_length)
  {
    case 0U: return FDCAN_DLC_BYTES_0;
    case 1U: return FDCAN_DLC_BYTES_1;
    case 2U: return FDCAN_DLC_BYTES_2;
    case 3U: return FDCAN_DLC_BYTES_3;
    case 4U: return FDCAN_DLC_BYTES_4;
    case 5U: return FDCAN_DLC_BYTES_5;
    case 6U: return FDCAN_DLC_BYTES_6;
    case 7U: return FDCAN_DLC_BYTES_7;
    case 8U: return FDCAN_DLC_BYTES_8;
    default: return FDCAN_DLC_BYTES_0;
  }
}

bool CAN_SendFrame(const CANFrame *frame)
{
  if (frame == NULL || frame->data_length > 8U)
  {
    return false;
  }

  if (frame->id_type == FDCAN_STANDARD_ID)
  {
    if (frame->id > 0x7FFU)
    {
      return false;
    }
  }
  else if (frame->id_type == FDCAN_EXTENDED_ID)
  {
    if (frame->id > 0x1FFFFFFFU)
    {
      return false;
    }
  }
  else
  {
    return false;
  }

  FDCAN_TxHeaderTypeDef tx_header =
  {
    .Identifier = frame->id,
    .IdType = frame->id_type,
    .TxFrameType = FDCAN_DATA_FRAME,
    .DataLength = CAN_GetDataLengthCode(frame->data_length),
    .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
    .BitRateSwitch = FDCAN_BRS_OFF,
    .FDFormat = FDCAN_CLASSIC_CAN,
    .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    .MessageMarker = 0U
  };

  return HAL_FDCAN_AddMessageToTxFifoQ(
             &hfdcan1,
             &tx_header,
             (uint8_t *)frame->data) == HAL_OK;
}

bool CAN_ReceiveFrame(CANFrame *frame)
{
  if (frame == NULL)
  {
    return false;
  }

  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  if (can_rx_head == can_rx_tail)
  {
    __set_PRIMASK(primask);
    return false;
  }

  *frame = can_rx_queue[can_rx_tail];
  can_rx_tail = (can_rx_tail + 1U) % CAN_RX_QUEUE_SIZE;

  __set_PRIMASK(primask);
  return true;
}

void CAN_FlushReceiveQueue(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  can_rx_head = 0U;
  can_rx_tail = 0U;
  __set_PRIMASK(primask);
}

void CAN_GetReceiveQueueStatus(uint32_t *head, uint32_t *tail)
{
  if (head != NULL)
  {
    *head = can_rx_head;
  }
  if (tail != NULL)
  {
    *tail = can_rx_tail;
  }
}

bool CAN_SendFrameWait(const CANFrame *frame, uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();

  do
  {
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U)
    {
      return CAN_SendFrame(frame);
    }
  }
  while ((HAL_GetTick() - start) < timeout_ms);

  return false;
}

void CAN_GetReceiveQueue(void)
{
  CANFrame frame;
  while (CAN_ReceiveFrame(&frame))
  {
      uint32_t id = frame.id;
      uint32_t length = frame.data_length;

      for (uint32_t i = 0U; i < length; i++)
      {
        uint8_t value = frame.data[i];
        // przetwarzanie bajtu
      }
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if ((hfdcan != &hfdcan1) ||
      ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U))
  {
    return;
  }

  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
  {
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8] = {0U};

    if (HAL_FDCAN_GetRxMessage(
            hfdcan,
            FDCAN_RX_FIFO0,
            &rx_header,
            rx_data) != HAL_OK)
    {
      break;
    }

    uint32_t next_head = (can_rx_head + 1U) % CAN_RX_QUEUE_SIZE;
    if (next_head == can_rx_tail)
    {
      can_rx_tail = (can_rx_tail + 1U) % CAN_RX_QUEUE_SIZE;
    }

    CANFrame *frame = &can_rx_queue[can_rx_head];
    frame->id = rx_header.Identifier;
    frame->id_type = rx_header.IdType;
    frame->data_length = CAN_GetDataLength(rx_header.DataLength);

    for (uint32_t i = 0U; i < frame->data_length; i++)
    {
      frame->data[i] = rx_data[i];
    }

    can_rx_head = next_head;
  }
}