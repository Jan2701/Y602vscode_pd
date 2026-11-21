#ifndef __CAN_H
#define __CAN_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint32_t id;
  uint32_t id_type;
  uint32_t data_length;
  uint8_t data[8];
} CANFrame;

#ifdef __cplusplus
extern "C" {
#endif

bool CAN_ReceiveFrame(CANFrame *frame);
void CAN_FlushReceiveQueue(void);
void CAN_GetReceiveQueueStatus(uint32_t *head, uint32_t *tail);
void CAN_GetReceiveQueue(void);
bool CAN_SendFrame(const CANFrame *frame);
bool CAN_SendFrameWait(const CANFrame *frame, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H */