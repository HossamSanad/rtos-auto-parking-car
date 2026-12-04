// Host stand-in for FreeRTOS queue.h. See sim.h.
#ifndef SIM_QUEUE_H
#define SIM_QUEUE_H

#include "Arduino_FreeRTOS.h"

typedef struct SimQueue* QueueHandle_t;

QueueHandle_t xQueueCreate(UBaseType_t length, UBaseType_t itemSize);
BaseType_t xQueueSend(QueueHandle_t queue, const void* item, TickType_t wait);
BaseType_t xQueueOverwrite(QueueHandle_t queue, const void* item);
BaseType_t xQueueReceive(QueueHandle_t queue, void* item, TickType_t wait);

#endif  // SIM_QUEUE_H
