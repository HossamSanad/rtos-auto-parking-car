// Host stand-in for FreeRTOS semphr.h. See sim.h.
// Only mutexes are modelled, with priority inheritance.
#ifndef SIM_SEMPHR_H
#define SIM_SEMPHR_H

#include "Arduino_FreeRTOS.h"

typedef struct SimMutex* SemaphoreHandle_t;

SemaphoreHandle_t xSemaphoreCreateMutex();
BaseType_t xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t wait);
BaseType_t xSemaphoreGive(SemaphoreHandle_t mutex);

#endif  // SIM_SEMPHR_H
