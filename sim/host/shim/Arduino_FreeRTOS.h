// Host stand-in for Arduino_FreeRTOS.h. See sim.h.
// Constants match the AVR build: 16 ms tick, 16-bit tick counter, four
// priority levels.
#ifndef SIM_ARDUINO_FREERTOS_H
#define SIM_ARDUINO_FREERTOS_H

#include "Arduino.h"

typedef uint16_t TickType_t;
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef void (*TaskFunction_t)(void*);
typedef struct SimTask* TaskHandle_t;

#define portTICK_PERIOD_MS 16
#define portMAX_DELAY ((TickType_t)0xFFFF)
#define configMAX_PRIORITIES 4
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define pdFAIL 0

BaseType_t xTaskCreate(TaskFunction_t fn, const char* name, uint16_t stack,
                       void* arg, UBaseType_t priority, TaskHandle_t* handle);
void vTaskDelay(TickType_t ticks);
void vTaskDelayUntil(TickType_t* previousWake, TickType_t increment);
TickType_t xTaskGetTickCount();
void vPortEnterCritical();
void vPortExitCritical();
#define taskENTER_CRITICAL() vPortEnterCritical()
#define taskEXIT_CRITICAL() vPortExitCritical()

#endif  // SIM_ARDUINO_FREERTOS_H
