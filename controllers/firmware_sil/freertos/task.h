#pragma once
#include "FreeRTOS.h"
int xTaskCreatePinnedToCore(void(*fn)(void*),const char*,uint32_t,void*,uint32_t,void*,int);
TickType_t xTaskGetTickCount();
void vTaskDelay(TickType_t);
void vTaskDelayUntil(TickType_t*,TickType_t);
