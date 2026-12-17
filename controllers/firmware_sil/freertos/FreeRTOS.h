#pragma once
#include <cstdint>
using TickType_t=uint32_t;
using portMUX_TYPE=int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portMAX_DELAY 0xffffffffu
#define pdMS_TO_TICKS(ms) (ms)
#define portENTER_CRITICAL(p) ((void)0)
#define portEXIT_CRITICAL(p) ((void)0)
#define portENTER_CRITICAL_ISR(p) ((void)0)
#define portEXIT_CRITICAL_ISR(p) ((void)0)
