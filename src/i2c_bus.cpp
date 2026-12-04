#include "i2c_bus.h"

static SemaphoreHandle_t i2cMutex = nullptr;
static bool i2cStarted = false;

void i2cBusInit() {
    if (!i2cMutex) i2cMutex = xSemaphoreCreateMutex();
    if (!i2cStarted) {
        Wire.begin();
        i2cStarted = true;
    }
}

bool i2cLock(uint32_t timeoutMs) {
    if (!i2cMutex) return true; // init ainda nao foi chamado (somente uma tarefa rodando)
    return xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

void i2cUnlock() {
    if (i2cMutex) xSemaphoreGive(i2cMutex);
}
