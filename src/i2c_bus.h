#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <Arduino.h>
#include <Wire.h>

// O barramento I2C (GPIO21/22) e dividido entre o RTC DS1307 e o amplificador TDF8530. Como o RTC
// e lido de mais de uma tarefa, toda transacao precisa ser feita com o mutex do barramento.
void i2cBusInit();                      // cria o mutex e inicia o Wire (pode ser chamada mais de uma vez)
bool i2cLock(uint32_t timeoutMs = 200); // true se conseguiu o barramento
void i2cUnlock();

#endif // I2C_BUS_H
