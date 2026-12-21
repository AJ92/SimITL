#pragma once

#include <stdint.h>

void dshotSimSetTelemetry(uint8_t index, float rpm, float tempDegC, float voltageV, float currentA);
int dshotSimGetMotorDirection(uint8_t index);
void dshotSimUpdate(void);
