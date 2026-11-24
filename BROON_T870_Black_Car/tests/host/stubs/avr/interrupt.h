#pragma once
#include <stdint.h>
extern uint8_t PINC, PCMSK1, PCIFR, PCICR;
#define ISR(v) void v()
