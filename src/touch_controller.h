#pragma once
#include <stdint.h>

// CYD 2.4-inch 2432S024R XPT2046 resistive touch controller.
// The touch controller uses its own SPI pins on this board.
void touchControllerBegin();
uint8_t touchControllerRead();
