#pragma once
#include <stdint.h>
class TFT_eSPI;
void touchControllerBegin();
void touchControllerCalibrate(TFT_eSPI *screen);
uint8_t touchControllerRead();
