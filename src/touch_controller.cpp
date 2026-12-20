#include "touch_controller.h"
#include <Arduino.h>
#include "../config.h"
#include "../runtime_config.h"
#include "controller.h"

#ifndef CYD_TOUCH_X_MIN
#define CYD_TOUCH_X_MIN 250
#endif
#ifndef CYD_TOUCH_X_MAX
#define CYD_TOUCH_X_MAX 3850
#endif
#ifndef CYD_TOUCH_Y_MIN
#define CYD_TOUCH_Y_MIN 250
#endif
#ifndef CYD_TOUCH_Y_MAX
#define CYD_TOUCH_Y_MAX 3850
#endif

extern RuntimeConfig runtime_config;

#ifndef CYD_TOUCH_CS
#define CYD_TOUCH_CS 33
#define CYD_TOUCH_IRQ 36
#define CYD_TOUCH_SCK 25
#define CYD_TOUCH_MOSI 32
#define CYD_TOUCH_MISO 39
#endif

// XPT2046 command bytes.
static constexpr uint8_t CMD_X = 0xD0;
static constexpr uint8_t CMD_Y = 0x90;
static constexpr uint8_t CMD_Z1 = 0xB0;
static constexpr uint8_t CMD_Z2 = 0xC0;

static uint8_t transferByte(uint8_t value)
{
    uint8_t result = 0;
    for (int bit = 7; bit >= 0; --bit) {
        digitalWrite(CYD_TOUCH_SCK, LOW);
        digitalWrite(CYD_TOUCH_MOSI, (value >> bit) & 1);
        digitalWrite(CYD_TOUCH_SCK, HIGH);
        result = (uint8_t)((result << 1) | (digitalRead(CYD_TOUCH_MISO) ? 1 : 0));
    }
    digitalWrite(CYD_TOUCH_SCK, LOW);
    return result;
}

static uint16_t readAxis(uint8_t command)
{
    digitalWrite(CYD_TOUCH_CS, LOW);
    transferByte(command);
    uint16_t value = (uint16_t)transferByte(0) << 8;
    value |= transferByte(0);
    digitalWrite(CYD_TOUCH_CS, HIGH);
    return (value >> 3) & 0x0FFF;
}

static bool readRaw(uint16_t &x, uint16_t &y)
{
    if (digitalRead(CYD_TOUCH_IRQ) == HIGH) return false;
    uint32_t sx = 0, sy = 0;
    for (int i = 0; i < 3; ++i) {
        sx += readAxis(CMD_X);
        sy += readAxis(CMD_Y);
    }
    x = sx / 3;
    y = sy / 3;
    return true;
}

void touchControllerBegin()
{
    pinMode(CYD_TOUCH_CS, OUTPUT);
    digitalWrite(CYD_TOUCH_CS, HIGH);
    pinMode(CYD_TOUCH_SCK, OUTPUT);
    digitalWrite(CYD_TOUCH_SCK, LOW);
    pinMode(CYD_TOUCH_MOSI, OUTPUT);
    digitalWrite(CYD_TOUCH_MOSI, LOW);
    pinMode(CYD_TOUCH_MISO, INPUT);
    // GPIO36 is input-only and has no internal pull-up; the CYD touch module
    // supplies the IRQ idle level externally.
    pinMode(CYD_TOUCH_IRQ, INPUT);
}

uint8_t touchControllerRead()
{
    uint16_t rawX, rawY;
    if (!readRaw(rawX, rawY)) return 0;

    // Calibrated-range values are supplied by config_cyd.h.
    int x = map((long)rawY, CYD_TOUCH_Y_MIN, CYD_TOUCH_Y_MAX, 0, 319);
    int y = map((long)rawX, CYD_TOUCH_X_MIN, CYD_TOUCH_X_MAX, 0, 239);
    x = constrain(x, 0, 319);
    y = constrain(y, 0, 239);
    if (runtime_config.rotation == 3) {
        x = 319 - x;
        y = 239 - y;
    }

    // Landscape rotation 1. These zones are deliberately confined to the
    // display margins so the central NES picture remains unobstructed.
    uint8_t state = 0;
    if (x < 48) {
        if (y < 80) state |= (uint8_t)CONTROLLER::Up;
        else if (y > 160) state |= (uint8_t)CONTROLLER::Down;
        else if (y < 120) state |= (uint8_t)CONTROLLER::Left;
        else state |= (uint8_t)CONTROLLER::Right;
    } else if (x > 272) {
        if (y < 120) state |= (uint8_t)CONTROLLER::A;
        else state |= (uint8_t)CONTROLLER::B;
    } else if (y < 34) {
        if (x >= 140 && x <= 180) {
            // A single center-top tap is the touchscreen equivalent of
            // Start + Select and opens the pause menu while playing.
            state |= (uint8_t)CONTROLLER::Start | (uint8_t)CONTROLLER::Select;
        } else if (x < 160) state |= (uint8_t)CONTROLLER::Select;
        else state |= (uint8_t)CONTROLLER::Start;
    }
    return state;
}
