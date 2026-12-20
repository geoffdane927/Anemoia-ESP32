#include "touch_controller.h"
#include <Arduino.h>
#include <SD.h>
#include <TFT_eSPI.h>
#include "../config.h"
#include "../runtime_config.h"
#include "controller.h"

#ifndef CYD_TOUCH_X_MIN
#define CYD_TOUCH_X_MIN 250
#define CYD_TOUCH_X_MAX 3850
#define CYD_TOUCH_Y_MIN 250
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

// Calibration is intentionally volatile: the user is prompted on every boot.
struct Calibration
{
    uint16_t rawXTop, rawXBottom, rawYLeft, rawYRight;
};

static Calibration cal = {
    CYD_TOUCH_X_MIN, CYD_TOUCH_X_MAX, CYD_TOUCH_Y_MIN, CYD_TOUCH_Y_MAX
};

static uint8_t transferByte(uint8_t value)
{
    uint8_t result = 0;
    for (int bit = 7; bit >= 0; --bit)
    {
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

static bool readRaw(uint16_t& x, uint16_t& y)
{
    if (digitalRead(CYD_TOUCH_IRQ) == HIGH) return false;

    uint32_t sumX = 0;
    uint32_t sumY = 0;
    for (int i = 0; i < 5; i++)
    {
        sumX += readAxis(0xD0);
        sumY += readAxis(0x90);
    }
    x = sumX / 5;
    y = sumY / 5;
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
    pinMode(CYD_TOUCH_IRQ, INPUT);
}

void touchControllerCalibrate(TFT_eSPI* tft)
{
    // Always establish the display geometry before drawing calibration
    // targets. This board's panel is physically 240x320; rotation 1 exposes
    // the complete 320x240 landscape framebuffer.
    tft->setRotation(1);
    delay(50);
    const int screenW = tft->width();
    const int screenH = tft->height();
    tft->fillScreen(TFT_BLACK);
    tft->setTextDatum(MC_DATUM);
    tft->setTextColor(TFT_WHITE, TFT_BLACK);

    if (screenW != 320 || screenH != 240)
    {
        tft->drawCentreString("LCD orientation error", screenW / 2, screenH / 2 - 12, 2);
        tft->drawCentreString("Expected 320 x 240", screenW / 2, screenH / 2 + 12, 1);
        // Do not continue into a clipped calibration or game screen.
        while (true) delay(1000);
    }

    const int pointX[4] = { 22, screenW - 23, screenW - 23, 22 };
    const int pointY[4] = { 22, 22, screenH - 23, screenH - 23 };
    uint16_t rawX[4] = {};
    uint16_t rawY[4] = {};

    tft->drawCentreString("Touch calibration", screenW / 2, 7, 2);
    tft->drawCentreString("Tap each cross as it appears", screenW / 2, 30, 1);
    tft->drawCentreString("Calibration runs every boot", screenW / 2, 45, 1);

    uint16_t x = 0;
    uint16_t y = 0;
    // Wait for any contact from startup to be released.
    while (readRaw(x, y)) delay(5);

    for (uint8_t point = 0; point < 4; point++)
    {
        tft->fillRect(0, 60, screenW, screenH - 60, TFT_BLACK);
        tft->drawCentreString("Tap the cross", screenW / 2, 42, 1);
        tft->drawFastHLine(pointX[point] - 12, pointY[point], 25, TFT_YELLOW);
        tft->drawFastVLine(pointX[point], pointY[point] - 12, 25, TFT_YELLOW);
        tft->drawCircle(pointX[point], pointY[point], 6, TFT_WHITE);

        while (!readRaw(x, y)) delay(5);
        uint32_t sumX = 0;
        uint32_t sumY = 0;
        uint8_t samples = 0;
        while (samples < 16)
        {
            if (readRaw(x, y))
            {
                sumX += x;
                sumY += y;
                samples++;
            }
            delay(4);
        }

        rawX[point] = sumX / samples;
        rawY[point] = sumY / samples;
        tft->fillCircle(pointX[point], pointY[point], 4, TFT_GREEN);
        while (readRaw(x, y)) delay(5);
        delay(200);
    }

    Calibration candidate = {
        (uint16_t)(((uint32_t)rawX[0] + rawX[1]) / 2),
        (uint16_t)(((uint32_t)rawX[2] + rawX[3]) / 2),
        (uint16_t)(((uint32_t)rawY[0] + rawY[3]) / 2),
        (uint16_t)(((uint32_t)rawY[1] + rawY[2]) / 2)
    };

    if (abs((int)candidate.rawXBottom - (int)candidate.rawXTop) < 500 ||
        abs((int)candidate.rawYRight - (int)candidate.rawYLeft) < 500)
    {
        tft->fillScreen(TFT_BLACK);
        tft->setTextColor(TFT_RED, TFT_BLACK);
        tft->drawCentreString("Calibration failed", screenW / 2, screenH / 2 - 10, 2);
        tft->setTextColor(TFT_WHITE, TFT_BLACK);
        tft->drawCentreString("Restart and try again", screenW / 2, screenH / 2 + 15, 1);
        while (true) delay(1000);
    }

    // No calibration file is read or written. The four fresh measurements
    // are used for this boot only, guaranteeing the prompt on the next boot.
    cal = candidate;
    tft->fillScreen(TFT_BLACK);
    tft->setTextColor(TFT_GREEN, TFT_BLACK);
    tft->drawCentreString("Calibration complete", screenW / 2, screenH / 2, 2);
    delay(700);
    tft->setTextDatum(TL_DATUM); // Restore the UI's normal top-left text origin.
}

uint8_t touchControllerRead()
{
    uint16_t rawX = 0;
    uint16_t rawY = 0;
    if (!readRaw(rawX, rawY)) return 0;

    int x = constrain(map((long)rawY, cal.rawYLeft, cal.rawYRight, 0, 319), 0, 319);
    int y = constrain(map((long)rawX, cal.rawXTop, cal.rawXBottom, 0, 239), 0, 239);

    uint8_t state = 0;
    if (x < 48)
    {
        if (y < 80) state |= (uint8_t)CONTROLLER::Up;
        else if (y > 160) state |= (uint8_t)CONTROLLER::Down;
        else if (y < 120) state |= (uint8_t)CONTROLLER::Left;
        else state |= (uint8_t)CONTROLLER::Right;
    }
    else if (x > 272)
    {
        if (y < 120) state |= (uint8_t)CONTROLLER::A;
        else state |= (uint8_t)CONTROLLER::B;
    }
    else if (y < 34)
    {
        if (x >= 140 && x <= 180)
            state |= (uint8_t)CONTROLLER::Start | (uint8_t)CONTROLLER::Select;
        else if (x < 160)
            state |= (uint8_t)CONTROLLER::Select;
        else
            state |= (uint8_t)CONTROLLER::Start;
    }
    return state;
}
