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

// Version 4 deliberately uses a new filename and magic value. This forces a
// fresh calibration with geometry-aware target placement after this update,
// instead of silently reusing a calibration made in portrait orientation.
static constexpr uint32_t CAL_MAGIC = 0x43414C34;
static constexpr char CAL_FILE[] = "/anemoia.touch.v4";
static constexpr char CAL_TEMP_FILE[] = "/anemoia.touch.v4.tmp";

struct __attribute__((packed)) Calibration
{
    uint32_t magic;
    uint8_t rotation;
    // Raw touchscreen values measured at the four screen edges. Keeping
    // endpoint direction (rather than only min/max) handles mirrored panels.
    uint16_t rawXTop, rawXBottom, rawYLeft, rawYRight;
};

static Calibration cal = {
    CAL_MAGIC, SCREEN_ROTATION, CYD_TOUCH_X_MIN, CYD_TOUCH_X_MAX, CYD_TOUCH_Y_MIN, CYD_TOUCH_Y_MAX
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

static bool loadCal()
{
    File file = SD.open(CAL_FILE, FILE_READ);
    if (!file) return false;

    Calibration loaded{};
    bool valid = file.size() == sizeof(loaded) &&
                 file.read((uint8_t*)&loaded, sizeof(loaded)) == sizeof(loaded);
    file.close();

    if (!valid || loaded.magic != CAL_MAGIC || loaded.rotation != runtime_config.rotation ||
        abs((int)loaded.rawXBottom - (int)loaded.rawXTop) < 500 ||
        abs((int)loaded.rawYRight - (int)loaded.rawYLeft) < 500)
    {
        return false;
    }

    cal = loaded;
    return true;
}

void touchControllerCalibrate(TFT_eSPI* tft)
{
    // A valid calibration for this firmware/orientation means this is not the
    // first boot. This firmware version uses its own file and therefore calibrates once.
    if (loadCal()) return;

    // Derive all drawing coordinates from the active TFT rotation. This
    // keeps the calibration targets on-screen even if the panel geometry
    // differs from the expected 320x240 landscape dimensions.
    const int screenW = tft->width();
    const int screenH = tft->height();
    if (screenW < 100 || screenH < 100)
    {
        tft->fillScreen(TFT_BLACK);
        tft->setTextColor(TFT_RED, TFT_BLACK);
        tft->drawCentreString("Display geometry error", screenW / 2, screenH / 2, 2);
        return;
    }
    const int pointX[4] = { 22, screenW - 23, screenW - 23, 22 };
    const int pointY[4] = { 22, 22, screenH - 23, screenH - 23 };
    uint16_t rawX[4] = {};
    uint16_t rawY[4] = {};

    tft->fillScreen(TFT_BLACK);
    tft->setTextColor(TFT_WHITE, TFT_BLACK);
    tft->drawCentreString("Touch calibration", screenW / 2, 4, 2);
    tft->drawCentreString("Tap each cross as it appears", screenW / 2, 30, 1);

    // Ignore a finger that was already touching the panel when calibration
    // started; each target must receive a fresh press.
    uint16_t x = 0;
    uint16_t y = 0;
    while (readRaw(x, y)) delay(5);

    for (uint8_t point = 0; point < 4; point++)
    {
        tft->fillRect(0, 55, screenW, screenH - 55, TFT_BLACK);
        tft->drawFastHLine(pointX[point] - 10, pointY[point], 21, TFT_YELLOW);
        tft->drawFastVLine(pointX[point], pointY[point] - 10, 21, TFT_YELLOW);
        tft->drawCircle(pointX[point], pointY[point], 5, TFT_WHITE);

        while (!readRaw(x, y)) delay(5);

        uint32_t sumX = 0;
        uint32_t sumY = 0;
        uint8_t samples = 0;
        while (samples < 12)
        {
            if (readRaw(x, y))
            {
                sumX += x;
                sumY += y;
                samples++;
            }
            delay(3);
        }

        rawX[point] = sumX / samples;
        rawY[point] = sumY / samples;
        tft->fillCircle(pointX[point], pointY[point], 4, TFT_GREEN);

        while (readRaw(x, y)) delay(5);
        delay(150);
    }

    // Average opposing corner samples to get raw values at each screen edge.
    // This preserves axis direction, so rotation 3 and mirrored touch panels
    // are handled by calibration itself rather than a hard-coded coordinate flip.
    Calibration candidate = {
        CAL_MAGIC,
        runtime_config.rotation,
        (uint16_t)(((uint32_t)rawX[0] + rawX[1]) / 2), // top
        (uint16_t)(((uint32_t)rawX[2] + rawX[3]) / 2), // bottom
        (uint16_t)(((uint32_t)rawY[0] + rawY[3]) / 2), // left
        (uint16_t)(((uint32_t)rawY[1] + rawY[2]) / 2)  // right
    };

    if (abs((int)candidate.rawXBottom - (int)candidate.rawXTop) > 500 &&
        abs((int)candidate.rawYRight - (int)candidate.rawYLeft) > 500)
    {
        // Write to a temporary file first so an interrupted write cannot leave
        // a partially valid calibration that prevents calibration next boot.
        SD.remove(CAL_TEMP_FILE);
        File file = SD.open(CAL_TEMP_FILE, FILE_WRITE);
        bool saved = false;
        if (file)
        {
            saved = file.write((const uint8_t*)&candidate, sizeof(candidate)) == sizeof(candidate);
            file.flush();
            file.close();
        }

        if (saved)
        {
            SD.remove(CAL_FILE);
            saved = SD.rename(CAL_TEMP_FILE, CAL_FILE);
        }
        else
        {
            SD.remove(CAL_TEMP_FILE);
        }

        if (saved) cal = candidate;

        tft->fillScreen(TFT_BLACK);
        tft->setTextColor(saved ? TFT_GREEN : TFT_RED, TFT_BLACK);
        tft->drawCentreString(saved ? "Calibration saved to SD" : "SD save failed - retry next boot",
                              screenW / 2, screenH / 2 - 10, 2);
        delay(1200);
    }
    else
    {
        tft->fillScreen(TFT_BLACK);
        tft->setTextColor(TFT_RED, TFT_BLACK);
        tft->drawCentreString("Calibration failed", screenW / 2, screenH / 2 - 10, 2);
        tft->setTextColor(TFT_WHITE, TFT_BLACK);
        tft->drawCentreString("Restart to try again", screenW / 2, screenH / 2 + 15, 1);
        delay(1500);
    }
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
