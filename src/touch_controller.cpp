#include "touch_controller.h"
#include <Arduino.h>
#include <TFT_eSPI.h>
#include <math.h>
#include "../config.h"
#include "controller.h"

#ifndef CYD_TOUCH_CS
#define CYD_TOUCH_CS 33
#define CYD_TOUCH_IRQ 36
#define CYD_TOUCH_SCK 25
#define CYD_TOUCH_MOSI 32
#define CYD_TOUCH_MISO 39
#endif

// A full affine transform is fitted from all four measured screen corners.
// This handles swapped axes, either axis being reversed, and small panel skew.
struct Calibration
{
    float screenX[3];
    float screenY[3];
};

static Calibration cal = {};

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

// Do not gate touch input on PENIRQ. On some CYD revisions GPIO36 is not
// pulled up reliably, so the old IRQ-only test made every calibration wait
// forever even though the XPT2046 was returning coordinates. Z1/Z2 provide
// an independent, controller-level contact/pressure test.
static bool readRaw(uint16_t& x, uint16_t& y)
{
    const uint16_t z1 = readAxis(0xB0);
    const uint16_t z2 = readAxis(0xC0);
    const int pressure = (int)z1 + 4095 - (int)z2;
    if (z1 < 20 || z2 > 4075 || pressure < 100) return false;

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
    // PENIRQ is intentionally not used as the contact detector.
    pinMode(CYD_TOUCH_IRQ, INPUT);
}

// Solve the least-squares affine transform from four raw touch points to
// their known display coordinates. Gaussian elimination avoids assumptions
// about which raw axis corresponds to the screen's horizontal direction.
static bool solveAffine(const uint16_t rawX[4], const uint16_t rawY[4],
                        const int targetX[4], const int targetY[4],
                        Calibration& result)
{
    double m[3][4] = {};
    for (int i = 0; i < 4; ++i)
    {
        const double v[3] = { (double)rawX[i], (double)rawY[i], 1.0 };
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col) m[row][col] += v[row] * v[col];
            m[row][3] += v[row] * targetX[i];
        }
    }

    double n[3][4] = {};
    for (int i = 0; i < 4; ++i)
    {
        const double v[3] = { (double)rawX[i], (double)rawY[i], 1.0 };
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col) n[row][col] += v[row] * v[col];
            n[row][3] += v[row] * targetY[i];
        }
    }

    auto solve = [](double a[3][4], float out[3]) -> bool
    {
        for (int col = 0; col < 3; ++col)
        {
            int pivot = col;
            for (int row = col + 1; row < 3; ++row)
                if (fabs(a[row][col]) > fabs(a[pivot][col])) pivot = row;
            if (fabs(a[pivot][col]) < 1e-8) return false;
            if (pivot != col)
                for (int k = col; k < 4; ++k)
                {
                    double temp = a[col][k];
                    a[col][k] = a[pivot][k];
                    a[pivot][k] = temp;
                }
            const double divisor = a[col][col];
            for (int k = col; k < 4; ++k) a[col][k] /= divisor;
            for (int row = 0; row < 3; ++row)
            {
                if (row == col) continue;
                const double factor = a[row][col];
                for (int k = col; k < 4; ++k) a[row][k] -= factor * a[col][k];
            }
        }
        for (int i = 0; i < 3; ++i) out[i] = (float)a[i][3];
        return true;
    };

    if (!solve(m, result.screenX) || !solve(n, result.screenY)) return false;

    // Reject bad/noisy captures rather than silently accepting a broken map.
    for (int i = 0; i < 4; ++i)
    {
        const float x = result.screenX[0] * rawX[i] +
                        result.screenX[1] * rawY[i] + result.screenX[2];
        const float y = result.screenY[0] * rawX[i] +
                        result.screenY[1] * rawY[i] + result.screenY[2];
        if (fabs(x - targetX[i]) > 38.0f || fabs(y - targetY[i]) > 38.0f)
            return false;
    }
    return true;
}

void touchControllerCalibrate(TFT_eSPI* tft)
{
    const int screenW = tft->width();
    const int screenH = tft->height();
    const int targetX[4] = { 24, screenW - 25, screenW - 25, 24 };
    const int targetY[4] = { 50, 50, screenH - 25, screenH - 25 };

    tft->fillScreen(TFT_BLACK);
    tft->setTextDatum(MC_DATUM);
    tft->setTextColor(TFT_WHITE, TFT_BLACK);

    if (screenW != 320 || screenH != 240)
    {
        tft->drawCentreString("Display geometry mismatch", screenW / 2, screenH / 2 - 12, 2);
        tft->drawCentreString("Expected landscape 320 x 240", screenW / 2, screenH / 2 + 12, 1);
        while (true) delay(1000);
    }

    uint16_t x = 0, y = 0;
    uint16_t rawX[4] = {};
    uint16_t rawY[4] = {};

    tft->fillScreen(TFT_BLACK);
    tft->drawCentreString("Touch calibration", screenW / 2, 8, 2);
    tft->drawCentreString("Tap each cross in order", screenW / 2, 27, 1);
    tft->drawCentreString("If touch fails, check wiring", screenW / 2, 39, 1);

    for (uint8_t point = 0; point < 4; ++point)
    {
        tft->drawFastHLine(targetX[point] - 12, targetY[point], 25, TFT_YELLOW);
        tft->drawFastVLine(targetX[point], targetY[point] - 12, 25, TFT_YELLOW);
        tft->drawCircle(targetX[point], targetY[point], 6, TFT_WHITE);

        // A bounded wait makes a disconnected/misconfigured XPT2046 visible
        // instead of looking like a frozen firmware. The next attempt starts
        // from point one so stale partial calibration is never accepted.
        const uint32_t waitStart = millis();
        bool contacted = false;
        while ((uint32_t)(millis() - waitStart) < 20000)
        {
            if (readRaw(x, y))
            {
                contacted = true;
                break;
            }
            delay(8);
        }

        if (!contacted)
        {
            tft->fillScreen(TFT_BLACK);
            tft->setTextColor(TFT_RED, TFT_BLACK);
            tft->drawCentreString("Touch input not detected", screenW / 2, screenH / 2 - 14, 2);
            tft->setTextColor(TFT_WHITE, TFT_BLACK);
            tft->drawCentreString("Check GPIO25/26 audio conflict", screenW / 2, screenH / 2 + 8, 1);
            tft->drawCentreString("Retrying calibration...", screenW / 2, screenH / 2 + 24, 1);
            delay(1800);
            tft->fillScreen(TFT_BLACK);
            tft->setTextColor(TFT_WHITE, TFT_BLACK);
            tft->drawCentreString("Touch calibration", screenW / 2, 8, 2);
            tft->drawCentreString("Tap each cross in order", screenW / 2, 27, 1);
            point = 255; // restart the four-point sequence
            continue;
        }

        delay(80);
        uint32_t sumX = 0, sumY = 0;
        uint8_t samples = 0;
        const uint32_t sampleStart = millis();
        while (samples < 24 && (uint32_t)(millis() - sampleStart) < 1500)
        {
            if (readRaw(x, y))
            {
                sumX += x;
                sumY += y;
                ++samples;
            }
            delay(5);
        }
        if (samples < 8)
        {
            point = 255;
            continue;
        }
        rawX[point] = sumX / samples;
        rawY[point] = sumY / samples;

        tft->fillCircle(targetX[point], targetY[point], 4, TFT_GREEN);
        const uint32_t releaseStart = millis();
        while (readRaw(x, y) && (uint32_t)(millis() - releaseStart) < 5000) delay(8);
        delay(150);
    }

    Calibration candidate = {};
    if (solveAffine(rawX, rawY, targetX, targetY, candidate))
    {
        cal = candidate;
        tft->fillScreen(TFT_BLACK);
        tft->setTextColor(TFT_GREEN, TFT_BLACK);
        tft->drawCentreString("Calibration complete", screenW / 2, screenH / 2, 2);
        delay(650);
        tft->setTextDatum(TL_DATUM);
        tft->setTextColor(TFT_WHITE, TFT_BLACK);
        return;
    }

    tft->fillScreen(TFT_BLACK);
    tft->setTextColor(TFT_RED, TFT_BLACK);
    tft->drawCentreString("Calibration data invalid", screenW / 2, screenH / 2 - 12, 2);
    tft->setTextColor(TFT_WHITE, TFT_BLACK);
    tft->drawCentreString("Restarting calibration", screenW / 2, screenH / 2 + 12, 1);
    delay(1000);
    touchControllerCalibrate(tft);
}

uint8_t touchControllerRead()
{
    uint16_t rawX = 0, rawY = 0;
    if (!readRaw(rawX, rawY)) return 0;

    const int x = constrain((int)lroundf(cal.screenX[0] * rawX +
                                         cal.screenX[1] * rawY + cal.screenX[2]), 0, 319);
    const int y = constrain((int)lroundf(cal.screenY[0] * rawX +
                                         cal.screenY[1] * rawY + cal.screenY[2]), 0, 239);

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
