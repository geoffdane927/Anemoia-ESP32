#ifndef CONFIG_CYD_H
#define CONFIG_CYD_H

// The 2.4-inch CYD clone uses an ILI9341 at 40MHz. Skip alternate complete
// display frames while keeping CPU/PPU/APU emulation at NTSC speed.
#define FRAMESKIP

#include "src/ControllerTypes.h"
// Integrated XPT2046 touchscreen is the default input. CT_NES and CT_UART
// remain available for optional external controllers.
#define CONTROLLER_TYPE CT_TOUCH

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

// Screen Configuration
#define TFT_BACKLIGHT_ENABLE
#define TFT_BACKLIGHT_PIN 21
// Keep the original CYD landscape orientation; display rotation is applied once by setup().
#define SCREEN_ROTATION   3
#define SCREEN_SWAP_BYTES

// MicroSD card module Pins
// SD card SPI frequency (try lower if you have issues with SD card initialization, e.g. 4000000)
#define SD_FREQ                  80000000
#define SD_MOSI_PIN              23
#define SD_MISO_PIN              19
#define SD_SCLK_PIN              18
#define SD_CS_PIN                5
#define SD_SPI_PORT              VSPI

// NES controller pins (CYD easily accessible GPIO pins)
#define CONTROLLER_NES_CLK       22
#define CONTROLLER_NES_LATCH     27
#define CONTROLLER_NES_DATA      35

// Unused button pins (set to -1 for CYD)
#define A_BUTTON                 -1
#define B_BUTTON                 -1
#define LEFT_BUTTON              -1
#define RIGHT_BUTTON             -1
#define UP_BUTTON                -1
#define DOWN_BUTTON              -1
#define START_BUTTON             -1
#define SELECT_BUTTON            -1

// Unused SNES controller pins (set to -1 for CYD)
#define CONTROLLER_SNES_CLK      -1
#define CONTROLLER_SNES_LATCH    -1
#define CONTROLLER_SNES_DATA     -1

// Unused PS1/PS2 controller pins (set to -1 for CYD)
#define CONTROLLER_PSX_DATA      -1
#define CONTROLLER_PSX_COMMAND  -1
#define CONTROLLER_PSX_ATTENTION -1
#define CONTROLLER_PSX_CLK       -1

// For Serial1 connection to receive button presses from a separate controller adapter device.
#define CONTROLLER_UART_TX       27
#define CONTROLLER_UART_RX       22

// CYD speaker output uses the ESP32 DAC on GPIO26.
// In setupI2SDAC(), DAC_PIN 0 selects I2S_DAC_CHANNEL_RIGHT_EN (GPIO26).
// GPIO25 is reserved for the XPT2046 touchscreen clock (CYD_TOUCH_SCK).
#define DAC_PIN                  0

// #define DEBUG
// #define ENABLE_PROFILING

#endif
