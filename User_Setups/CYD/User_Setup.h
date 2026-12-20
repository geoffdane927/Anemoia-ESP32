// CYD 2.4-inch 2432S024R clone: ILI9341 TFT + XPT2046 touch.
// TFT_eSPI display pins: MOSI=13, SCLK=14, CS=15, DC=2, backlight=21.
#define ILI9341_DRIVER
// #define ST7789_DRIVER

#define TFT_WIDTH  240
#define TFT_HEIGHT 320

#define TFT_RGB_ORDER TFT_BGR
#define TFT_INVERSION_OFF

#define TFT_MOSI 13
#define TFT_MISO 12
#define TFT_SCLK 14
#define TFT_CS   15
#define TFT_DC   2
#define TFT_RST  -1

// Touch is read by src/touch_controller.cpp on its dedicated CYD pins.
#define TOUCH_CS -1

#define LOAD_GLCD
#define LOAD_FONT2

// ILI9341 on this clone is not reliable at 80MHz.
// FRAMESKIP keeps emulation at NTSC speed while limiting TFT transfers.
#define SPI_FREQUENCY 40000000
#define USE_HSPI_PORT
