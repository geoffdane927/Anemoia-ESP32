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

static constexpr uint32_t CAL_MAGIC = 0x43414C31;
static constexpr char CAL_FILE[] = "/anemoia.touch";
struct Calibration { uint32_t magic; uint16_t xMin, xMax, yMin, yMax; };
static Calibration cal = { CAL_MAGIC, CYD_TOUCH_X_MIN, CYD_TOUCH_X_MAX, CYD_TOUCH_Y_MIN, CYD_TOUCH_Y_MAX };

static uint8_t transferByte(uint8_t v) {
    uint8_t r=0;
    for(int b=7;b>=0;--b) {
        digitalWrite(CYD_TOUCH_SCK,LOW);
        digitalWrite(CYD_TOUCH_MOSI,(v>>b)&1);
        digitalWrite(CYD_TOUCH_SCK,HIGH);
        r=(uint8_t)((r<<1)|(digitalRead(CYD_TOUCH_MISO)?1:0));
    }
    digitalWrite(CYD_TOUCH_SCK,LOW); return r;
}
static uint16_t readAxis(uint8_t cmd) {
    digitalWrite(CYD_TOUCH_CS,LOW); transferByte(cmd);
    uint16_t v=(uint16_t)transferByte(0)<<8; v|=transferByte(0);
    digitalWrite(CYD_TOUCH_CS,HIGH); return (v>>3)&0x0FFF;
}
static bool readRaw(uint16_t &x,uint16_t &y) {
    if(digitalRead(CYD_TOUCH_IRQ)==HIGH) return false;
    uint32_t sx=0,sy=0;
    for(int i=0;i<5;i++){sx+=readAxis(0xD0);sy+=readAxis(0x90);}
    x=sx/5;y=sy/5;return true;
}
void touchControllerBegin() {
    pinMode(CYD_TOUCH_CS,OUTPUT); digitalWrite(CYD_TOUCH_CS,HIGH);
    pinMode(CYD_TOUCH_SCK,OUTPUT); digitalWrite(CYD_TOUCH_SCK,LOW);
    pinMode(CYD_TOUCH_MOSI,OUTPUT); digitalWrite(CYD_TOUCH_MOSI,LOW);
    pinMode(CYD_TOUCH_MISO,INPUT); pinMode(CYD_TOUCH_IRQ,INPUT);
}
static bool loadCal() {
    File f=SD.open(CAL_FILE,FILE_READ); if(!f) return false;
    Calibration c{}; bool ok=f.size()==sizeof(c)&&f.read((uint8_t*)&c,sizeof(c))==sizeof(c); f.close();
    if(!ok||c.magic!=CAL_MAGIC||abs((int)c.xMax-(int)c.xMin)<500||abs((int)c.yMax-(int)c.yMin)<500) return false;
    cal=c; return true;
}
void touchControllerCalibrate(TFT_eSPI *tft) {
    if(loadCal()) return;
    const int px[4]={22,297,297,22}, py[4]={22,22,217,217};
    uint16_t rx[4]={},ry[4]={};
    tft->fillScreen(TFT_BLACK); tft->setTextColor(TFT_WHITE,TFT_BLACK);
    tft->drawCentreString("Touch calibration",160,4,2);
    tft->drawCentreString("Tap each cross as it appears",160,30,1);
    for(uint8_t p=0;p<4;p++) {
        tft->fillRect(0,65,320,150,TFT_BLACK);
        tft->drawFastHLine(px[p]-10,py[p],21,TFT_YELLOW);
        tft->drawFastVLine(px[p],py[p]-10,21,TFT_YELLOW);
        tft->drawCircle(px[p],py[p],5,TFT_WHITE);
        uint16_t x=0,y=0;
        while(!readRaw(x,y)) delay(5);
        uint32_t sx=0,sy=0; uint8_t n=0;
        while(n<12){if(readRaw(x,y)){sx+=x;sy+=y;n++;}delay(3);}
        rx[p]=sx/n; ry[p]=sy/n;
        tft->fillCircle(px[p],py[p],4,TFT_GREEN);
        while(readRaw(x,y)) delay(5);
        delay(150);
    }
    Calibration c={CAL_MAGIC,rx[0],rx[0],ry[0],ry[0]};
    for(uint8_t i=1;i<4;i++){c.xMin=min(c.xMin,rx[i]);c.xMax=max(c.xMax,rx[i]);c.yMin=min(c.yMin,ry[i]);c.yMax=max(c.yMax,ry[i]);}
    if(c.xMax-c.xMin>500&&c.yMax-c.yMin>500) {
        cal=c;
        SD.remove(CAL_FILE);
        File f=SD.open(CAL_FILE,FILE_WRITE);
        bool saved=false;
        if(f){saved=f.write((const uint8_t*)&cal,sizeof(cal))==sizeof(cal);f.close();}
        tft->fillScreen(TFT_BLACK);
        tft->setTextColor(saved?TFT_GREEN:TFT_RED,TFT_BLACK);
        tft->drawCentreString(saved?"Calibration saved to SD":"SD save failed",160,105,2);
        delay(900);
    } else {
        tft->fillScreen(TFT_BLACK);tft->setTextColor(TFT_RED,TFT_BLACK);
        tft->drawCentreString("Calibration failed",160,95,2);
        tft->setTextColor(TFT_WHITE,TFT_BLACK);
        tft->drawCentreString("Remove /anemoia.touch",160,125,1);delay(1500);
    }
}
uint8_t touchControllerRead() {
    uint16_t rx,ry; if(!readRaw(rx,ry)) return 0;
    int x=constrain(map((long)ry,cal.yMin,cal.yMax,0,319),0,319);
    int y=constrain(map((long)rx,cal.xMin,cal.xMax,0,239),0,239);
    if(runtime_config.rotation==3){x=319-x;y=239-y;}
    uint8_t s=0;
    if(x<48){if(y<80)s|=(uint8_t)CONTROLLER::Up;else if(y>160)s|=(uint8_t)CONTROLLER::Down;else if(y<120)s|=(uint8_t)CONTROLLER::Left;else s|=(uint8_t)CONTROLLER::Right;}
    else if(x>272){if(y<120)s|=(uint8_t)CONTROLLER::A;else s|=(uint8_t)CONTROLLER::B;}
    else if(y<34){if(x>=140&&x<=180)s|=(uint8_t)CONTROLLER::Start|(uint8_t)CONTROLLER::Select;else if(x<160)s|=(uint8_t)CONTROLLER::Select;else s|=(uint8_t)CONTROLLER::Start;}
    return s;
}
