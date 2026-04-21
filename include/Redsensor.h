#ifndef REDSENSOR_H
#define REDSENSOR_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_GFX.h>

// 软件 I2C 引脚（ESP32 示例，可根据实际修改）
#define I2C_SCL 48
#define I2C_SDA 47

// OLED 配置
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET   -1
#define SCREEN_ADDRESS 0x3C

// 八路红外传感器引脚（根据实际接线修改）
extern const int irPins[8];

// 初始化传感器和 OLED
void redsensor_setup();

// 更新所有传感器状态（应在主循环中频繁调用）
void redsensor_update();

// 在 OLED 上显示传感器状态
void redsensor_oled_display();

// 读取指定通道的状态（返回 1=检测到黑线，0=未检测到）
int redsensor_read(int idx);

#endif