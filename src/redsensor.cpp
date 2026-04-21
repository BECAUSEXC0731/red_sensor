#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_GFX.h>

// 软件I2C引脚配置
#define I2C_SCL 48
#define I2C_SDA 47

// OLED 配置
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define SCREEN_ADDRESS 0x3C


// 创建软件 I2C 对象，编号为 0
TwoWire swWire = TwoWire(0);
// 创建 OLED 显示对象，传入尺寸、I2C 对象和复位引脚
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &swWire, OLED_RESET);

// 八路红外传感器引脚配置
const int irPins[8] = {4, 5, 6, 7, 15, 16, 17, 18};

// 存储传感器状态
// 数组，保存当前读取到的传感器状态
bool irStates[8] = {false};
bool lastPrinted[8] = {false};

void redsensor_setup() {
    Serial.begin(115200);
    delay(100);
    
    Serial.println("\n=== 系统启动 ===");
    
    // 初始化软件I2C
    swWire.begin(I2C_SDA, I2C_SCL);
    swWire.setClock(400000);
    
    // 初始化红外传感器引脚
    Serial.println("setup red sensor...");
    for (int i = 0; i < 8; i++) {
        // 将引脚设为输入模式，并开启内部上拉电阻
        pinMode(irPins[i], INPUT_PULLUP);
        Serial.printf("传感器%d - GPIO%d\n", i+1, irPins[i]);
        delay(10);
    }
    
    // 等待传感器稳定
    delay(500);
    
    // 读取初始状态
    Serial.println("读取初始状态:");
    for (int i = 0; i < 8; i++) {
        irStates[i] = digitalRead(irPins[i]);
        Serial.printf("传感器%d: %s\n", i+1, irStates[i] == LOW ? "有障碍物" : "无障碍");
    }
    
    // 初始化OLED
    Serial.println("初始化OLED...");
    if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
        Serial.println("SSD1306 初始化失败！");
        while (true) delay(1000);
    }
    
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("系统初始化完成");
    display.display();
    
    delay(2000);
    Serial.println("=== 系统就绪，开始监测 ===\n");
}

void redsensor_update() {
    for (int i = 0; i < 8; i++) {
        bool currentState = digitalRead(irPins[i]);
        
        if (currentState != irStates[i]) {
            irStates[i] = currentState;
            
            // 状态改变时打印到串口
            if (irStates[i] == LOW) {
                Serial.printf("🔴 传感器%d 检测到障碍物！(GPIO%d)\n", i+1, irPins[i]);
            } else {
                Serial.printf("🟢 传感器%d 恢复正常 (GPIO%d)\n", i+1, irPins[i]);
            }
        }
    }
}

void redsensor_oled_display() {
    display.clearDisplay();
    
    // 标题
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("eight-red-sensor");
    display.drawLine(0, 10, SCREEN_WIDTH, 10, SSD1306_WHITE);
    
    // 显示传感器状态 - 两行显示
    display.setTextSize(1);
    
    // 第一行：传感器1-4
    display.setCursor(0, 20);
    for (int i = 0; i < 4; i++) {
        display.printf("S%d:", i+1);
        if (irStates[i] == LOW) {  // 检测到障碍物
            display.fillRect(display.getCursorX(), 18, 6, 6, SSD1306_WHITE);
            display.setCursor(display.getCursorX() + 7, 20);
        } else {
            display.drawRect(display.getCursorX(), 18, 6, 6, SSD1306_WHITE);
            display.setCursor(display.getCursorX() + 7, 20);
        }
        display.print(" ");
    }
    
    // 第二行：传感器5-8
    display.setCursor(0, 40);
    for (int i = 4; i < 8; i++) {
        display.printf("S%d:", i+1);
        if (irStates[i] == LOW) {
            display.fillRect(display.getCursorX(), 38, 6, 6, SSD1306_WHITE);
            display.setCursor(display.getCursorX() + 7, 40);
        } else {
            display.drawRect(display.getCursorX(), 38, 6, 6, SSD1306_WHITE);
            display.setCursor(display.getCursorX() + 7, 40);
        }
        display.print(" ");
    }
    
    // 底部统计
    int count = 0;
    for (int i = 0; i < 8; i++) {
        if (irStates[i] == LOW) count++;
    }
    display.setTextSize(1);
    display.setCursor(0, 55);
    display.printf("activate: %d/8", count);
    
    display.display();
}
 