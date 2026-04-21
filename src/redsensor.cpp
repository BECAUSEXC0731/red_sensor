#include "Redsensor.h"

const int irPins[8] = {4, 5, 6, 7, 15, 16, 17, 18};

TwoWire swWire = TwoWire(0);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &swWire, OLED_RESET);

bool irStates[8] = {false};

void redsensor_setup() {
    swWire.begin(I2C_SDA, I2C_SCL);
    swWire.setClock(400000);

    for (int i = 0; i < 8; i++) {
        pinMode(irPins[i], INPUT_PULLUP);
        delay(10);
    }
    delay(100);

    for (int i = 0; i < 8; i++) {
        irStates[i] = (digitalRead(irPins[i]) == HIGH);  // 黑线为 HIGH
    }

    if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
        Serial.println("OLED 初始化失败！");
        while (true) delay(1000);
    }
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("Redsensor Ready");
    display.display();
    delay(500);
}

void redsensor_update() {
    for (int i = 0; i < 8; i++) {
        bool current = (digitalRead(irPins[i]) == HIGH);
        if (current != irStates[i]) {
            irStates[i] = current;
        }
    }
}

void redsensor_oled_display() {
    display.clearDisplay();

    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("Line Follower");
    display.drawLine(0, 10, SCREEN_WIDTH, 10, SSD1306_WHITE);

    display.setCursor(0, 20);
    for (int i = 0; i < 4; i++) {
        display.printf("S%d:", i+1);
        if (irStates[i]) {
            display.fillRect(display.getCursorX(), 18, 6, 6, SSD1306_WHITE);
        } else {
            display.drawRect(display.getCursorX(), 18, 6, 6, SSD1306_WHITE);
        }
        display.setCursor(display.getCursorX() + 7, 20);
        display.print(" ");
    }

    display.setCursor(0, 40);
    for (int i = 4; i < 8; i++) {
        display.printf("S%d:", i+1);
        if (irStates[i]) {
            display.fillRect(display.getCursorX(), 38, 6, 6, SSD1306_WHITE);
        } else {
            display.drawRect(display.getCursorX(), 38, 6, 6, SSD1306_WHITE);
        }
        display.setCursor(display.getCursorX() + 7, 40);
        display.print(" ");
    }

    int cnt = 0;
    for (int i = 0; i < 8; i++) if (irStates[i]) cnt++;
    display.setCursor(0, 55);
    display.printf("Active: %d/8", cnt);

    display.display();
}

int redsensor_read(int idx) {
    if (idx < 0 || idx >= 8) return 0;
    return irStates[idx] ? 1 : 0;   // 黑线返回 1
}