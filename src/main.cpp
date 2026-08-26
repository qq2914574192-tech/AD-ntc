#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---- OLED 屏幕参数（0.96 寸 SSD1306，128x64）----
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64

// 接线：SCL -> GPIO4，SDA -> GPIO5
#define OLED_SCL 4
#define OLED_SDA 5
// I2C 地址通常为 0x3C（部分模块为 0x3D）
#define OLED_ADDR 0x3C

// ---- 加热器控制 ----
#define HEATER_PIN       18         // 加热器控制引脚（已确认 GPIO18）
#define HEAT_DURATION_MS 10000UL    // 每次加热时长：10 秒

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

bool        heating      = false;   // 是否正在加热
unsigned long heatStartMs = 0;      // 本次加热开始时刻
int         lastShownSec = -1;      // 上一次显示的剩余秒数（用于每秒刷新一次）

// 刷新 OLED：remainingSec < 0 表示未加热（空闲），否则显示倒计时
void updateDisplay(int remainingSec) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // 第一行：加热状态
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("Heater: ");
  if (remainingSec < 0) {
    display.println("OFF");
    display.setCursor(0, 24);
    display.println("Send 'H' to heat");
  } else {
    display.println("ON");

    // 第二行：大号倒计时
    display.setTextSize(2);
    display.setCursor(0, 24);
    display.print(remainingSec);
    display.print(" s");
  }

  display.display();
}

void setup() {
  // 第一时间：加热器控制脚设为输出并拉低（默认关闭，保证安全）
  pinMode(HEATER_PIN, OUTPUT);
  digitalWrite(HEATER_PIN, LOW);

  Serial.begin(115200);

  Wire.begin(OLED_SDA, OLED_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED 初始化失败，请检查接线和 I2C 地址");
    while (1) {
      delay(100);
    }
  }

  Serial.println("就绪：发送字符 'H' 开始加热 10 秒");
  updateDisplay(-1); // 显示空闲状态
}

void loop() {
  // 1) 处理串口指令
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'H' || c == 'h') {
      heating      = true;
      heatStartMs  = millis();   // 重新计时
      lastShownSec = -1;         // 立即刷新显示
      digitalWrite(HEATER_PIN, HIGH);
      Serial.println("加热开始：GPIO18 拉高，持续 10s");
    }
  }

  // 2) 加热状态机：到时间自动关闭
  if (heating) {
    unsigned long elapsed = millis() - heatStartMs;

    if (elapsed >= HEAT_DURATION_MS) {
      // 10 秒到，自动回到 LOW
      heating = false;
      digitalWrite(HEATER_PIN, LOW);
      Serial.println("加热结束：GPIO18 回到 LOW");
      updateDisplay(-1); // 显示空闲状态
    } else {
      // 计算剩余秒数（向上取整）
      int remainingSec = (int)((HEAT_DURATION_MS - elapsed + 999) / 1000);
      if (remainingSec != lastShownSec) {
        lastShownSec = remainingSec;
        Serial.printf("加热中... 剩余 %d s\n", remainingSec);
        updateDisplay(remainingSec);
      }
    }
  }
}
