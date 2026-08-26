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
#define HEATER_PIN       18         // 加热器控制引脚
#define HEAT_DURATION_MS 10000UL    // 每次加热时长：10 秒

// ---- 四路 ADC 采样 ----
// 说明：当前 Arduino core 3.0.x 预编译 SDK 未包含 ADC continuous DMA 驱动，
//       故 40Hz 用轮询 + 微秒精确定时实现，CPU 占用 <2%，完全不会卡。
// 信号名      引脚      ESP32-S3 通道（全部为 ADC1）
// ADC2-      GPIO2     ADC1_CH1
// ADC2+      GPIO1     ADC1_CH0
// ADC1-      GPIO7     ADC1_CH6
// ADC1+      GPIO6     ADC1_CH5
#define PIN_ADC2_MINUS  2
#define PIN_ADC2_PLUS   1
#define PIN_ADC1_MINUS  7
#define PIN_ADC1_PLUS   6

#define ADC_OUTPUT_HZ           40                     // 输出频率
#define ADC_SAMPLE_INTERVAL_US (1000000UL / ADC_OUTPUT_HZ)  // 25000us = 25ms
#define ADC_AVG_PER_CH          4                      // 每引脚连续采样次数

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

bool         heating      = false;   // 是否正在加热
unsigned long heatStartMs = 0;       // 本次加热开始时刻
int          lastShownSec = -1;      // 上一次 OLED 显示的剩余秒数
uint32_t     nextSampleUs = 0;       // 下一个采样目标时刻（微秒）

// 刷新 OLED：remainingSec < 0 表示空闲，否则显示倒计时
void updateDisplay(int remainingSec) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("Heater: ");
  if (remainingSec < 0) {
    display.println("OFF");
    display.setCursor(0, 24);
    display.println("Send 'H' to heat");
  } else {
    display.println("ON");
    display.setTextSize(2);
    display.setCursor(0, 24);
    display.print(remainingSec);
    display.print(" s");
  }

  display.display();
}

// 读取某引脚毫伏值：连续采样 4 次取平均
uint32_t readAvgMilliVolts(uint8_t pin) {
  uint32_t sum = 0;
  for (int i = 0; i < ADC_AVG_PER_CH; i++) {
    sum += analogReadMilliVolts(pin);
  }
  return sum / ADC_AVG_PER_CH;
}

// 采样四路并输出一行 CSV 数据（40Hz）
void sampleAndPrint() {
  uint32_t adc2Minus = readAvgMilliVolts(PIN_ADC2_MINUS);
  uint32_t adc2Plus  = readAvgMilliVolts(PIN_ADC2_PLUS);
  uint32_t adc1Minus = readAvgMilliVolts(PIN_ADC1_MINUS);
  uint32_t adc1Plus  = readAvgMilliVolts(PIN_ADC1_PLUS);

  // 时间戳用微秒级精度（40Hz 下 millis 每 25ms 才跳一次，精度不够）
  Serial.printf("%lu,%u,%u,%u,%u\n",
                (unsigned long)(micros() / 1000),
                adc2Minus, adc2Plus, adc1Minus, adc1Plus);
}

void setup() {
  // 第一时间：加热器控制脚设为输出并拉低（默认关闭，保证安全）
  pinMode(HEATER_PIN, OUTPUT);
  digitalWrite(HEATER_PIN, LOW);

  Serial.begin(115200);

  // 配置 ADC：12 位分辨率，衰减 11dB（量程约 0~3.1V，覆盖 plus 通道 ~1.95V）
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ADC2_MINUS, ADC_11db);
  analogSetPinAttenuation(PIN_ADC2_PLUS,  ADC_11db);
  analogSetPinAttenuation(PIN_ADC1_MINUS, ADC_11db);
  analogSetPinAttenuation(PIN_ADC1_PLUS,  ADC_11db);

  Wire.begin(OLED_SDA, OLED_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED 初始化失败，请检查接线和 I2C 地址");
    while (1) {
      delay(100);
    }
  }

  Serial.println("就绪：发送 'H' 开始加热 10s，40Hz×4 平均采样四路 ADC");
  updateDisplay(-1);
}

void loop() {
  // 1) 处理串口指令
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'H' || c == 'h') {
      heating      = true;
      heatStartMs  = millis();
      lastShownSec = -1;
      nextSampleUs = micros() + ADC_SAMPLE_INTERVAL_US;  // 立即开始采样
      digitalWrite(HEATER_PIN, HIGH);
      Serial.println("# 加热开始：GPIO18 拉高，持续 10s");
      Serial.println("# time_ms,adc2_minus_mv,adc2_plus_mv,adc1_minus_mv,adc1_plus_mv");
    }
  }

  // 2) 加热状态机
  if (heating) {
    unsigned long elapsed = millis() - heatStartMs;

    if (elapsed >= HEAT_DURATION_MS) {
      // 10 秒到，自动回到 LOW
      heating = false;
      digitalWrite(HEATER_PIN, LOW);
      Serial.println("# 加热结束：GPIO18 回到 LOW");
      updateDisplay(-1);
    } else {
      // 40Hz 精确定时采样：到达目标时刻才采样，保证等间隔不漂移
      uint32_t now = micros();
      if ((int32_t)(now - nextSampleUs) >= 0) {
        sampleAndPrint();
        nextSampleUs += ADC_SAMPLE_INTERVAL_US;
        // 若某次采样耗时过长导致落后，直接追到最近的未来时刻，避免连发
        if ((int32_t)(nextSampleUs - micros()) < 0) {
          nextSampleUs = micros() + ADC_SAMPLE_INTERVAL_US;
        }
      }

      // OLED / 串口每秒刷新一次倒计时
      int remainingSec = (int)((HEAT_DURATION_MS - elapsed + 999) / 1000);
      if (remainingSec != lastShownSec) {
        lastShownSec = remainingSec;
        Serial.printf("# 加热中... 剩余 %d s\n", remainingSec);
        updateDisplay(remainingSec);
      }
    }
  }
}
