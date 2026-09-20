/*
 * ============================================================================
 *  项目：NTC 温度采集（ESP32-S3, PlatformIO / Arduino）
 *  日期：2026-09-03
 *   未完成加热器开始加热之后开发板电压由3.3跳变到2.8 温度较高由44度和35度温差基本正确！！！！！！！！
 *  ── 已完成 ────────────────────────────────────────────────────────────────
 *  1. OLED 显示（SSD1306 128x64, I2C, SCL=GPIO4 / SDA=GPIO5）。
 *  2. 加热器控制（GPIO18）：上电默认 OUTPUT/LOW，串口发送 H 后执行
 *     「5s 基线 + 10s 加热」，结束或发生故障时自动回 LOW。
 *  3. 四路 ADC，两条后端路径由 USE_ADS1115 切换，两条都参与编译：
 *     - ADS1115（当前启用，外置 16 位 ΔΣ，与 OLED/SHT45 共用 I2C）：
 *         A0 = ADC2-，A1 = ADC2+，A2 = ADC1-，A3 = ADC1+。
 *         通道顺序与 ChannelIndex 一致，通道号可直接当 AIN 号用。
 *     - ESP32-S3 ADC1（备用对照，12 位 + 11dB）：
 *         ADC2- = GPIO2，ADC2+ = GPIO1，ADC1- = GPIO7，ADC1+ = GPIO6。
 *  4. 采样与滤波（两条路径共用 EMA、阻值/温度换算和 CSV 输出）：
 *     每次切换通道先丢弃 1 次读数，再取中值，然后做 EMA（alpha=0.25）；
 *     按桥路方向分别计算四只 NTC 阻值，再用 R25=10k、B=3380K 换算温度。
 *     - ADS1115 路径：每输出周期直接做一整轮四通道 9 点中值，输出 5Hz。
 *     - ESP32 路径：中值 5 点，100Hz 原始点每 10 点平均为 10Hz 出测量值。
 *     ADS1115 峰值只有 860 次转换/秒，而 ESP32 路径需要 100×24=2400 次/秒，
 *     所以两条路径不可能共用同一个速率；这是芯片吞吐上限，不是驱动问题。
 *  5. 差分、显示、输出及保护：
 *     加热前对两对 NTC 温差做 5s 基线，加热时显示基线修正后的 P1/P2
 *     温差、加热状态和已加热秒数；串口输出完整 CSV；
 *     ADC/换算无效时立即关闭加热。
 *  6. 待机实时监测（未发送 H 时）：
 *     持续采样并在 OLED 上显示四路电压与换算温度，OLED 每 2s（0.5Hz）
 *     刷新一次；刷新为阻塞操作，可能造成采样间隔不均匀，不能把标称
 *     输出率当作精确实测频率。故障锁存后监测停止，FAULT 画面保持到
 *     下一次发送 H。
 *  7. SHT45 参考温度（与 OLED 共用 I2C，地址 0x44）：
 *     每 2s 读取一次温度，显示在 OLED 最后一行，用于 NTC 定标。
 *
 *  ── 重要参数与限制 ────────────────────────────────────────────────────────
 *  8. nihe 电压拟合已由 USE_NIHE=false 旁路：那套系数是按 ESP32-S3 ADC 的
 *     非线性标定的，不能套用到 ADS1115 上。旁路时 calibratedMv 直接等于
 *     filteredMv，OLED 的 CAL* 一并隐藏。详见 src/nihe.cpp 与 NIHE_README.md。
 *
 *  ADS1115 数据率分阶段：基线 128SPS（求低噪声），加热 860SPS（求带宽抓
 *  瞬态）。基线阶段每轮四通道中值约 360ms，实际输出约 2.7Hz，低于 5Hz 标称；
 *  基线不打印 CSV，只累积平均值，因此不影响结果。加热阶段 860SPS 下每轮约
 *  100ms，5Hz 标称可以满足。
 *  ADS1115 用内部带隙基准，不是比例式：桥压跌落不会让读数等比缩小。这是相对
 *  ESP32 ADC 的实质优势。但它仍无法替代实测的桥压，见下一条。
 *
 *  基线/待机桥压采用最新实测 3290mV；加热桥压暂用同值，须实测复核。
 *  ADC+ 桥臂：VCC--NTC--ADC+--10k--GND
 *  ADC- 桥臂：VCC--10k--ADC---NTC--GND
 *  固定 VCC 和 NTC B 值换算仍存在器件误差；最终科研数据需要恒温源逐路标定。
 *  换用 ADS1115 不改变这一点：VCC_HEATING_MV 常量仍需实测后更新。
 *
 *  加热阶段 CSV（5Hz，9 列）：
 *  time_s,
 *  pair1_base_c,pair2_base_c,
 *  adc2_minus_c,adc2_plus_c,adc1_minus_c,adc1_plus_c,
 *  pair1_delta_c,pair2_delta_c
 *  基线均值在加热期间为常量；基线校正需自行做
 *  pair*_delta_c - pair*_base_c。差分是两路温度相减（不是 ADC 电压差分）。
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include "Adafruit_SHT4x.h"
#include "Adafruit_ADS1015.h"
#include "nihe.h"

// ---- OLED ----
constexpr uint8_t SCREEN_WIDTH = 128;
constexpr uint8_t SCREEN_HEIGHT = 64;
constexpr uint8_t OLED_SCL = 4;
constexpr uint8_t OLED_SDA = 5;
constexpr uint8_t OLED_ADDR = 0x3C;
constexpr uint32_t OLED_REFRESH_MS = 200;

// ---- 加热器 ----
constexpr uint8_t HEATER_PIN = 18;
constexpr uint32_t BASELINE_MS = 5000UL;
constexpr uint32_t HEAT_DURATION_MS = 10000UL;

// ---- 待机实时监测（未发送 H 时在 OLED 上显示各 ADC 通道值）----
constexpr uint32_t MONITOR_OLED_MS = 2000UL;  // 0.5Hz 刷新，尽量少打扰采样
constexpr uint32_t SHT_READ_MS = 2000UL;      // SHT45 参考温度读取周期（约 0.5Hz）

// ---- ADC 通道顺序 ----
enum ChannelIndex : uint8_t {
  CH_ADC2_MINUS = 0,
  CH_ADC2_PLUS,
  CH_ADC1_MINUS,
  CH_ADC1_PLUS,
  CHANNEL_COUNT
};

constexpr uint8_t ADC_PINS[CHANNEL_COUNT] = {2, 1, 7, 6};
constexpr bool CHANNEL_IS_PLUS[CHANNEL_COUNT] = {false, true, false, true};
static_assert(CHANNEL_COUNT == nihe::kChannelCount &&
              ADC_PINS[0] == 2 && ADC_PINS[1] == 1 &&
              ADC_PINS[2] == 7 && ADC_PINS[3] == 6,
              "nihe calibration must follow GPIO order 2,1,7,6");

// ---- ADC 后端选择 ----
// 两条路径都编译进来，改这一行即可切换，便于对照两种 ADC 的表现。
constexpr bool USE_ADS1115 = true;
// nihe 系数是按 ESP32-S3 ADC 的非线性标定的，换到 ADS1115 后不再适用。
// 置 false 时 calibratedMv 直接等于 filteredMv，OLED 的 CAL* 告警一并隐藏。
constexpr bool USE_NIHE = false;

// ---- ADS1115（与 OLED/SHT45 共用 I2C）----
// 地址 0x48，与 OLED 的 0x3C、SHT45 的 0x44 不冲突。ADDR 引脚接 GND 时为 0x48。
// AIN0..AIN3 依次接 ADC2-、ADC2+、ADC1-、ADC1+，与 ChannelIndex 顺序一致，
// 因此通道号可直接当 AIN 号用。
// 单端输入映射 0..+FS -> 0..32767。桥路节点最高约 2096mV，GAIN_TWO(±2.048V)
// 会削顶，所以必须用 GAIN_ONE(±4.096V)，对应 LSB = 125µV。
constexpr adsGain_t ADS_GAIN = GAIN_ONE;
// 基线阶段求低噪声，加热阶段求带宽抓瞬态。ADS1115 的 8SPS 档工频抑制最好，
// 但 128SPS 已足够安静且不至于让基线慢到离谱。
constexpr uint16_t ADS_DR_BASELINE = ADS1115_REG_CONFIG_DR_128SPS;
constexpr uint16_t ADS_DR_HEATING  = ADS1115_REG_CONFIG_DR_860SPS;
// 与驱动 getDataRateSps() 的映射保持一致，供串口横幅直接打印。
constexpr uint16_t ADS_DR_BASELINE_SPS = 128;
constexpr uint16_t ADS_DR_HEATING_SPS  = 860;
static_assert(ADS_DR_BASELINE == ADS1115_REG_CONFIG_DR_128SPS &&
              ADS_DR_HEATING == ADS1115_REG_CONFIG_DR_860SPS,
              "ADS_DR_*_SPS must match the ADS1115_REG_CONFIG_DR_* selected");
// 每个输出周期每通道的转换次数 = 1（丢弃）+ MEDIAN_SAMPLE_COUNT_ADS。
// 860SPS + 100kHz I2C 下每次约 2.5ms，40 次约 100ms，200ms 预算内。
// 上限约 25 点中值（100 次转换约 250ms）；需要更强噪声抑制时可上调。
constexpr uint8_t MEDIAN_SAMPLE_COUNT_ADS = 9;
constexpr uint16_t ADS_OUTPUT_HZ = 5;
constexpr uint32_t ADS_OUTPUT_INTERVAL_US = 1000000UL / ADS_OUTPUT_HZ;

// ---- 采样和滤波（ESP32 ADC 路径）----
constexpr uint16_t ADC_RAW_HZ = 100;
constexpr uint16_t ADC_OUTPUT_HZ = 10;
constexpr uint32_t ADC_RAW_INTERVAL_US = 1000000UL / ADC_RAW_HZ;
constexpr uint8_t ADC_SAMPLES_PER_OUTPUT = ADC_RAW_HZ / ADC_OUTPUT_HZ;
constexpr uint8_t MEDIAN_SAMPLE_COUNT = 5;
constexpr float EMA_ALPHA = 0.25f;

// 中值缓冲区按两条路径中较大的一侧开。
constexpr uint8_t MEDIAN_SAMPLE_COUNT_MAX =
    MEDIAN_SAMPLE_COUNT_ADS > MEDIAN_SAMPLE_COUNT ? MEDIAN_SAMPLE_COUNT_ADS
                                                  : MEDIAN_SAMPLE_COUNT;

// 当前后端的一个输出周期。
constexpr uint32_t SAMPLE_INTERVAL_US =
    USE_ADS1115 ? ADS_OUTPUT_INTERVAL_US : ADC_RAW_INTERVAL_US;

static_assert(ADC_RAW_HZ % ADC_OUTPUT_HZ == 0,
              "ADC_RAW_HZ must be divisible by ADC_OUTPUT_HZ");
static_assert(MEDIAN_SAMPLE_COUNT % 2 == 1,
              "Median filter sample count must be odd");
static_assert(MEDIAN_SAMPLE_COUNT_ADS % 2 == 1,
              "ADS1115 median filter sample count must be odd");
static_assert(1000000UL % ADS_OUTPUT_HZ == 0,
              "ADS_OUTPUT_HZ must divide 1e6 evenly");

// ---- 电桥、NTC 和安全参数 ----
constexpr float VCC_BASELINE_MV = 3290.0f;  // 最近一次静态实测，不是实时监测值
// 暂用静态桥压；这不是 GPIO18 的带载电压。加热时须另测桥路 3V3 后更新。
constexpr float VCC_HEATING_MV = VCC_BASELINE_MV;
constexpr float R_REF_OHM = 10000.0f;
constexpr float NTC_R25_OHM = 10000.0f;
constexpr float NTC_BETA_K = 3380.0f;
constexpr float NTC_T25_K = 298.15f;
constexpr float ADC_VALID_MARGIN_MV = 20.0f;

struct Measurement {
  float averagedMv[CHANNEL_COUNT];
  float filteredMv[CHANNEL_COUNT];
  float calibratedMv[CHANNEL_COUNT];  // nihe 拟合后的电压，用于电阻/温度换算
  // bit0=ADC2-、bit1=ADC2+、bit2=ADC1-、bit3=ADC1+；1=输入超出拟合范围。
  uint8_t calibrationRangeMask;
  float resistanceOhm[CHANNEL_COUNT];
  float temperatureC[CHANNEL_COUNT];
  float pairDeltaC[2];  // [0]=ADC1+ - ADC1-；[1]=ADC2+ - ADC2-
};

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

Adafruit_SHT4x sht4;

// ADS1115 与 OLED/SHT45 共用 Wire（地址 0x48）。begin() 不重配引脚：
// 框架的 Wire.begin() 在总线已初始化时直接返回，所以必须先 Wire.begin(...)。
Adafruit_ADS1115 ads(ADS1015_ADDRESS);

// SHT45 参考温度（与 OLED 共用 I2C，地址 0x44，用于 NTC 定标）
float shtTemperatureC = NAN;
bool shtHasData = false;
uint32_t lastShtReadMs = 0;

enum State : uint8_t {
  ST_IDLE,
  ST_BASELINE,
  ST_HEATING
};

State state = ST_IDLE;
uint32_t stageStartMs = 0;
uint32_t nextSampleUs = 0;
uint32_t lastOledUpdateMs = 0;
int lastBaselineShownSec = -1;

uint64_t sampleSum[CHANNEL_COUNT] = {0};
uint8_t sampleCount = 0;
float emaMv[CHANNEL_COUNT] = {0.0f};
bool emaInitialized = false;

double baselinePairSum[2] = {0.0, 0.0};
uint32_t baselinePointCount = 0;
float baselinePairC[2] = {0.0f, 0.0f};

// 待机监测的显示快照
Measurement monitorMeasurement;
bool monitorHasData = false;
bool monitorEnabled = true;  // 故障锁存后置 false，保证 FAULT 画面不被覆盖
uint32_t lastMonitorOledMs = 0;

void clearSampleAccumulator() {
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    sampleSum[i] = 0;
  }
  sampleCount = 0;
}

void resetSampling(bool resetEma) {
  clearSampleAccumulator();
  if (resetEma) {
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
      emaMv[i] = 0.0f;
    }
    emaInitialized = false;
  }
}

// 按当前阶段切换 ADS1115 数据率。基线求低噪声，加热求带宽抓瞬态。
// 只改成员变量，下次 readADC_*() 重写 Config 时生效。
void applyAdcStageConfig() {
  if (!USE_ADS1115) {
    return;
  }
  ads.setDataRate(state == ST_HEATING ? ADS_DR_HEATING : ADS_DR_BASELINE);
}

// 返回该通道一次中值滤波后的电压（mV）。两条后端路径的语义一致：
// 先丢弃一次读数（通道切换后让输入网络稳定），再取中值。
// ADS1115 路径不转 uint32：读到的可能是 NAN（负数码 = 总线故障）。
float readMedianMilliVolts(uint8_t channel) {
  float samples[MEDIAN_SAMPLE_COUNT_MAX];
  uint8_t count;

  if (USE_ADS1115) {
    count = MEDIAN_SAMPLE_COUNT_ADS;
    // 单次模式每次读取都会重写 MUX，等效于切换通道。
    (void)ads.readADC_SingleEndedMv(channel);
    for (uint8_t i = 0; i < count; ++i) {
      samples[i] = ads.readADC_SingleEndedMv(channel);
    }
  } else {
    const uint8_t pin = ADC_PINS[channel];
    count = MEDIAN_SAMPLE_COUNT;
    // ESP32-S3 ADC 多路切换后先做一次废弃读取，让采样保持电容稳定。
    (void)analogReadMilliVolts(pin);
    for (uint8_t i = 0; i < count; ++i) {
      samples[i] = static_cast<float>(analogReadMilliVolts(pin));
    }
  }

  // 最多 9 个元素，插入排序简单且无动态内存。
  // NAN 的比较恒为 false，会停在原位；半数以上无效时中值即为 NAN，
  // 由 validateMeasurement 拦下。
  for (uint8_t i = 1; i < count; ++i) {
    const float value = samples[i];
    int8_t j = static_cast<int8_t>(i) - 1;
    while (j >= 0 && samples[j] > value) {
      samples[j + 1] = samples[j];
      --j;
    }
    samples[j + 1] = value;
  }

  return samples[count / 2];
}

void accumulateAdcPoint() {
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    const float mv = readMedianMilliVolts(i);
    // ESP32 路径不会产生 NAN，但浮点转整数遇到 NAN 是未定义行为，仍做保护。
    sampleSum[i] += isfinite(mv) ? static_cast<uint64_t>(mv) : 0ULL;
  }
  ++sampleCount;
}

float voltageToResistance(float mv, float vccMv, bool plusSide) {
  if (!isfinite(mv) || !isfinite(vccMv) ||
      mv <= ADC_VALID_MARGIN_MV ||
      mv >= (vccMv - ADC_VALID_MARGIN_MV)) {
    return NAN;
  }

  if (plusSide) {
    // VCC--NTC--ADC+--Rref--GND
    return R_REF_OHM * (vccMv - mv) / mv;
  }

  // VCC--Rref--ADC---NTC--GND
  return R_REF_OHM * mv / (vccMv - mv);
}

float resistanceToTemperature(float resistanceOhm) {
  if (!isfinite(resistanceOhm) || resistanceOhm <= 0.0f) {
    return NAN;
  }

  const float inverseKelvin =
      (1.0f / NTC_T25_K) +
      logf(resistanceOhm / NTC_R25_OHM) / NTC_BETA_K;

  if (!isfinite(inverseKelvin) || inverseKelvin <= 0.0f) {
    return NAN;
  }

  return (1.0f / inverseKelvin) - 273.15f;
}

// rawMv 是各通道已完成中值/平均、尚未滤波的电压。
// 两条后端路径都汇聚到这里，后续 EMA、拟合、阻值/温度换算完全共用。
bool makeMeasurement(const float rawMv[CHANNEL_COUNT],
                     float vccMv,
                     Measurement &result) {
  result.calibrationRangeMask = 0;
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    const float raw = rawMv[i];
    result.averagedMv[i] = raw;

    if (!isfinite(raw)) {
      // 无效读数直接透传，不进入 EMA：否则 NAN 会永久污染滤波器状态。
      // 下面 validateMeasurement 会在这一路上立即停机。
      result.filteredMv[i] = raw;
      result.calibratedMv[i] = raw;
      result.resistanceOhm[i] = NAN;
      result.temperatureC[i] = NAN;
      continue;
    }

    if (emaInitialized) {
      emaMv[i] =
          EMA_ALPHA * result.averagedMv[i] +
          (1.0f - EMA_ALPHA) * emaMv[i];
    } else {
      emaMv[i] = result.averagedMv[i];
    }

    result.filteredMv[i] = emaMv[i];

    if (USE_NIHE) {
      result.calibratedMv[i] =
          nihe::correctMillivolts(i, result.filteredMv[i]);
      if (!nihe::isInFitRange(i, result.filteredMv[i])) {
        result.calibrationRangeMask |= static_cast<uint8_t>(1U << i);
      }
    } else {
      // ADS1115 自带带隙基准，不随桥压跌落，线性度也够，暂不做电压拟合。
      result.calibratedMv[i] = result.filteredMv[i];
    }

    result.resistanceOhm[i] =
        voltageToResistance(result.calibratedMv[i], vccMv, CHANNEL_IS_PLUS[i]);
    result.temperatureC[i] =
        resistanceToTemperature(result.resistanceOhm[i]);
  }

  emaInitialized = true;

  // Pair1 使用 ADC1 两路，Pair2 使用 ADC2 两路。
  result.pairDeltaC[0] =
      result.temperatureC[CH_ADC1_PLUS] -
      result.temperatureC[CH_ADC1_MINUS];
  result.pairDeltaC[1] =
      result.temperatureC[CH_ADC2_PLUS] -
      result.temperatureC[CH_ADC2_MINUS];

  return true;
}

// ---- SHT45 参考温度（与 OLED 共用 I2C，用于 NTC 定标）----
void readSht45() {
  sensors_event_t humidity, temp;
  if (sht4.getEvent(&humidity, &temp)) {
    shtTemperatureC = temp.temperature;
    shtHasData = true;
  } else {
    shtHasData = false;
  }
}

void showSht45Line() {
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 56);
  display.print("SHT45: ");
  if (shtHasData && isfinite(shtTemperatureC)) {
    display.print(shtTemperatureC, 1);
    display.print(" C");
  } else {
    display.print("-- C");
  }
}

void showMonitorDisplay(const Measurement &m, bool hasData) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  if (!hasData) {
    display.setCursor(0, 24);
    display.println("ADC monitor");
    display.setCursor(0, 40);
    display.println("sampling...");
    display.display();
    return;
  }

  static const char *const NAMES[CHANNEL_COUNT] =
      {"ADC2-", "ADC2+", "ADC1-", "ADC1+"};

  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    const uint8_t y = i * 12;
    display.setCursor(0, y);
    display.print(NAMES[i]);
    display.setCursor(38, y);
    display.print(m.calibratedMv[i], 1);
    display.print("mV");
    display.setCursor(90, y);
    display.print(m.temperatureC[i], 1);
    display.print("C");
  }

  display.setCursor(0, 48);
  if (USE_ADS1115) {
    display.print("ADS1115 ");
    display.print(ads.getDataRateSps());
    display.print("SPS");
  } else {
    display.print("ESP32 ADC");
  }
  // 拟合范围告警只在 nihe 生效时有意义：系数是按 ESP32-S3 ADC 标定的，
  // ADS1115 路径不套用，因此这里一并隐藏 CAL*。
  if (USE_NIHE && m.calibrationRangeMask) {
    display.print(" CAL*");
  }

  showSht45Line();

  display.display();
}

void maybeRefreshMonitorDisplay() {
  if (state != ST_IDLE || !monitorEnabled) {
    return;
  }
  const uint32_t nowMs = millis();
  if (nowMs - lastMonitorOledMs < MONITOR_OLED_MS) {
    return;
  }
  lastMonitorOledMs = nowMs;
  showMonitorDisplay(monitorMeasurement, monitorHasData);
}

void showBaselineDisplay(int remainingSec) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("Baseline:");
  display.setCursor(0, 20);
  display.println("Measuring NTC");
  display.setTextSize(2);
  display.setCursor(0, 40);
  display.print(remainingSec);
  display.print(" s");

  showSht45Line();

  display.display();
}

void printSignedTemperature(float value) {
  if (value >= 0.0f) {
    display.print('+');
  }
  display.print(value, 2);
}

void showHeatingDisplay(float correctedPair1,
                        float correctedPair2,
                        float elapsedSeconds) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);
  display.print("P1: ");
  printSignedTemperature(correctedPair1);
  display.println(" C");

  display.setCursor(0, 16);
  display.print("P2: ");
  printSignedTemperature(correctedPair2);
  display.println(" C");

  display.setCursor(0, 32);
  display.println("Heat: ON");

  display.setCursor(0, 48);
  display.print("Time: ");
  display.print(elapsedSeconds, 1);
  display.print(" s");

  showSht45Line();

  display.display();
}

void showFaultDisplay() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(0, 0);
  display.println("FAULT");
  display.setTextSize(1);
  display.setCursor(0, 28);
  display.println("Heater: OFF");
  display.setCursor(0, 44);
  display.println("Check ADC / NTC");
  display.display();
}

void stopWithFault(const char *reason, int channel = -1) {
  digitalWrite(HEATER_PIN, LOW);
  state = ST_IDLE;
  applyAdcStageConfig();
  resetSampling(false);

  // 锁存故障画面：待机监测不得在 2s 后把它刷掉。
  monitorEnabled = false;
  monitorHasData = false;

  if (channel >= 0) {
    Serial.printf("# FAULT: %s, channel=%d; GPIO18 LOW\n",
                  reason, channel);
  } else {
    Serial.printf("# FAULT: %s; GPIO18 LOW\n", reason);
  }

  showFaultDisplay();
}

bool validateMeasurement(const Measurement &measurement,
                         float vccMv) {
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    const float mv = measurement.filteredMv[i];

    if (!isfinite(mv) ||
        mv <= ADC_VALID_MARGIN_MV ||
        mv >= (vccMv - ADC_VALID_MARGIN_MV)) {
      stopWithFault("ADC voltage outside valid range", i);
      return false;
    }

    // 原电压与校正电压都检查，防止 +offset 把接近 0V 的故障伪装成正常值。
    const float calibratedMv = measurement.calibratedMv[i];
    if (!isfinite(calibratedMv) || calibratedMv <= ADC_VALID_MARGIN_MV ||
        calibratedMv >= (vccMv - ADC_VALID_MARGIN_MV)) {
      stopWithFault("Corrected ADC voltage outside valid range", i);
      return false;
    }

    if (!isfinite(measurement.resistanceOhm[i]) ||
        !isfinite(measurement.temperatureC[i])) {
      stopWithFault("NTC conversion invalid", i);
      return false;
    }
  }

  return true;
}

void printCsvValue(float value, uint8_t digits) {
  Serial.print(',');
  Serial.print(value, digits);
}

void printHeatingCsv(const Measurement &measurement, float elapsedSeconds) {
  Serial.print(elapsedSeconds, 3);

  // 基线均值在加热期间是常量，逐行带上就不必再去翻 # baseline 注释行。
  printCsvValue(baselinePairC[0], 3);
  printCsvValue(baselinePairC[1], 3);

  // 四路温度由 calibratedMv 换算；顺序同 ADC_PINS：ADC2-、ADC2+、ADC1-、ADC1+。
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    printCsvValue(measurement.temperatureC[i], 3);
  }

  printCsvValue(measurement.pairDeltaC[0], 3);
  printCsvValue(measurement.pairDeltaC[1], 3);
  Serial.println();
}

void printCsvHeader() {
  // pair1 取 ADC1 两路、pair2 取 ADC2 两路，均为温度相减而非电压差分。
  Serial.println(
      "# time_s,pair1_base_c,pair2_base_c,"
      "adc2_minus_c,adc2_plus_c,adc1_minus_c,adc1_plus_c,"
      "pair1_delta_c,pair2_delta_c");
}

void startBaseline() {
  digitalWrite(HEATER_PIN, LOW);

  state = ST_BASELINE;
  applyAdcStageConfig();
  stageStartMs = millis();
  nextSampleUs = micros() + SAMPLE_INTERVAL_US;
  lastBaselineShownSec = -1;
  lastOledUpdateMs = 0;
  monitorEnabled = true;  // 允许下一次进入待机时恢复实时监测

  baselinePairSum[0] = 0.0;
  baselinePairSum[1] = 0.0;
  baselinePointCount = 0;
  baselinePairC[0] = 0.0f;
  baselinePairC[1] = 0.0f;
  resetSampling(true);

  Serial.println("# Baseline started: heater OFF, sampling for 5s");
  showBaselineDisplay(5);
}

bool processBaselineMeasurement(const Measurement &measurement) {
  if (!validateMeasurement(measurement, VCC_BASELINE_MV)) {
    return false;
  }

  baselinePairSum[0] += measurement.pairDeltaC[0];
  baselinePairSum[1] += measurement.pairDeltaC[1];
  ++baselinePointCount;

  baselinePairC[0] =
      static_cast<float>(baselinePairSum[0] / baselinePointCount);
  baselinePairC[1] =
      static_cast<float>(baselinePairSum[1] / baselinePointCount);
  return true;
}

void finishBaseline() {
  if (baselinePointCount == 0) {
    stopWithFault("No valid baseline samples");
    return;
  }

  Serial.printf(
      "# baseline: points=%lu,pair1_delta_c=%.3f,pair2_delta_c=%.3f\n",
      static_cast<unsigned long>(baselinePointCount),
      baselinePairC[0],
      baselinePairC[1]);

  // 保留原有阶段切换时清空 EMA 的行为；这不是电源阶跃补偿。
  resetSampling(true);

  state = ST_HEATING;
  applyAdcStageConfig();
  stageStartMs = millis();
  nextSampleUs = micros() + SAMPLE_INTERVAL_US;
  lastOledUpdateMs = 0;

  digitalWrite(HEATER_PIN, HIGH);
  Serial.println("# Heating started: GPIO18 HIGH for 10s");
  printCsvHeader();
}

void finishHeating() {
  digitalWrite(HEATER_PIN, LOW);
  state = ST_IDLE;
  applyAdcStageConfig();
  resetSampling(true);
  monitorHasData = false;
  lastMonitorOledMs = millis();
  nextSampleUs = micros() + SAMPLE_INTERVAL_US;
  Serial.println("# Heating finished: GPIO18 LOW");
  showMonitorDisplay(monitorMeasurement, false);
}

bool processHeatingMeasurement(const Measurement &measurement) {
  if (!validateMeasurement(measurement, VCC_HEATING_MV)) {
    return false;
  }

  const float correctedPair1 =
      measurement.pairDeltaC[0] - baselinePairC[0];
  const float correctedPair2 =
      measurement.pairDeltaC[1] - baselinePairC[1];
  const float elapsedSeconds =
      static_cast<float>(millis() - stageStartMs) / 1000.0f;

  printHeatingCsv(measurement, elapsedSeconds);

  const uint32_t nowMs = millis();
  if (lastOledUpdateMs == 0 ||
      nowMs - lastOledUpdateMs >= OLED_REFRESH_MS) {
    lastOledUpdateMs = nowMs;
    showHeatingDisplay(correctedPair1,
                       correctedPair2,
                       elapsedSeconds);
  }

  return true;
}

// 两条采样路径汇合点：做测量并按当前状态分发。返回 false 表示校验失败，
// 调用方应立即退出 loop()（stopWithFault 已把加热器关掉并锁存故障画面）。
bool publishMeasurement(const float rawMv[CHANNEL_COUNT]) {
  Measurement measurement;
  const float stageVccMv =
      state == ST_BASELINE ? VCC_BASELINE_MV : VCC_HEATING_MV;

  if (!makeMeasurement(rawMv, stageVccMv, measurement)) {
    return false;
  }

  if (state == ST_IDLE) {
    monitorMeasurement = measurement;
    monitorHasData = true;
  } else if (state == ST_BASELINE) {
    if (!processBaselineMeasurement(measurement)) {
      return false;
    }
  } else if (state == ST_HEATING) {
    if (!processHeatingMeasurement(measurement)) {
      return false;
    }
  }

  return true;
}

void setup() {
  // 必须第一时间关闭加热器。
  pinMode(HEATER_PIN, OUTPUT);
  digitalWrite(HEATER_PIN, LOW);

  Serial.begin(115200);
  Serial.println("# Bridge VCC assumes 3290mV; heating VCC requires measurement");
  Serial.println("# CSV 9 cols: time,baseline[2],temp[4],delta[2]");
  if (USE_ADS1115) {
    Serial.printf("# ADC backend: ADS1115 @0x%02X, channel order A0..A3 = "
                  "ADC2-,ADC2+,ADC1-,ADC1+\n",
                  ADS1015_ADDRESS);
    Serial.println("# ADS1115 uses its internal reference; bridge VCC sag is not "
                   "ratiometric, unlike the ESP32 ADC");
  } else {
    Serial.println("# ADC backend: ESP32-S3 ADC (GPIO 2,1,7,6)");
  }
  if (USE_NIHE) {
    Serial.println("# nihe voltage fit 2026-09-13 ACTIVE; ADC2+ is COARSE");
    Serial.println("# OLED CAL*=extrapolation");
  } else {
    Serial.println("# nihe voltage fit BYPASSED (fit is for the ESP32-S3 ADC)");
  }

  if (!USE_ADS1115) {
    analogReadResolution(12);
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
      analogSetPinAttenuation(ADC_PINS[i], ADC_11db);
    }
  }

  // ADS1115 的 begin() 只调 Wire.begin()，不重配引脚；总线必须先起好。
  Wire.begin(OLED_SDA, OLED_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("# FAULT: OLED initialization failed; heater remains OFF");
    while (true) {
      digitalWrite(HEATER_PIN, LOW);
      delay(100);
    }
  }

  if (sht4.begin(&Wire)) {
    Serial.println("# SHT45 ready (shared I2C with OLED)");
  } else {
    Serial.println("# WARNING: SHT45 not found; reference temp will show '--'");
  }

  if (USE_ADS1115) {
    ads.begin();
    ads.setGain(ADS_GAIN);
    // 存在性检测必须排在任何会写 Config 的操作之前：它比对的是上电默认值
    // 0x8583。setGain/setDataRate 只改成员变量，不碰总线，所以顺序是安全的。
    const bool adsPresent = ads.checkPresent();
    ads.setDataRate(ADS_DR_BASELINE);
    Serial.printf("# ADS1115 %s: PGA=+/-%.3fV, LSB=%.1fuV, baseline %uSPS, "
                  "heating %uSPS\n",
                  adsPresent ? "ready" : "NOT DETECTED (config != 0x8583)",
                  ads.getFullScaleMv() / 1000.0f,
                  ads.getFullScaleMv() / 32767.0f,
                  ADS_DR_BASELINE_SPS,
                  ADS_DR_HEATING_SPS);
    if (!adsPresent) {
      Serial.println("# WARNING: check VCC=3.3V, ADDR=GND, SDA=GPIO5, SCL=GPIO4.");
      Serial.println("# This compares Config against the power-on default, so it "
                     "also fails after a reset without a power cycle.");
    }
  }

  lastMonitorOledMs = millis();
  nextSampleUs = micros() + SAMPLE_INTERVAL_US;
  Serial.println("# Ready: live ADC monitor; send 'H' for 5s baseline + 10s heating");
  showMonitorDisplay(monitorMeasurement, false);
}

void loop() {
  while (Serial.available()) {
    const char command = static_cast<char>(Serial.read());
    if ((command == 'H' || command == 'h') && state == ST_IDLE) {
      startBaseline();
    }
  }

  const uint32_t nowMs = millis();

  if (nowMs - lastShtReadMs >= SHT_READ_MS) {
    lastShtReadMs = nowMs;
    readSht45();
  }

  if (state == ST_BASELINE) {
    const uint32_t elapsedMs = nowMs - stageStartMs;
    const uint32_t remainingSec =
        elapsedMs >= BASELINE_MS
            ? 0
            : (BASELINE_MS - elapsedMs + 999UL) / 1000UL;

    if (static_cast<int>(remainingSec) != lastBaselineShownSec) {
      lastBaselineShownSec = static_cast<int>(remainingSec);
      showBaselineDisplay(lastBaselineShownSec);
    }
  } else if (state == ST_HEATING &&
             nowMs - stageStartMs >= HEAT_DURATION_MS) {
    finishHeating();
    return;
  }

  // 监视画面刷新自限速到 2s，且只在待机状态生效，放这里是安全的。
  // 必须放在采样节流之外：ADS1115 一轮四通道中值约 300ms，比 200ms 的采样
  // 周期还长，采样会一直处于"已落后"状态，下面那个等待分支永远不执行，
  // 放进去就等于永远不刷新 OLED。
  maybeRefreshMonitorDisplay();

  const uint32_t nowUs = micros();
  if (static_cast<int32_t>(nowUs - nextSampleUs) < 0) {
    return;
  }

  nextSampleUs += SAMPLE_INTERVAL_US;
  if (static_cast<int32_t>(nextSampleUs - micros()) < 0) {
    // 采样或 OLED 刷新造成落后时跳到下一个未来采样点，不突发补采。
    // 基线阶段 128SPS 下每轮四通道中值约 360ms > 200ms 周期，会稳定落在
    // 这一支，表现为约 2.7Hz；基线不打印 CSV，只累积平均值，不影响结果。
    nextSampleUs = micros() + SAMPLE_INTERVAL_US;
  }

  if (USE_ADS1115) {
    // ADS1115 是被动轮询的：每个输出周期直接做一整轮四通道中值。
    float rawMv[CHANNEL_COUNT];
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
      rawMv[i] = readMedianMilliVolts(i);
    }
    if (!publishMeasurement(rawMv)) {
      return;
    }
  } else {
    accumulateAdcPoint();

    if (sampleCount >= ADC_SAMPLES_PER_OUTPUT) {
      float rawMv[CHANNEL_COUNT];
      for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        rawMv[i] = static_cast<float>(sampleSum[i]) /
                   static_cast<float>(sampleCount);
      }
      clearSampleAccumulator();

      if (!publishMeasurement(rawMv)) {
        return;
      }
    }
  }

  if (state == ST_BASELINE &&
      millis() - stageStartMs >= BASELINE_MS) {
    finishBaseline();
  } else if (state == ST_HEATING &&
             millis() - stageStartMs >= HEAT_DURATION_MS) {
    finishHeating();
  }
}
