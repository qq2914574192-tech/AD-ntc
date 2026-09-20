#pragma once

#include <stdint.h>

// 初步电压拟合接口：仅校正 analogReadMilliVolts 的毫伏结果，不校准 NTC。
// 通道顺序必须为 ADC2-/GPIO2、ADC2+/GPIO1、ADC1-/GPIO7、ADC1+/GPIO6。
namespace nihe {
constexpr uint8_t kChannelCount = 4;

struct Calibration {
  float gain;
  float offsetMv;
  float minInputMv;
  float maxInputMv;
};

extern const Calibration kCalibration[kChannelCount];

// 范围外仍线性外推（不得误称已验证），调用方必须记录 isInFitRange。
// 无效通道、非有限值或负电压返回 NAN；本函数不作钳位、不负责硬件保护。
float correctMillivolts(uint8_t channel, float inputMv);
bool isInFitRange(uint8_t channel, float inputMv);
}  // namespace nihe
