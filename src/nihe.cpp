/*
 * nihe.cpp — ESP32-S3 四路 ADC 初步电压拟合（2026-09-13）
 *
 * 一、目标与边界
 *   用万用表节点电压 y 校正 ADC 毫伏读数 x：y_hat = a*x + b。
 *   x 是 analogReadMilliVolts 经原有中值/平均/EMA 后的电压，不是原始码值。
 *   所有电压单位均为 mV；例如 1.410 V 必须写成 1410 mV。
 *   这不是 NTC 的 R25/B 标定，不改变四只 NTC 的配对或温差定义。
 *   只使用用户最新一批、桥压约 3.29 V 的四组对照，不混入之前 3.28 V
 *   批次；本批保留全部 16 个点，不以“偏差大”为由删除 ADC2+ 记录。
 *
 * 二、原始对照（每格 x/y = ADC/万用表，温度仅作实验标签）
 *   温度标签    ADC2-/GPIO2  ADC2+/GPIO1  ADC1-/GPIO7  ADC1+/GPIO6
 *      30 C      1410/1434    1845/1860    1423/1446    1832/1849
 *      32 C      1348/1365    1879/1918    1359/1382    1895/1909
 *      35 C      1290/1318    1940/1981    1292/1316    1966/1983
 *      40 C      1159/1181    2086/2111    1160/1182    2096/2117
 *
 * 三、拟合过程与模型选择
 *   固定偏移模型：a=1，b=mean(y-x)，是最小化平方误差的常数补偿。
 *   ADC2-：b=(24+17+28+22)/4 = 22.75 mV。
 *   ADC2+：b=(15+39+41+25)/4 = 30.00 mV（用户授权的粗略补偿）。
 *   ADC1-：b=(23+23+24+22)/4 = 23.00 mV。
 *   ADC2-/ADC1- 的额外斜率参数对本批改善很小，先采用简单固定偏移。
 *   ADC2+ 四点变化不规律，线性模型同样不佳，不能据四点上高阶多项式。
 *
 *   ADC1+ 使用最小二乘直线：
 *     x_bar = 1947.25，y_bar = 1964.50；
 *     Sxx = sum((x-x_bar)^2) = 38490.75；
 *     Sxy = sum((x-x_bar)*(y-y_bar)) = 39242.50；
 *     a = Sxy/Sxx = 1.0195306664588246；
 *     b = y_bar-a*x_bar = -20.781090261946247 mV。
 *   浮点常量保留较多位是避免计算舍入，不代表具备相应的测量准确度。
 *
 * 四、原始数据上的残差（校正后减万用表，仍不等于独立验证准确度）
 *   ADC2-：[-1.25, +5.75, -5.25, +0.75] mV；RMSE=3.961，max=5.750。
 *   ADC2+：[+15, -9, -11, +5] mV；RMSE=10.630，max=15.000。
 *   ADC1-：[0, 0, -1, +1] mV；RMSE=0.707，max=1.000。
 *   ADC1+：[-2.001, +2.230, +0.616, -0.845] mV；RMSE=1.586，max=2.230。
 *   ADC2+ 仍可能残留数十分之一摄氏度量级的误差，不能宣称达到 0.1 C。
 *
 * 五、接入位置
 *   ADC -> 原中值/平均/EMA -> 本模块（仅一次）-> 分压公式 -> NTC 温度。
 *   main.cpp 保留 averagedMv/filteredMv（未做本拟合的读数），另外记录
 *   calibratedMv；温度和电阻由 calibratedMv 计算，OLED 显示 CAL 电压。
 *   不再叠加旧的 0.990661*x+28.987 公共拟合，否则会重复校正。
 *   桥路真实供电（目前约 3290 mV）只进入电压->电阻公式，不能另外对
 *   ADC 毫伏读数乘 3280/3290、3290/3300 或类似比例。
 *
 * 六、适用范围与后续验证
 *   每路仅在表中 x 的最小/最大值之间有此次拟合数据，范围外只是外推。
 *   isInFitRange 返回 false 时，主程序在 CSV 位掩码及 OLED 星号中提示；
 *   不把值钳位到边界，否则会人为制造温度平台。ADC2+ 即使在范围内也
 *   始终只是粗略补偿。范围内标志不是精度合格标志。
 *   后续应在未用于拟合的多个稳定电压点，用同一参考地、相同采样配置、
 *   相近时间的 ADC 与万用表平均值复核，重点复测 ADC2+ 的 1.85~2.0 V。
 *   目前未证明误差全来自 ADC 芯片，也未校正电源漂移、NTC 自热或 R25。
 *   本文件不定义 setup()/loop()，由 PlatformIO 与 main.cpp 分别编译链接；
 *   main.cpp 只 include nihe.h，不能 include nihe.cpp。
 */

#include "nihe.h"
#include <math.h>

namespace nihe {
// 顺序与 main.cpp 的 ADC_PINS={2,1,7,6} 保持一致。
//                  a            b(mV)          x_min(mV) x_max(mV)
const Calibration kCalibration[kChannelCount] = {
    {1.000000000f,   22.750000000f, 1159.0f, 1410.0f},  // ADC2-：固定偏移
    {1.000000000f,   30.000000000f, 1845.0f, 2086.0f},  // ADC2+：粗略补偿
    {1.000000000f,   23.000000000f, 1160.0f, 1423.0f},  // ADC1-：固定偏移
    {1.019530666f,  -20.781090262f, 1832.0f, 2096.0f}   // ADC1+：线性拟合
};

float correctMillivolts(uint8_t channel, float inputMv) {
  if (channel >= kChannelCount || !isfinite(inputMv) || inputMv < 0.0f) {
    return NAN;
  }
  const Calibration &c = kCalibration[channel];
  return c.gain * inputMv + c.offsetMv;
}

bool isInFitRange(uint8_t channel, float inputMv) {
  if (channel >= kChannelCount || !isfinite(inputMv) || inputMv < 0.0f) {
    return false;
  }
  const Calibration &c = kCalibration[channel];
  return inputMv >= c.minInputMv && inputMv <= c.maxInputMv;
}
}  // namespace nihe
