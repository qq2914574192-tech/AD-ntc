"""Coefficient/data regression + integration checks; not on-device ADC accuracy tests.

Run with: python tests/test_nihe.py
No third-party dependencies. Firmware compilation is checked separately by PlatformIO.
"""
import math
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]
ADC = ((1410, 1845, 1423, 1832), (1348, 1879, 1359, 1895),
       (1290, 1940, 1292, 1966), (1159, 2086, 1160, 2096))
DMM = ((1434, 1860, 1446, 1849), (1365, 1918, 1382, 1909),
       (1318, 1981, 1316, 1983), (1181, 2111, 1182, 2117))


class NiheRegression(unittest.TestCase):
    def setUp(self):
        self.source = (ROOT / 'src/nihe.cpp').read_text(encoding='utf-8')
        self.main = (ROOT / 'src/main.cpp').read_text(encoding='utf-8')
        block = self.source.split('const Calibration kCalibration', 1)[1]
        block = block.split('};', 1)[0]
        self.coeff = [tuple(map(float, row)) for row in re.findall(
            r'\{\s*([\d.-]+)f,\s*([\d.-]+)f,\s*([\d.-]+)f,\s*([\d.-]+)f\s*\}', block)]
        self.assertEqual(len(self.coeff), 4)

    def test_coefficients_follow_selected_models(self):
        for ch in range(3):
            a, b, _, _ = self.coeff[ch]
            self.assertEqual(a, 1)
            self.assertAlmostEqual(b, sum(y[ch]-x[ch] for x, y in zip(ADC, DMM))/4)
        x = [r[3] for r in ADC]
        y = [r[3] for r in DMM]
        mx, my = sum(x)/4, sum(y)/4
        slope = sum((u-mx)*(v-my) for u, v in zip(x, y))/sum((u-mx)**2 for u in x)
        self.assertAlmostEqual(self.coeff[3][0], slope, places=7)
        self.assertAlmostEqual(self.coeff[3][1], my-slope*mx, places=5)

    def test_all_16_points_and_residuals(self):
        expected_rmse = (3.960744879, 10.630145813, 0.707106781, 1.586491529)
        expected_max = (5.75, 15, 1, 2.229522678)
        for ch, (a, b, lo, hi) in enumerate(self.coeff):
            residual = [a*x[ch]+b-y[ch] for x, y in zip(ADC, DMM)]
            self.assertAlmostEqual(math.sqrt(sum(e*e for e in residual)/4), expected_rmse[ch], places=4)
            self.assertAlmostEqual(max(map(abs, residual)), expected_max[ch], places=4)
            self.assertEqual(lo, min(row[ch] for row in ADC))
            self.assertEqual(hi, max(row[ch] for row in ADC))

    def test_pipeline_uses_correction_once_and_preserves_original(self):
        self.assertEqual(self.main.count('nihe::correctMillivolts(i, result.filteredMv[i])'), 1)
        self.assertIn('result.filteredMv[i] = emaMv[i];', self.main)
        self.assertIn('voltageToResistance(result.calibratedMv[i], vccMv, CHANNEL_IS_PLUS[i])', self.main)
        self.assertIn('display.print(m.calibratedMv[i], 1);', self.main)
        self.assertIn('printCsvValue(measurement.temperatureC[i], 3);', self.main)
        # 越界告警不再进 CSV，但仍驱动 OLED 的 CAL* 提示和内部换算。
        self.assertIn('m.calibrationRangeMask', self.main)
        self.assertIn('result.calibrationRangeMask', self.main)
        self.assertIn('nihe::correctMillivolts', self.main)

    def test_fault_and_range_guards_present(self):
        self.assertIn('!isfinite(inputMv) || inputMv < 0.0f', self.source)
        self.assertIn('inputMv >= c.minInputMv && inputMv <= c.maxInputMv', self.source)
        self.assertIn('return NAN;', self.source)
        self.assertIn('Corrected ADC voltage outside valid range', self.main)
        self.assertIn('ADC voltage outside valid range', self.main)

    def test_csv_columns_and_no_duplicate_entry_points(self):
        header = self.main.split('void printCsvHeader()', 1)[1].split('void startBaseline()', 1)[0]
        fields = ''.join(re.findall(r'"([^"\n]*)"', header)).removeprefix('# ').split(',')
        self.assertEqual(fields, ['time_s', 'pair1_base_c', 'pair2_base_c',
                                  'adc2_minus_c', 'adc2_plus_c',
                                  'adc1_minus_c', 'adc1_plus_c',
                                  'pair1_delta_c', 'pair2_delta_c'])
        row = self.main.split('void printHeatingCsv', 1)[1].split('void printCsvHeader', 1)[0]
        for emitted in ('printCsvValue(baselinePairC[0], 3);',
                        'printCsvValue(baselinePairC[1], 3);',
                        'printCsvValue(measurement.temperatureC[i], 3);',
                        'printCsvValue(measurement.pairDeltaC[0], 3);',
                        'printCsvValue(measurement.pairDeltaC[1], 3);'):
            self.assertIn(emitted, row)
        # 原始/中间量只保留在内部换算与校验中，不再落到串口。
        for dropped in ('printCsvValue(measurement.averagedMv',
                        'printCsvValue(measurement.filteredMv',
                        'printCsvValue(measurement.resistanceOhm',
                        'printCsvValue(measurement.calibratedMv',
                        'measurement.calibrationRangeMask'):
            self.assertNotIn(dropped, row)
        self.assertNotRegex(self.source, r'void\s+(setup|loop)\s*\(')


class Ads1115Driver(unittest.TestCase):
    """驱动接口与 ADS1115 手册的一致性检查；不是上板精度测试。"""

    # 手册 Table 9：DR[2:0] = 000..111 依次对应这些速率
    DR_TABLE = (8, 16, 32, 64, 128, 250, 475, 860)
    # 手册 Table 3：PGA 档位对应的满量程（mV）
    PGA_TABLE = (('GAIN_TWOTHIRDS', '6144.0'), ('GAIN_ONE', '4096.0'),
                 ('GAIN_TWO', '2048.0'), ('GAIN_FOUR', '1024.0'),
                 ('GAIN_EIGHT', '512.0'), ('GAIN_SIXTEEN', '256.0'))

    def setUp(self):
        self.header = (ROOT / 'src/Adafruit_ADS1015.h').read_text(encoding='utf-8')
        self.driver = (ROOT / 'src/Adafruit_ADS1015.cpp').read_text(encoding='utf-8')

    def test_data_rate_constants_match_datasheet_table_9(self):
        # DR[2:0] 位于 Config 寄存器 bits 7:5，因此 8 档依次是 0x0000, 0x0020, ...
        # 0x00E0。原驱动的常量名是 ADS1015 的，值却落在同一个位域上，只有 7 档。
        for index, sps in enumerate(self.DR_TABLE):
            match = re.search(
                r'#define\s+ADS1115_REG_CONFIG_DR_%dSPS\s+\(0x([0-9A-Fa-f]{4})\)' % sps,
                self.header)
            self.assertIsNotNone(match, 'ADS1115_REG_CONFIG_DR_%dSPS missing' % sps)
            self.assertEqual(int(match.group(1), 16), index * 0x20,
                             'DR_{}SPS must encode DR[2:0]={:03b}'.format(sps, index))
        # 860SPS 是 ADS1115 独有档位，ADS1015 的常量表里不存在
        self.assertNotIn('ADS1015_REG_CONFIG_DR_860SPS', self.header)

    def test_driver_exposes_a_settable_data_rate(self):
        self.assertIn('uint16_t  m_dataRate;', self.header)
        self.assertIn('void      setDataRate(uint16_t dataRate);', self.header)
        self.assertIn('uint16_t  getDataRate(void);', self.header)
        self.assertIn('uint16_t  getDataRateSps(void);', self.header)
        self.assertIn('void Adafruit_ADS1015::setDataRate(uint16_t dataRate)',
                      self.driver)
        # 掩码到 bits 7:5，非法参数不能污染 MUX/PGA/MODE
        self.assertIn('m_dataRate = dataRate & ADS1015_REG_CONFIG_DR_MASK;',
                      self.driver)
        # 四个组装 Config 的位置都必须用可调档位，而不是写死的 ADS1015 常量
        self.assertEqual(self.driver.count('ADS1015_REG_CONFIG_DR_1600SPS'), 0)
        self.assertEqual(self.driver.count('m_dataRate                      |'), 4)

    def test_single_shot_reads_poll_instead_of_a_fixed_delay(self):
        self.assertIn('static bool conversionDone(uint8_t i2cAddress)', self.driver)
        self.assertIn('return (cfg & 0x8000) != 0;', self.driver)  # OS 位
        self.assertIn('static void waitForConversion(', self.driver)
        self.assertEqual(
            self.driver.count('waitForConversion(m_i2cAddress, m_dataRate);'), 3)
        # 写死的 15ms 必须消失：860SPS 的转换只要约 1.16ms，而 8SPS 需要 125ms，
        # 任何固定值总会在某一档上读到上一次的结果。
        self.assertNotIn('delay(m_conversionDelay);', self.driver)

    def test_presence_check_uses_the_documented_reset_default(self):
        self.assertIn('bool      checkPresent(void);', self.header)
        self.assertIn('bool Adafruit_ADS1015::checkPresent()', self.driver)
        self.assertIn('return cfg == 0x8583;', self.driver)

    def test_register_read_uses_its_argument_and_checks_the_bus(self):
        # 原实现忽略 reg 参数、且不检查 requestFrom 返回值：芯片不在位时静默
        # 返回 0xFFFF，看起来是一个合法的满量程读数。
        self.assertIn('static bool readRegister(uint8_t i2cAddress, uint8_t reg, '
                      'uint16_t &value)', self.driver)
        self.assertIn('i2cwrite((uint8_t)reg);', self.driver)
        self.assertIn('if (Wire.requestFrom(i2cAddress, (uint8_t)2) != 2) {',
                      self.driver)

    def test_single_ended_conversion_and_gain_table(self):
        self.assertIn('float     getFullScaleMv(void);', self.header)
        for gain, full_scale in self.PGA_TABLE:
            self.assertRegex(self.driver,
                             r'case %s:\s+return\s+%sf;' % (gain, full_scale))
        # 单端 0..+FS 映射到 0..32767
        self.assertIn('getFullScaleMv() / 32767.0f', self.driver)
        self.assertIn('float Adafruit_ADS1015::readADC_SingleEndedMv(uint8_t channel)',
                      self.driver)


class Ads1115Integration(unittest.TestCase):
    """main.cpp 侧的接线检查：通道顺序、PGA 选择、阶段档位、nihe 旁路。"""

    def setUp(self):
        self.main = (ROOT / 'src/main.cpp').read_text(encoding='utf-8')

    def test_channel_order_matches_a0_to_a3_wiring(self):
        self.assertIn('Adafruit_ADS1115 ads(ADS1015_ADDRESS);', self.main)
        # A0->ADC2-, A1->ADC2+, A2->ADC1-, A3->ADC1+。只有 ChannelIndex 的顺序
        # 与 AIN 号一致，readADC_SingleEnded(i) 才能直接吃通道号。
        channels = self.main.split('enum ChannelIndex : uint8_t {', 1)[1]
        channels = channels.split('};', 1)[0]
        order = ['CH_ADC2_MINUS', 'CH_ADC2_PLUS', 'CH_ADC1_MINUS', 'CH_ADC1_PLUS']
        positions = [channels.index(name) for name in order]
        self.assertEqual(positions, sorted(positions),
                         'ChannelIndex order must be A0..A3')
        self.assertIn('ads.readADC_SingleEndedMv(channel);', self.main)

    def test_gain_cannot_clip_the_bridge_nodes(self):
        # 桥路节点最高约 2096mV，GAIN_TWO(±2.048V) 会削顶
        self.assertIn('constexpr adsGain_t ADS_GAIN = GAIN_ONE;', self.main)
        self.assertIn('ads.setGain(ADS_GAIN);', self.main)

    def test_stage_data_rates_are_applied_on_every_transition(self):
        self.assertIn(
            'constexpr uint16_t ADS_DR_BASELINE = ADS1115_REG_CONFIG_DR_128SPS;',
            self.main)
        self.assertIn(
            'constexpr uint16_t ADS_DR_HEATING  = ADS1115_REG_CONFIG_DR_860SPS;',
            self.main)
        # 定义 1 处 + startBaseline/finishBaseline/finishHeating/stopWithFault 4 处
        self.assertEqual(self.main.count('applyAdcStageConfig();'), 4)

    def test_nihe_correction_is_gated_behind_a_switch(self):
        # nihe 系数是按 ESP32-S3 ADC 的非线性标定的，ADS1115 路径上必须能整体旁路
        self.assertIn('constexpr bool USE_NIHE = false;', self.main)
        self.assertIn('if (USE_NIHE) {', self.main)
        self.assertIn('result.calibratedMv[i] = result.filteredMv[i];', self.main)

    def test_backend_switch_keeps_both_paths_compilable(self):
        self.assertIn('constexpr bool USE_ADS1115 = true;', self.main)
        self.assertIn('analogReadMilliVolts(pin)', self.main)
        # 同一个 makeMeasurement 服务两条路径，滤波与换算不重复实现
        self.assertEqual(self.main.count('bool makeMeasurement('), 1)
        self.assertEqual(self.main.count('bool publishMeasurement('), 1)
        # 中值缓冲区必须容纳较长的那条路径（ADS1115 用 9 点）
        self.assertIn('MEDIAN_SAMPLE_COUNT_MAX', self.main)

    def test_monitor_refresh_is_not_trapped_in_the_sampling_wait_branch(self):
        # ADS1115 一轮四通道中值约 300ms，比 200ms 采样周期还长，采样永远处于
        # "已落后"状态，等待分支不执行。刷新若放在其中，OLED 会永远停在
        # setup() 画的 "ADC monitor / sampling..." 那一帧。
        loop = self.main.split('void loop() {', 1)[1]
        self.assertLess(loop.index('maybeRefreshMonitorDisplay();'),
                        loop.index('if (static_cast<int32_t>(nowUs - nextSampleUs) < 0) {'),
                        'monitor refresh must run outside the sampling throttle')


if __name__ == '__main__':
    unittest.main(verbosity=2)
