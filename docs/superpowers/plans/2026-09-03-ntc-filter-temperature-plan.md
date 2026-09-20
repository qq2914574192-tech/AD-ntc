# NTC Filtering and Temperature Conversion Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Upgrade the existing ESP32-S3 four-channel NTC program with robust filtering, resistance/temperature conversion, baseline-corrected pair temperature differences, OLED/CSV output, and heater safety cutoff.

**Architecture:** Keep the project in its existing single-file Arduino structure. Separate work inside `main.cpp` into sampling, filtering, conversion, display, state-machine, and safety functions, with one measurement structure carrying each 10 Hz result.

**Tech Stack:** PlatformIO, Arduino framework for ESP32-S3, Adafruit SSD1306/GFX, C++ floating-point math.

---

### Task 1: Define measurement constants and data model

**Files:**
- Modify: `src/main.cpp`

- [ ] **Step 1: Add fixed hardware and filter parameters**

```cpp
constexpr float VCC_BASELINE_MV = 3275.0f;
constexpr float VCC_HEATING_MV = 2956.0f;
constexpr float R_REF_OHM = 10000.0f;
constexpr float NTC_R25_OHM = 10000.0f;
constexpr float NTC_BETA_K = 3380.0f;
constexpr float EMA_ALPHA = 0.25f;
constexpr float MAX_SAFE_TEMP_C = 42.0f;
constexpr uint8_t MEDIAN_SAMPLE_COUNT = 5;
```

- [ ] **Step 2: Add a structure for each 10 Hz result**

```cpp
struct Measurement {
  float averagedMv[4];
  float filteredMv[4];
  float resistanceOhm[4];
  float temperatureC[4];
  float pairDeltaC[2];
};
```

### Task 2: Implement ADC filtering and NTC conversion

**Files:**
- Modify: `src/main.cpp`

- [ ] **Step 1: Add dummy-read and five-point median sampling**

```cpp
uint32_t readMedianMilliVolts(uint8_t pin) {
  (void)analogReadMilliVolts(pin);
  uint32_t samples[5];
  for (uint8_t i = 0; i < 5; ++i) samples[i] = analogReadMilliVolts(pin);
  for (uint8_t i = 1; i < 5; ++i) {
    uint32_t value = samples[i];
    int8_t j = i - 1;
    while (j >= 0 && samples[j] > value) {
      samples[j + 1] = samples[j];
      --j;
    }
    samples[j + 1] = value;
  }
  return samples[2];
}
```

- [ ] **Step 2: Convert bridge voltage to resistance using side-specific formulas**

```cpp
float voltageToResistance(float mv, float vccMv, bool plusSide) {
  if (!isfinite(mv) || mv <= 20.0f || mv >= vccMv - 20.0f) return NAN;
  return plusSide
      ? R_REF_OHM * (vccMv - mv) / mv
      : R_REF_OHM * mv / (vccMv - mv);
}
```

- [ ] **Step 3: Convert resistance with the NTC Beta equation**

```cpp
float resistanceToTemperature(float resistanceOhm) {
  if (!isfinite(resistanceOhm) || resistanceOhm <= 0.0f) return NAN;
  const float kelvin = 1.0f /
      ((1.0f / 298.15f) + logf(resistanceOhm / NTC_R25_OHM) / NTC_BETA_K);
  return kelvin - 273.15f;
}
```

### Task 3: Compute baseline and heating measurements

**Files:**
- Modify: `src/main.cpp`

- [ ] **Step 1: Average ten median-filtered points and apply EMA**

```cpp
for (uint8_t i = 0; i < 4; ++i) {
  result.averagedMv[i] = sampleSum[i] / ADC_SAMPLES_PER_OUT;
  filteredMv[i] = emaInitialized
      ? EMA_ALPHA * result.averagedMv[i] + (1.0f - EMA_ALPHA) * filteredMv[i]
      : result.averagedMv[i];
  result.filteredMv[i] = filteredMv[i];
}
emaInitialized = true;
```

- [ ] **Step 2: Compute each sensor and each physical pair**

```cpp
const bool plusSide[4] = {false, true, false, true};
for (uint8_t i = 0; i < 4; ++i) {
  result.resistanceOhm[i] = voltageToResistance(result.filteredMv[i], vccMv, plusSide[i]);
  result.temperatureC[i] = resistanceToTemperature(result.resistanceOhm[i]);
}
result.pairDeltaC[0] = result.temperatureC[3] - result.temperatureC[2];
result.pairDeltaC[1] = result.temperatureC[1] - result.temperatureC[0];
```

- [ ] **Step 3: Average pair deltas over the five-second baseline**

```cpp
baselinePairSum[0] += result.pairDeltaC[0];
baselinePairSum[1] += result.pairDeltaC[1];
++baselinePointCount;
baselinePairC[0] = baselinePairSum[0] / baselinePointCount;
baselinePairC[1] = baselinePairSum[1] / baselinePointCount;
```

### Task 4: Add output and heater safety

**Files:**
- Modify: `src/main.cpp`

- [ ] **Step 1: Reject invalid ADC/temperature results and temperatures at or above 42 C**

```cpp
for (uint8_t i = 0; i < 4; ++i) {
  if (!isfinite(m.temperatureC[i])) {
    stopWithFault("ADC voltage invalid");
    return false;
  }
  if (m.temperatureC[i] >= MAX_SAFE_TEMP_C) {
    stopWithFault("NTC reached 42C");
    return false;
  }
}
```

- [ ] **Step 2: Display corrected pair deltas and elapsed seconds**

```cpp
display.printf("P1:%+6.2f C\n", correctedPair1);
display.printf("P2:%+6.2f C\n", correctedPair2);
display.println("Heat: ON");
display.printf("Time: %.1f s", elapsedSeconds);
```

- [ ] **Step 3: Print the complete CSV row**

```cpp
Serial.printf("%.3f,%.0f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,"
              "%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,"
              "%.3f,%.3f,%.3f,%.3f\n",
              elapsedSeconds, VCC_HEATING_MV,
              m.averagedMv[0], m.averagedMv[1], m.averagedMv[2], m.averagedMv[3],
              m.filteredMv[0], m.filteredMv[1], m.filteredMv[2], m.filteredMv[3],
              m.resistanceOhm[0], m.resistanceOhm[1], m.resistanceOhm[2], m.resistanceOhm[3],
              m.temperatureC[0], m.temperatureC[1], m.temperatureC[2], m.temperatureC[3],
              m.pairDeltaC[0], m.pairDeltaC[1], correctedPair1, correctedPair2);
```

### Task 5: Integrate with the existing state machine and documentation

**Files:**
- Modify: `src/main.cpp`

- [ ] **Step 1: Keep the existing H-triggered state sequence**

```cpp
if ((c == 'H' || c == 'h') && state == ST_IDLE) startBaseline();
```

- [ ] **Step 2: Reset sample/filter state at baseline start and heating transition**

```cpp
resetSampling(true);
state = ST_BASELINE;
// after baseline:
resetSampling(true);
state = ST_HEATING;
digitalWrite(HEATER_PIN, HIGH);
```

- [ ] **Step 3: Update the top completed-items comment**

Document item 4 as the median/mean/EMA and Beta conversion pipeline. Document item 5 as baseline-corrected pair temperatures, the OLED/CSV behavior, the state machine, and 42 C/invalid-ADC cutoff.

### Task 6: Verify the build and scope

**Files:**
- Verify: `src/main.cpp`
- Verify: `platformio.ini`

- [ ] **Step 1: Run a clean PlatformIO build**

Run: `pio run -e esp32-s3-devkitm-1 -t clean && pio run -e esp32-s3-devkitm-1`

Expected: both commands exit with code 0 and the final build summary reports `SUCCESS`.

- [ ] **Step 2: Check patch formatting and changed-file scope**

Run: `git diff --check && git status --short`

Expected: no whitespace errors; only the plan and intended `src/main.cpp` changes appear alongside the user's pre-existing untracked `src/1111.cpp`.

- [ ] **Step 3: Inspect safety and conversion anchors**

Run: `rg -n "VCC_BASELINE_MV|VCC_HEATING_MV|NTC_BETA_K|MAX_SAFE_TEMP_C|voltageToResistance|baselinePairC|stopWithFault" src/main.cpp`

Expected: all constants and functions are present and referenced from the state-machine path.
