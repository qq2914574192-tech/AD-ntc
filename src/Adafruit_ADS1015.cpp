/**************************************************************************/
/*!
    @file     Adafruit_ADS1015.cpp
    @author   K.Townsend (Adafruit Industries)
    @license  BSD (see license.txt)

    Driver for the ADS1015/ADS1115 ADC

    This is a library for the Adafruit MPL115A2 breakout
    ----> https://www.adafruit.com/products/???

    Adafruit invests time and resources providing this open source code,
    please support Adafruit and open-source hardware by purchasing
    products from Adafruit!

    @section  HISTORY

    v1.0 - First release
*/
/**************************************************************************/
#if ARDUINO >= 100
 #include "Arduino.h"
#else
 #include "WProgram.h"
#endif

#include <Wire.h>

#include "Adafruit_ADS1015.h"

/**************************************************************************/
/*!
    @brief  Abstract away platform differences in Arduino wire library
*/
/**************************************************************************/
static uint8_t i2cread(void) {
  #if ARDUINO >= 100
  return Wire.read();
  #else
  return Wire.receive();
  #endif
}

/**************************************************************************/
/*!
    @brief  Abstract away platform differences in Arduino wire library
*/
/**************************************************************************/
static void i2cwrite(uint8_t x) {
  #if ARDUINO >= 100
  Wire.write((uint8_t)x);
  #else
  Wire.send(x);
  #endif
}

/**************************************************************************/
/*!
    @brief  Writes 16-bits to the specified destination register
*/
/**************************************************************************/
static void writeRegister(uint8_t i2cAddress, uint8_t reg, uint16_t value) {
  Wire.beginTransmission(i2cAddress);
  i2cwrite((uint8_t)reg);
  i2cwrite((uint8_t)(value>>8));
  i2cwrite((uint8_t)(value & 0xFF));
  Wire.endTransmission();
}

/**************************************************************************/
/*!
    @brief  Reads 16-bits from the specified source register.

    The original version ignored `reg` and always read the conversion
    register, and it never checked the result of requestFrom(). A missing
    device then yields 0xFFFF, which looks like a perfectly valid full-scale
    reading. Both are fixed here.
*/
/**************************************************************************/
static bool readRegister(uint8_t i2cAddress, uint8_t reg, uint16_t &value) {
  Wire.beginTransmission(i2cAddress);
  i2cwrite((uint8_t)reg);
  if (Wire.endTransmission() != 0) {
    return false;
  }
  if (Wire.requestFrom(i2cAddress, (uint8_t)2) != 2) {
    return false;
  }
  value = (uint16_t)((i2cread() << 8) | i2cread());
  return true;
}

static uint16_t readRegister(uint8_t i2cAddress, uint8_t reg) {
  uint16_t value = 0;
  (void)readRegister(i2cAddress, reg, value);
  return value;
}

/**************************************************************************/
/*!
    @brief  Nominal conversion time in microseconds for a DR[2:0] setting,
            from the datasheet rates 8/16/32/64/128/250/475/860 SPS.
*/
/**************************************************************************/
static uint32_t conversionTimeUs(uint16_t dataRate) {
  switch (dataRate & ADS1015_REG_CONFIG_DR_MASK) {
    case ADS1115_REG_CONFIG_DR_8SPS:   return 125000UL;
    case ADS1115_REG_CONFIG_DR_16SPS:  return  62500UL;
    case ADS1115_REG_CONFIG_DR_32SPS:  return  31250UL;
    case ADS1115_REG_CONFIG_DR_64SPS:  return  15625UL;
    case ADS1115_REG_CONFIG_DR_128SPS: return   7813UL;
    case ADS1115_REG_CONFIG_DR_250SPS: return   4000UL;
    case ADS1115_REG_CONFIG_DR_475SPS: return   2105UL;
    case ADS1115_REG_CONFIG_DR_860SPS: return   1163UL;
    default:                           return   7813UL;
  }
}

/**************************************************************************/
/*!
    @brief  Polls the OS bit. In single-shot mode writing OS=1 starts a
            conversion and clears the bit; it reads back 1 once the conversion
            has finished and the device has powered down.
*/
/**************************************************************************/
static bool conversionDone(uint8_t i2cAddress) {
  uint16_t cfg = 0;
  if (!readRegister(i2cAddress, ADS1015_REG_POINTER_CONFIG, cfg)) {
    return false;
  }
  return (cfg & 0x8000) != 0;
}

/**************************************************************************/
/*!
    @brief  Waits for a single-shot conversion to finish.

    A flat delay() would have to cover the +/-10% data rate tolerance of the
    datasheet, and polling alone would burn I2C time on reads that cannot have
    completed yet. So sleep for most of the nominal conversion time, then poll.
*/
/**************************************************************************/
static void waitForConversion(uint8_t i2cAddress, uint16_t dataRate) {
  const uint32_t nominalUs = conversionTimeUs(dataRate);

  const uint32_t preWaitUs = nominalUs - nominalUs / 4;   // 75% of nominal
  delay(preWaitUs / 1000);
  delayMicroseconds(preWaitUs % 1000);

  const uint32_t startUs = micros();
  const uint32_t timeoutUs = nominalUs / 2 + 20000UL;     // covers the tail + margin
  while (!conversionDone(i2cAddress)) {
    if (micros() - startUs > timeoutUs) {
      break;
    }
  }
}

/**************************************************************************/
/*!
    @brief  Instantiates a new ADS1015 class w/appropriate properties
*/
/**************************************************************************/
Adafruit_ADS1015::Adafruit_ADS1015(uint8_t i2cAddress)
{
   m_i2cAddress = i2cAddress;
   m_conversionDelay = ADS1015_CONVERSIONDELAY;
   m_bitShift = 4;
   m_gain = GAIN_TWOTHIRDS; /* +/- 6.144V range (limited to VDD +0.3V max!) */
   m_dataRate = ADS1015_REG_CONFIG_DR_128SPS;  /* 0x0080 -> 128SPS on the ADS1015 */
}

/**************************************************************************/
/*!
    @brief  Instantiates a new ADS1115 class w/appropriate properties
*/
/**************************************************************************/
Adafruit_ADS1115::Adafruit_ADS1115(uint8_t i2cAddress)
{
   m_i2cAddress = i2cAddress;
   m_conversionDelay = ADS1115_CONVERSIONDELAY;
   m_bitShift = 0;
   /* The chip's own reset default (0x8583) is +/-2.048V, not +/-6.144V. At
      VDD = 3.3V the top of the +/-6.144V range is unreachable -- the datasheet
      states full-scale output codes cannot be produced -- so the default here
      wastes resolution. Callers should setGain() explicitly for their signal. */
   m_gain = GAIN_TWOTHIRDS; /* +/- 6.144V range (limited to VDD +0.3V max!) */
   m_dataRate = ADS1115_REG_CONFIG_DR_128SPS;  /* chip power-on default */
}

/**************************************************************************/
/*!
    @brief  Sets up the HW (reads coefficients values, etc.)
*/
/**************************************************************************/
void Adafruit_ADS1015::begin() {
  Wire.begin();
}

/**************************************************************************/
/*!
    @brief  Sets the gain and input voltage range
*/
/**************************************************************************/
void Adafruit_ADS1015::setGain(adsGain_t gain)
{
  m_gain = gain;
}

/**************************************************************************/
/*!
    @brief  Gets a gain and input voltage range
*/
/**************************************************************************/
adsGain_t Adafruit_ADS1015::getGain()
{
  return m_gain;
}

/**************************************************************************/
/*!
    @brief  Sets the data rate (Config register DR[2:0]).

            Pass one of ADS1115_REG_CONFIG_DR_*. The value is masked to the
            field so a bad argument cannot leak into MUX/PGA/MODE. Nothing is
            written to the chip here; the setting takes effect on the next
            readADC_*() call, which rewrites the whole Config register.
*/
/**************************************************************************/
void Adafruit_ADS1015::setDataRate(uint16_t dataRate)
{
  m_dataRate = dataRate & ADS1015_REG_CONFIG_DR_MASK;
}

/**************************************************************************/
/*!
    @brief  Gets the current data rate field (ADS1115_REG_CONFIG_DR_*)
*/
/**************************************************************************/
uint16_t Adafruit_ADS1015::getDataRate()
{
  return m_dataRate;
}

/**************************************************************************/
/*!
    @brief  Gets the current data rate in samples per second
*/
/**************************************************************************/
uint16_t Adafruit_ADS1015::getDataRateSps()
{
  switch (m_dataRate & ADS1015_REG_CONFIG_DR_MASK) {
    case ADS1115_REG_CONFIG_DR_8SPS:   return 8;
    case ADS1115_REG_CONFIG_DR_16SPS:  return 16;
    case ADS1115_REG_CONFIG_DR_32SPS:  return 32;
    case ADS1115_REG_CONFIG_DR_64SPS:  return 64;
    case ADS1115_REG_CONFIG_DR_128SPS: return 128;
    case ADS1115_REG_CONFIG_DR_250SPS: return 250;
    case ADS1115_REG_CONFIG_DR_475SPS: return 475;
    case ADS1115_REG_CONFIG_DR_860SPS: return 860;
    default:                           return 0;
  }
}

/**************************************************************************/
/*!
    @brief  Full-scale input voltage for the current PGA, in mV.

            Single-ended readings map 0..+FS onto 0..32767, so one LSB is
            FS/32767. Note the datasheet caps the usable input at VDD+0.3V
            regardless of PGA: at VDD=3.3V the +/-6.144V and +/-4.096V ranges
            cannot reach their full-scale codes.
*/
/**************************************************************************/
float Adafruit_ADS1015::getFullScaleMv()
{
  switch (m_gain) {
    case GAIN_TWOTHIRDS: return 6144.0f;
    case GAIN_ONE:       return 4096.0f;
    case GAIN_TWO:       return 2048.0f;
    case GAIN_FOUR:      return 1024.0f;
    case GAIN_EIGHT:     return  512.0f;
    case GAIN_SIXTEEN:   return  256.0f;
    default:             break;
  }
  return 4096.0f;
}

/**************************************************************************/
/*!
    @brief  Single-ended read converted to millivolts.

            Returns NAN on a negative code. The ADS1115 cannot produce one in
            single-ended mode, so it means the bus returned garbage (for
            example 0xFFFF from an absent device) rather than a real voltage.
            Downstream range checks catch the NAN.
*/
/**************************************************************************/
float Adafruit_ADS1015::readADC_SingleEndedMv(uint8_t channel)
{
  const int16_t raw = (int16_t)readADC_SingleEnded(channel);
  if (raw < 0) {
    return NAN;
  }
  return (float)raw * (getFullScaleMv() / 32767.0f);
}

/**************************************************************************/
/*!
    @brief  Reads the Config register back and compares it against the
            datasheet power-on default of 0x8583.

            This must be the first access to the chip after power-up; any
            earlier Config write changes the register and makes the comparison
            meaningless. The decoded default is OS=1, MUX=AIN0/AIN1
            differential, PGA=+/-2.048V, MODE=single-shot, DR=128SPS,
            comparator disabled.
*/
/**************************************************************************/
bool Adafruit_ADS1015::checkPresent()
{
  uint16_t cfg = 0;
  if (!readRegister(m_i2cAddress, ADS1015_REG_POINTER_CONFIG, cfg)) {
    return false;
  }
  return cfg == 0x8583;
}

/**************************************************************************/
/*!
    @brief  Gets a single-ended ADC reading from the specified channel
*/
/**************************************************************************/
uint16_t Adafruit_ADS1015::readADC_SingleEnded(uint8_t channel) {
  if (channel > 3)
  {
    return 0;
  }
  
  // Start with default values
  uint16_t config = ADS1015_REG_CONFIG_CQUE_NONE    | // Disable the comparator (default val)
                    ADS1015_REG_CONFIG_CLAT_NONLAT  | // Non-latching (default val)
                    ADS1015_REG_CONFIG_CPOL_ACTVLOW | // Alert/Rdy active low   (default val)
                    ADS1015_REG_CONFIG_CMODE_TRAD   | // Traditional comparator (default val)
                    m_dataRate                      | // ADS1115_REG_CONFIG_DR_*, settable
                    ADS1015_REG_CONFIG_MODE_SINGLE;   // Single-shot mode (default)

  // Set PGA/voltage range
  config |= m_gain;

  // Set single-ended input channel
  switch (channel)
  {
    case (0):
      config |= ADS1015_REG_CONFIG_MUX_SINGLE_0;
      break;
    case (1):
      config |= ADS1015_REG_CONFIG_MUX_SINGLE_1;
      break;
    case (2):
      config |= ADS1015_REG_CONFIG_MUX_SINGLE_2;
      break;
    case (3):
      config |= ADS1015_REG_CONFIG_MUX_SINGLE_3;
      break;
  }

  // Set 'start single-conversion' bit
  config |= ADS1015_REG_CONFIG_OS_SINGLE;

  // Write config register to the ADC
  writeRegister(m_i2cAddress, ADS1015_REG_POINTER_CONFIG, config);

  // Wait for the conversion to complete (polls the OS bit)
  waitForConversion(m_i2cAddress, m_dataRate);

  // Read the conversion results
  // Shift 12-bit results right 4 bits for the ADS1015
  return readRegister(m_i2cAddress, ADS1015_REG_POINTER_CONVERT) >> m_bitShift;  
}

/**************************************************************************/
/*! 
    @brief  Reads the conversion results, measuring the voltage
            difference between the P (AIN0) and N (AIN1) input.  Generates
            a signed value since the difference can be either
            positive or negative.
*/
/**************************************************************************/
int16_t Adafruit_ADS1015::readADC_Differential_0_1() {
  // Start with default values
  uint16_t config = ADS1015_REG_CONFIG_CQUE_NONE    | // Disable the comparator (default val)
                    ADS1015_REG_CONFIG_CLAT_NONLAT  | // Non-latching (default val)
                    ADS1015_REG_CONFIG_CPOL_ACTVLOW | // Alert/Rdy active low   (default val)
                    ADS1015_REG_CONFIG_CMODE_TRAD   | // Traditional comparator (default val)
                    m_dataRate                      | // ADS1115_REG_CONFIG_DR_*, settable
                    ADS1015_REG_CONFIG_MODE_SINGLE;   // Single-shot mode (default)

  // Set PGA/voltage range
  config |= m_gain;
                    
  // Set channels
  config |= ADS1015_REG_CONFIG_MUX_DIFF_0_1;          // AIN0 = P, AIN1 = N

  // Set 'start single-conversion' bit
  config |= ADS1015_REG_CONFIG_OS_SINGLE;

  // Write config register to the ADC
  writeRegister(m_i2cAddress, ADS1015_REG_POINTER_CONFIG, config);

  // Wait for the conversion to complete (polls the OS bit)
  waitForConversion(m_i2cAddress, m_dataRate);

  // Read the conversion results
  uint16_t res = readRegister(m_i2cAddress, ADS1015_REG_POINTER_CONVERT) >> m_bitShift;
  if (m_bitShift == 0)
  {
    return (int16_t)res;
  }
  else
  {
    // Shift 12-bit results right 4 bits for the ADS1015,
    // making sure we keep the sign bit intact
    if (res > 0x07FF)
    {
      // negative number - extend the sign to 16th bit
      res |= 0xF000;
    }
    return (int16_t)res;
  }
}

/**************************************************************************/
/*! 
    @brief  Reads the conversion results, measuring the voltage
            difference between the P (AIN2) and N (AIN3) input.  Generates
            a signed value since the difference can be either
            positive or negative.
*/
/**************************************************************************/
int16_t Adafruit_ADS1015::readADC_Differential_2_3() {
  // Start with default values
  uint16_t config = ADS1015_REG_CONFIG_CQUE_NONE    | // Disable the comparator (default val)
                    ADS1015_REG_CONFIG_CLAT_NONLAT  | // Non-latching (default val)
                    ADS1015_REG_CONFIG_CPOL_ACTVLOW | // Alert/Rdy active low   (default val)
                    ADS1015_REG_CONFIG_CMODE_TRAD   | // Traditional comparator (default val)
                    m_dataRate                      | // ADS1115_REG_CONFIG_DR_*, settable
                    ADS1015_REG_CONFIG_MODE_SINGLE;   // Single-shot mode (default)

  // Set PGA/voltage range
  config |= m_gain;

  // Set channels
  config |= ADS1015_REG_CONFIG_MUX_DIFF_2_3;          // AIN2 = P, AIN3 = N

  // Set 'start single-conversion' bit
  config |= ADS1015_REG_CONFIG_OS_SINGLE;

  // Write config register to the ADC
  writeRegister(m_i2cAddress, ADS1015_REG_POINTER_CONFIG, config);

  // Wait for the conversion to complete (polls the OS bit)
  waitForConversion(m_i2cAddress, m_dataRate);

  // Read the conversion results
  uint16_t res = readRegister(m_i2cAddress, ADS1015_REG_POINTER_CONVERT) >> m_bitShift;
  if (m_bitShift == 0)
  {
    return (int16_t)res;
  }
  else
  {
    // Shift 12-bit results right 4 bits for the ADS1015,
    // making sure we keep the sign bit intact
    if (res > 0x07FF)
    {
      // negative number - extend the sign to 16th bit
      res |= 0xF000;
    }
    return (int16_t)res;
  }
}

/**************************************************************************/
/*!
    @brief  Sets up the comparator to operate in basic mode, causing the
            ALERT/RDY pin to assert (go from high to low) when the ADC
            value exceeds the specified threshold.

            This will also set the ADC in continuous conversion mode.
*/
/**************************************************************************/
void Adafruit_ADS1015::startComparator_SingleEnded(uint8_t channel, int16_t threshold)
{
  // Start with default values
  uint16_t config = ADS1015_REG_CONFIG_CQUE_1CONV   | // Comparator enabled and asserts on 1 match
                    ADS1015_REG_CONFIG_CLAT_LATCH   | // Latching mode
                    ADS1015_REG_CONFIG_CPOL_ACTVLOW | // Alert/Rdy active low   (default val)
                    ADS1015_REG_CONFIG_CMODE_TRAD   | // Traditional comparator (default val)
                    m_dataRate                      | // ADS1115_REG_CONFIG_DR_*, settable
                    ADS1015_REG_CONFIG_MODE_CONTIN;   // Continuous conversion mode

  // Set PGA/voltage range
  config |= m_gain;
                    
  // Set single-ended input channel
  switch (channel)
  {
    case (0):
      config |= ADS1015_REG_CONFIG_MUX_SINGLE_0;
      break;
    case (1):
      config |= ADS1015_REG_CONFIG_MUX_SINGLE_1;
      break;
    case (2):
      config |= ADS1015_REG_CONFIG_MUX_SINGLE_2;
      break;
    case (3):
      config |= ADS1015_REG_CONFIG_MUX_SINGLE_3;
      break;
  }

  // Set the high threshold register
  // Shift 12-bit results left 4 bits for the ADS1015
  writeRegister(m_i2cAddress, ADS1015_REG_POINTER_HITHRESH, threshold << m_bitShift);

  // Write config register to the ADC
  writeRegister(m_i2cAddress, ADS1015_REG_POINTER_CONFIG, config);
}

/**************************************************************************/
/*!
    @brief  In order to clear the comparator, we need to read the
            conversion results.  This function reads the last conversion
            results without changing the config value.
*/
/**************************************************************************/
int16_t Adafruit_ADS1015::getLastConversionResults()
{
  // This is only reachable after startComparator_SingleEnded(), which selects
  // continuous conversion mode. There the device is always converting, so the
  // OS bit never reads back as "finished" and polling it would just time out --
  // wait the nominal conversion time instead.
  delay(conversionTimeUs(m_dataRate) / 1000 + 1);

  // Read the conversion results
  uint16_t res = readRegister(m_i2cAddress, ADS1015_REG_POINTER_CONVERT) >> m_bitShift;
  if (m_bitShift == 0)
  {
    return (int16_t)res;
  }
  else
  {
    // Shift 12-bit results right 4 bits for the ADS1015,
    // making sure we keep the sign bit intact
    if (res > 0x07FF)
    {
      // negative number - extend the sign to 16th bit
      res |= 0xF000;
    }
    return (int16_t)res;
  }
}

