/*
  TCS3448.h - Arduino driver for the ams OSRAM TCS3448 14-channel
  multi-spectral sensor.

  Every register address, bit field and value table used by this library is
  taken from the TCS3448 datasheet DS001121 v2-00 (2026-Jun-03).
*/

#ifndef TCS3448_H
#define TCS3448_H

#include <Arduino.h>
#include <Wire.h>

// 7-bit I2C slave address, datasheet table 8.
const uint8_t TCS3448_ADDRESS = 0x59;

// Content of the ID register, datasheet table 28.
const uint8_t TCS3448_PART_ID = 0x81;

// Number of 16-bit ADC result registers (ADATA0..ADATA17 at 0x95..0xB8).
const uint8_t TCS3448_ADC_COUNT = 18;

class TCS3448 {
 public:
  // ALS engine gain, CFG1 register (0xC6), datasheet table 21.
  enum Gain : uint8_t {
    GAIN_0_5X = 0,
    GAIN_1X,
    GAIN_2X,
    GAIN_4X,
    GAIN_8X,
    GAIN_16X,
    GAIN_32X,
    GAIN_64X,
    GAIN_128X,
    GAIN_256X,
    GAIN_512X,
    GAIN_1024X,
    GAIN_2048X
  };

  // Flicker detection gain, FD_TIME_2 register (0xE2), datasheet table 20.
  enum FlickerGain : uint8_t {
    FD_GAIN_0_5X = 0,
    FD_GAIN_1X,
    FD_GAIN_2X,
    FD_GAIN_4X,
    FD_GAIN_8X,
    FD_GAIN_16X,
    FD_GAIN_32X,
    FD_GAIN_64X,
    FD_GAIN_128X,
    FD_GAIN_256X,
    FD_GAIN_512X,
    FD_GAIN_1024X,
    FD_GAIN_2048X
  };

  // Bits of the FD_STATUS register (0xE3), datasheet table 39. The valid and
  // saturation bits are cleared by writing a 1, the two flicker flags are read
  // only.
  enum FlickerStatus : uint8_t {
    FD_VALID = 0x20,        // measurement complete
    FD_SATURATED = 0x10,    // result may not be valid
    FD_120HZ_VALID = 0x08,
    FD_100HZ_VALID = 0x04,
    FD_120HZ = 0x02,        // flicker detected at 120 Hz
    FD_100HZ = 0x01         // flicker detected at 100 Hz
  };

  // Number of ALS channels measured per integration cycle, CFG20 register
  // (0xD6), datasheet table 47.
  enum ChannelMode : uint8_t {
    MODE_6_CHANNELS = 0,
    MODE_12_CHANNELS = 2,
    MODE_18_CHANNELS = 3
  };

  // Index into the array filled by readChannels(), in 18-channel mode.
  //
  // The device converts six ADCs (CH0..CH5) per cycle and stores the results in
  // ADATA0..ADATA5 for the first, ADATA6..ADATA11 for the second and
  // ADATA12..ADATA17 for the third cycle. The datasheet lists the cycles as
  //
  //   cycle 1: FZ, FY, FXL, NIR, 2xVIS, FD
  //   cycle 2: F2, F3, F4, F6, 2xVIS, FD
  //   cycle 3: F1, F7, F8, F5, 2xVIS, FD
  //
  // so the enumerator values below are the ADATA index of each channel. VIS and
  // FD are measured in every cycle; the enumerators refer to the first result.
  // With MODE_6_CHANNELS only the first cycle and with MODE_12_CHANNELS only
  // the first two cycles are available.
  enum Channel : uint8_t {
    CHANNEL_FZ = 0,   // 450 nm
    CHANNEL_FY = 1,   // 560 nm
    CHANNEL_FXL = 2,  // 596 nm
    CHANNEL_NIR = 3,  // 855 nm
    CHANNEL_VIS = 4,  // clear / VIS, two photodiodes
    CHANNEL_FD = 5,   // flicker detection
    CHANNEL_F2 = 6,   // 424 nm
    CHANNEL_F3 = 7,   // 473 nm
    CHANNEL_F4 = 8,   // 516 nm
    CHANNEL_F6 = 9,   // 636 nm
    CHANNEL_F1 = 12,  // 407 nm
    CHANNEL_F7 = 13,  // 687 nm
    CHANNEL_F8 = 14,  // 748 nm
    CHANNEL_F5 = 15   // 546 nm
  };

  TCS3448(TwoWire &wire = Wire, uint8_t address = TCS3448_ADDRESS);

  // Starts the I2C bus and checks that a TCS3448 answers on the bus.
  bool begin();

  // Issues a software reset and waits for the device to be ready again.
  bool reset();

  // Returns true when the part ID register matches TCS3448_PART_ID.
  bool isConnected();

  uint8_t getPartId();
  uint8_t getRevisionId();
  uint8_t getAuxId();

  // Raw register access. Addresses below 0x80 are reached through register
  // bank 1, which the driver selects through REG_BANK in CFG0 (0xBF).
  bool readRegister(uint8_t reg, uint8_t *value);
  bool writeRegister(uint8_t reg, uint8_t value);

  // Power and measurement control, ENABLE register (0x80), datasheet table 11.
  bool setPowerOn(bool enable);
  bool setAlsEnabled(bool enable);
  bool setWaitEnabled(bool enable);

  // Powers on, enables the ALS engine and lets it measure continuously.
  bool startMeasurement();
  bool stopMeasurement();

  // Returns true once the current ALS measurement is complete
  // (AVALID in STATUS2, 0x90).
  bool isMeasurementReady();

  // Integration time, ATIME (0x81) and ASTEP (0xD4, 0xD5).
  // tint = (ATIME + 1) * (ASTEP + 1) * 2.78 us
  bool setIntegrationTime(uint16_t milliseconds);
  uint32_t getIntegrationTimeMicros();
  bool setAtime(uint8_t atime);
  uint8_t getAtime();
  bool setAstep(uint16_t astep);
  uint16_t getAstep();

  // Largest ADC value the current integration time can produce.
  uint16_t getFullScale();

  // Wait time between two measurements, WTIME (0x83) and CFG0.WLONG.
  bool setWaitTime(uint8_t wtime);
  uint8_t getWaitTime();
  bool setWaitLong(bool enable);

  // Gain and channel configuration.
  bool setGain(Gain gain);
  Gain getGain();
  bool setChannelMode(ChannelMode mode);
  ChannelMode getChannelMode();

  // Reads the 18 ADC result registers into channels[0..17] with the latching
  // scheme of the datasheet: ASTATUS (0x94) is read first, which latches all 36
  // data bytes, then ADATA0..ADATA17 are read. Index the array with the Channel
  // enumerators.
  bool readChannels(uint16_t *channels);

  // Saturation and gain status belonging to the data of the last readChannels()
  // call (ASTATUS, 0x94).
  bool isDataSaturated();
  Gain getDataGain();

  // Status registers.
  uint8_t getStatus();   // 0x93
  uint8_t getStatus2();  // 0x90
  uint8_t getStatus3();  // 0x91
  uint8_t getStatus4();  // 0xBC
  uint8_t getStatus5();  // 0xBB

  // STATUS (0x93) is self clearing: every bit written as 1 is cleared.
  bool clearInterrupts();

  // ALS interrupt configuration.
  bool setInterruptThresholds(uint16_t low, uint16_t high);
  bool setInterruptLowThreshold(uint16_t threshold);
  bool setInterruptHighThreshold(uint16_t threshold);
  bool setInterruptPersistence(uint8_t apers);
  bool setInterruptChannel(uint8_t channel);
  bool setAlsInterruptEnabled(bool enable);
  bool setFifoInterruptEnabled(bool enable);
  bool setSaturationInterruptEnabled(bool enable);
  bool setSystemInterruptEnabled(bool enable);
  bool setSleepAfterInterrupt(bool enable);
  bool clearSleepAfterInterrupt();

  // Flicker detection.
  bool setFlickerEnabled(bool enable);
  bool setFlickerGain(FlickerGain gain);
  bool setFlickerIntegrationTime(uint16_t fdTime);
  uint16_t getFlickerIntegrationTime();
  uint8_t getFlickerStatus();
  bool isFlickerDetected(uint16_t frequency);
  bool clearFlickerStatus();

  // FIFO buffer.
  bool setFifoWriteMask(uint8_t mask);
  bool setFifoThreshold(uint8_t entries);
  uint8_t getFifoLevel();
  bool readFifo(uint16_t *entries, uint8_t count);
  bool clearFifo();

  // LED driver, LED register (0xCD).
  bool setLedEnabled(bool enable);
  bool setLedDriveCurrent(uint8_t code);
  bool setLedCurrent(uint16_t milliamps);

  // GPIO, GPIO register (0x6B).
  bool setGpioInverted(bool inverted);
  bool setGpioInputEnabled(bool enable);
  bool setGpioOutput(bool high);
  bool readGpio();

  // CFG0 (0xBF).
  bool setLowPowerIdle(bool enable);

 private:
  bool ensureRegisterBank(uint8_t reg);
  bool writeBytes(uint8_t reg, const uint8_t *data, uint8_t length);
  bool readBytes(uint8_t reg, uint8_t *data, uint16_t length);
  bool modifyRegister(uint8_t reg, uint8_t mask, uint8_t value);
  bool writeRegister16(uint8_t reg, uint16_t value);
  bool readRegister16(uint8_t reg, uint16_t *value);

  TwoWire &_wire;
  uint8_t _address;
  uint8_t _cfg0;
  uint8_t _astatus;
};

#endif
