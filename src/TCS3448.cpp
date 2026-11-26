/*
  TCS3448.cpp - Arduino driver for the ams OSRAM TCS3448 14-channel
  multi-spectral sensor.

  Addendum to the datasheet reading rules that are implemented here:
  - two byte fields must be accessed low byte first (section 9)
  - reserved bits must never be changed (section 10), so every register that
    contains reserved bits is modified with a read-modify-write
  - registers below 0x80 are only reachable with CFG0.REG_BANK set (section 10)
*/

#include "TCS3448.h"

namespace {

// Register map, datasheet table 10 and section 10.2.
const uint8_t REG_AUXID = 0x58;
const uint8_t REG_REVID = 0x59;
const uint8_t REG_ID = 0x5A;
const uint8_t REG_CFG12 = 0x66;
const uint8_t REG_GPIO = 0x6B;
const uint8_t REG_ENABLE = 0x80;
const uint8_t REG_ATIME = 0x81;
const uint8_t REG_WTIME = 0x83;
const uint8_t REG_ALS_TH_L = 0x84;
const uint8_t REG_ALS_TH_H = 0x86;
const uint8_t REG_STATUS2 = 0x90;
const uint8_t REG_STATUS3 = 0x91;
const uint8_t REG_STATUS = 0x93;
const uint8_t REG_ASTATUS = 0x94;
const uint8_t REG_ADATA0 = 0x95;
const uint8_t REG_STATUS5 = 0xBB;
const uint8_t REG_STATUS4 = 0xBC;
const uint8_t REG_CFG0 = 0xBF;
const uint8_t REG_CFG1 = 0xC6;
const uint8_t REG_CFG3 = 0xC7;
const uint8_t REG_CFG8 = 0xC9;
const uint8_t REG_LED = 0xCD;
const uint8_t REG_PERS = 0xCF;
const uint8_t REG_ASTEP = 0xD4;
const uint8_t REG_CFG20 = 0xD6;
const uint8_t REG_FD_TIME1 = 0xE0;
const uint8_t REG_FD_TIME2 = 0xE2;
const uint8_t REG_FD_STATUS = 0xE3;
const uint8_t REG_INTENAB = 0xF9;
const uint8_t REG_CONTROL = 0xFA;
const uint8_t REG_FIFO_MAP = 0xFC;
const uint8_t REG_FIFO_LVL = 0xFD;
const uint8_t REG_FDATA = 0xFE;

// Bit fields.
const uint8_t ENABLE_FDEN = 0x40;
const uint8_t ENABLE_WEN = 0x08;
const uint8_t ENABLE_ALS_EN = 0x02;
const uint8_t ENABLE_PON = 0x01;

const uint8_t CFG0_LOW_POWER = 0x20;
const uint8_t CFG0_REG_BANK = 0x10;
const uint8_t CFG0_WLONG = 0x04;

const uint8_t CFG1_AGAIN_MASK = 0x1F;

const uint8_t CFG3_SAI = 0x10;

const uint8_t CFG8_FIFO_TH_MASK = 0xC0;

const uint8_t CFG12_ALS_TH_CH_MASK = 0x07;

const uint8_t CFG20_AUTO_SMUX_MASK = 0x60;

const uint8_t PERS_APERS_MASK = 0x0F;

const uint8_t GPIO_INV = 0x08;
const uint8_t GPIO_IN_EN = 0x04;
const uint8_t GPIO_OUT = 0x02;
const uint8_t GPIO_IN = 0x01;

const uint8_t STATUS2_AVALID = 0x40;

const uint8_t ASTATUS_ASAT_STATUS = 0x80;
const uint8_t ASTATUS_AGAIN_MASK = 0x0F;

const uint8_t LED_ACT = 0x80;
const uint8_t LED_DRIVE_MASK = 0x7F;

const uint8_t FD_TIME2_GAIN_MASK = 0xF8;
const uint8_t FD_TIME2_TIME_MASK = 0x07;

const uint8_t FD_STATUS_CLEAR_MASK = 0x3C;

const uint8_t INTENAB_ASIEN = 0x80;
const uint8_t INTENAB_ALS_IEN = 0x08;
const uint8_t INTENAB_F_IEN = 0x04;
const uint8_t INTENAB_SIEN = 0x01;

const uint8_t CONTROL_SW_RESET = 0x08;
const uint8_t CONTROL_FIFO_CLR = 0x02;
const uint8_t CONTROL_CLEAR_SAI_ACT = 0x01;

const uint8_t FIFO_MAP_WRITE_MASK = 0x7F;

// Registers at and above this address live in bank 0, the ones below in bank 1.
const uint8_t REG_BANK_LIMIT = 0x80;

// Largest single I2C burst. 32 is the size of the AVR TWI buffer, which is the
// smallest limit among the Arduino cores.
const uint8_t MAX_TRANSFER = 32;

// Channel pairs transferred per burst when reading the ALS results. Short,
// even sized bursts keep the low byte first latching of the 16-bit fields
// intact on every core.
const uint8_t CHANNELS_PER_BURST = 8;

// One ATIME/ASTEP step lasts 2.78 us, datasheet equation 1. The value is kept
// in hundredths of a microsecond to stay inside the 32 bit integer range.
const uint32_t INTEGRATION_STEP_HUNDREDTHS_US = 278;
const uint32_t HUNDREDTHS_PER_MICRO = 100;
const uint32_t MICROS_PER_MILLI = 1000;

// ADC full scale is limited to 16 bits, datasheet equation 2.
const uint32_t ADC_FULL_SCALE_MAX = 65535;

// Longest integration time accepted by setIntegrationTime(). Longer values are
// possible with a larger ASTEP, but the 16 bit ADC saturates long before.
const uint16_t MAX_INTEGRATION_MILLIS = 12800;

// Datasheet allows 128 FIFO entries of two bytes each.
const uint8_t FIFO_MAX_ENTRIES = 128;

}  // namespace

TCS3448::TCS3448(TwoWire &wire, uint8_t address)
    : _wire(wire), _address(address), _cfg0(0), _astatus(0) {}

bool TCS3448::begin() {
  _wire.begin();

  // No I2C communication is possible during the first 600 us after power on,
  // section 9.6. CFG0 resets to its default value, which selects register
  // bank 0.
  delayMicroseconds(600);
  _cfg0 = 0;

  if (!readRegister(REG_CFG0, &_cfg0)) {
    return false;
  }

  return isConnected();
}

bool TCS3448::reset() {
  if (!modifyRegister(REG_CONTROL, CONTROL_SW_RESET, CONTROL_SW_RESET)) {
    return false;
  }

  // The reset is followed by a power on reset cycle including the GPIO scan.
  delayMicroseconds(600);
  _cfg0 = 0;

  return isConnected();
}

bool TCS3448::isConnected() {
  return getPartId() == TCS3448_PART_ID;
}

uint8_t TCS3448::getPartId() {
  uint8_t value = 0;
  readRegister(REG_ID, &value);
  return value;
}

uint8_t TCS3448::getRevisionId() {
  uint8_t value = 0;
  readRegister(REG_REVID, &value);
  return value & 0x07;
}

uint8_t TCS3448::getAuxId() {
  uint8_t value = 0;
  readRegister(REG_AUXID, &value);
  return value & 0x0F;
}

bool TCS3448::readRegister(uint8_t reg, uint8_t *value) {
  if (!ensureRegisterBank(reg)) {
    return false;
  }

  return readBytes(reg, value, 1);
}

bool TCS3448::writeRegister(uint8_t reg, uint8_t value) {
  if (!ensureRegisterBank(reg)) {
    return false;
  }

  if (!writeBytes(reg, &value, 1)) {
    return false;
  }

  if (reg == REG_CFG0) {
    _cfg0 = value;
  }

  return true;
}

bool TCS3448::setPowerOn(bool enable) {
  return modifyRegister(REG_ENABLE, ENABLE_PON, enable ? ENABLE_PON : 0);
}

bool TCS3448::setAlsEnabled(bool enable) {
  return modifyRegister(REG_ENABLE, ENABLE_ALS_EN, enable ? ENABLE_ALS_EN : 0);
}

bool TCS3448::setWaitEnabled(bool enable) {
  return modifyRegister(REG_ENABLE, ENABLE_WEN, enable ? ENABLE_WEN : 0);
}

bool TCS3448::startMeasurement() {
  if (!setPowerOn(true)) {
    return false;
  }

  return setAlsEnabled(true);
}

bool TCS3448::stopMeasurement() {
  return setAlsEnabled(false);
}

bool TCS3448::isMeasurementReady() {
  uint8_t status = 0;
  if (!readRegister(REG_STATUS2, &status)) {
    return false;
  }

  return (status & STATUS2_AVALID) != 0;
}

bool TCS3448::setIntegrationTime(uint16_t milliseconds) {
  if (milliseconds > MAX_INTEGRATION_MILLIS) {
    return false;
  }

  // tint = (ATIME + 1) * (ASTEP + 1) * 2.78 us, so the requested time in units
  // of one integration step is milliseconds * 1000 us / 2.78 us.
  uint32_t micros = (uint32_t)milliseconds * MICROS_PER_MILLI;
  uint32_t steps =
      micros * HUNDREDTHS_PER_MICRO / INTEGRATION_STEP_HUNDREDTHS_US;

  uint16_t astep = getAstep();
  uint32_t divisor = (uint32_t)astep + 1;
  uint32_t atime = (steps + divisor / 2) / divisor;

  if (atime > 256) {
    return false;
  }
  if (atime < 1) {
    atime = 1;
  }

  // ATIME and ASTEP must not both be zero, datasheet section 10.2.2.
  if (astep == 0 && atime < 2) {
    atime = 2;
  }

  return setAtime((uint8_t)(atime - 1));
}

uint32_t TCS3448::getIntegrationTimeMicros() {
  uint32_t cycles = getFullScale();
  return cycles * INTEGRATION_STEP_HUNDREDTHS_US / HUNDREDTHS_PER_MICRO;
}

bool TCS3448::setAtime(uint8_t atime) {
  return writeRegister(REG_ATIME, atime);
}

uint8_t TCS3448::getAtime() {
  uint8_t value = 0;
  readRegister(REG_ATIME, &value);
  return value;
}

bool TCS3448::setAstep(uint16_t astep) {
  // 0xFFFF is a reserved value, datasheet table 17.
  if (astep == 0xFFFF) {
    return false;
  }

  return writeRegister16(REG_ASTEP, astep);
}

uint16_t TCS3448::getAstep() {
  uint16_t value = 0;
  readRegister16(REG_ASTEP, &value);
  return value;
}

uint16_t TCS3448::getFullScale() {
  uint32_t cycles = ((uint32_t)getAtime() + 1) * ((uint32_t)getAstep() + 1);
  if (cycles > ADC_FULL_SCALE_MAX) {
    return (uint16_t)ADC_FULL_SCALE_MAX;
  }

  return (uint16_t)cycles;
}

bool TCS3448::setWaitTime(uint8_t wtime) {
  return writeRegister(REG_WTIME, wtime);
}

uint8_t TCS3448::getWaitTime() {
  uint8_t value = 0;
  readRegister(REG_WTIME, &value);
  return value;
}

bool TCS3448::setWaitLong(bool enable) {
  return modifyRegister(REG_CFG0, CFG0_WLONG, enable ? CFG0_WLONG : 0);
}

bool TCS3448::setGain(Gain gain) {
  if (gain > GAIN_2048X) {
    return false;
  }

  return modifyRegister(REG_CFG1, CFG1_AGAIN_MASK, (uint8_t)gain);
}

TCS3448::Gain TCS3448::getGain() {
  uint8_t value = 0;
  readRegister(REG_CFG1, &value);
  return (Gain)(value & CFG1_AGAIN_MASK);
}

bool TCS3448::setChannelMode(ChannelMode mode) {
  if (mode != MODE_6_CHANNELS && mode != MODE_12_CHANNELS &&
      mode != MODE_18_CHANNELS) {
    return false;
  }

  return modifyRegister(REG_CFG20, CFG20_AUTO_SMUX_MASK, (uint8_t)mode << 5);
}

TCS3448::ChannelMode TCS3448::getChannelMode() {
  uint8_t value = 0;
  readRegister(REG_CFG20, &value);
  return (ChannelMode)((value & CFG20_AUTO_SMUX_MASK) >> 5);
}

bool TCS3448::readChannels(uint16_t *channels) {
  // Reading ASTATUS latches all 36 ALS data bytes to that status read,
  // section 10.2.7.
  if (!readRegister(REG_ASTATUS, &_astatus)) {
    return false;
  }

  uint8_t buffer[CHANNELS_PER_BURST * 2];
  uint8_t reg = REG_ADATA0;
  uint8_t remaining = TCS3448_ADC_COUNT;

  while (remaining > 0) {
    uint8_t count =
        remaining > CHANNELS_PER_BURST ? CHANNELS_PER_BURST : remaining;

    if (!readBytes(reg, buffer, (uint16_t)count * 2)) {
      return false;
    }

    for (uint8_t i = 0; i < count; i++) {
      channels[i] =
          (uint16_t)buffer[i * 2] | ((uint16_t)buffer[i * 2 + 1] << 8);
    }

    channels += count;
    reg += count * 2;
    remaining -= count;
  }

  return true;
}

bool TCS3448::isDataSaturated() {
  return (_astatus & ASTATUS_ASAT_STATUS) != 0;
}

TCS3448::Gain TCS3448::getDataGain() {
  return (Gain)(_astatus & ASTATUS_AGAIN_MASK);
}

uint8_t TCS3448::getStatus() {
  uint8_t value = 0;
  readRegister(REG_STATUS, &value);
  return value;
}

uint8_t TCS3448::getStatus2() {
  uint8_t value = 0;
  readRegister(REG_STATUS2, &value);
  return value;
}

uint8_t TCS3448::getStatus3() {
  uint8_t value = 0;
  readRegister(REG_STATUS3, &value);
  return value;
}

uint8_t TCS3448::getStatus4() {
  uint8_t value = 0;
  readRegister(REG_STATUS4, &value);
  return value;
}

uint8_t TCS3448::getStatus5() {
  uint8_t value = 0;
  readRegister(REG_STATUS5, &value);
  return value;
}

bool TCS3448::clearInterrupts() {
  uint8_t status = 0;
  if (!readRegister(REG_STATUS, &status)) {
    return false;
  }
  if (status == 0) {
    return true;
  }

  return writeRegister(REG_STATUS, status);
}

bool TCS3448::setInterruptThresholds(uint16_t low, uint16_t high) {
  // Both thresholds are written in one transaction so that the latched low
  // bytes are applied together with their high bytes, datasheet section 10.2.5.
  const uint8_t buffer[4] = {
      (uint8_t)(low & 0xFF), (uint8_t)(low >> 8),
      (uint8_t)(high & 0xFF), (uint8_t)(high >> 8)};

  if (!ensureRegisterBank(REG_ALS_TH_L)) {
    return false;
  }

  return writeBytes(REG_ALS_TH_L, buffer, 4);
}

bool TCS3448::setInterruptLowThreshold(uint16_t threshold) {
  return writeRegister16(REG_ALS_TH_L, threshold);
}

bool TCS3448::setInterruptHighThreshold(uint16_t threshold) {
  return writeRegister16(REG_ALS_TH_H, threshold);
}

bool TCS3448::setInterruptPersistence(uint8_t apers) {
  if (apers > PERS_APERS_MASK) {
    return false;
  }

  return modifyRegister(REG_PERS, PERS_APERS_MASK, apers);
}

bool TCS3448::setInterruptChannel(uint8_t channel) {
  if (channel > 5) {
    return false;
  }

  return modifyRegister(REG_CFG12, CFG12_ALS_TH_CH_MASK, channel);
}

bool TCS3448::setAlsInterruptEnabled(bool enable) {
  return modifyRegister(REG_INTENAB, INTENAB_ALS_IEN,
                        enable ? INTENAB_ALS_IEN : 0);
}

bool TCS3448::setFifoInterruptEnabled(bool enable) {
  return modifyRegister(REG_INTENAB, INTENAB_F_IEN, enable ? INTENAB_F_IEN : 0);
}

bool TCS3448::setSaturationInterruptEnabled(bool enable) {
  return modifyRegister(REG_INTENAB, INTENAB_ASIEN, enable ? INTENAB_ASIEN : 0);
}

bool TCS3448::setSystemInterruptEnabled(bool enable) {
  return modifyRegister(REG_INTENAB, INTENAB_SIEN, enable ? INTENAB_SIEN : 0);
}

bool TCS3448::setSleepAfterInterrupt(bool enable) {
  return modifyRegister(REG_CFG3, CFG3_SAI, enable ? CFG3_SAI : 0);
}

bool TCS3448::clearSleepAfterInterrupt() {
  // Clear the request bit again so the control register does not stay asserted
  // if the bit turns out not to be self clearing.
  if (!modifyRegister(REG_CONTROL, CONTROL_CLEAR_SAI_ACT,
                      CONTROL_CLEAR_SAI_ACT)) {
    return false;
  }

  return modifyRegister(REG_CONTROL, CONTROL_CLEAR_SAI_ACT, 0);
}

bool TCS3448::setFlickerEnabled(bool enable) {
  return modifyRegister(REG_ENABLE, ENABLE_FDEN, enable ? ENABLE_FDEN : 0);
}

bool TCS3448::setFlickerGain(FlickerGain gain) {
  if (gain > FD_GAIN_2048X) {
    return false;
  }

  return modifyRegister(REG_FD_TIME2, FD_TIME2_GAIN_MASK, (uint8_t)gain << 3);
}

bool TCS3448::setFlickerIntegrationTime(uint16_t fdTime) {
  // FD_TIME is an 11 bit field.
  if (fdTime > 0x7FF) {
    return false;
  }

  // The field must not be changed while flicker detection is active and the
  // device is powered on, datasheet table 19.
  uint8_t enable = 0;
  if (!readRegister(REG_ENABLE, &enable)) {
    return false;
  }
  if ((enable & (ENABLE_FDEN | ENABLE_PON)) == (ENABLE_FDEN | ENABLE_PON)) {
    return false;
  }

  if (!writeRegister(REG_FD_TIME1, (uint8_t)(fdTime & 0xFF))) {
    return false;
  }

  return modifyRegister(REG_FD_TIME2, FD_TIME2_TIME_MASK,
                        (uint8_t)(fdTime >> 8));
}

uint16_t TCS3448::getFlickerIntegrationTime() {
  uint8_t low = 0;
  uint8_t high = 0;
  if (!readRegister(REG_FD_TIME1, &low) || !readRegister(REG_FD_TIME2, &high)) {
    return 0;
  }

  return (uint16_t)low | ((uint16_t)(high & FD_TIME2_TIME_MASK) << 8);
}

uint8_t TCS3448::getFlickerStatus() {
  uint8_t value = 0;
  readRegister(REG_FD_STATUS, &value);
  return value;
}

bool TCS3448::isFlickerDetected(uint16_t frequency) {
  uint8_t status = getFlickerStatus();

  if (frequency == 100) {
    return (status & FD_100HZ) != 0;
  }
  if (frequency == 120) {
    return (status & FD_120HZ) != 0;
  }

  return false;
}

bool TCS3448::clearFlickerStatus() {
  uint8_t status = 0;
  if (!readRegister(REG_FD_STATUS, &status)) {
    return false;
  }

  status &= FD_STATUS_CLEAR_MASK;
  if (status == 0) {
    return true;
  }

  return writeRegister(REG_FD_STATUS, status);
}

bool TCS3448::setFifoWriteMask(uint8_t mask) {
  return modifyRegister(REG_FIFO_MAP, FIFO_MAP_WRITE_MASK, mask);
}

bool TCS3448::setFifoThreshold(uint8_t entries) {
  uint8_t code;

  switch (entries) {
    case 1:
      code = 0;
      break;
    case 4:
      code = 1;
      break;
    case 8:
      code = 2;
      break;
    case 16:
      code = 3;
      break;
    default:
      return false;
  }

  return modifyRegister(REG_CFG8, CFG8_FIFO_TH_MASK, code << 6);
}

uint8_t TCS3448::getFifoLevel() {
  uint8_t value = 0;
  readRegister(REG_FIFO_LVL, &value);
  return value;
}

bool TCS3448::readFifo(uint16_t *entries, uint8_t count) {
  if (count > FIFO_MAX_ENTRIES) {
    return false;
  }

  const uint8_t entriesPerBurst = MAX_TRANSFER / 2;
  uint8_t buffer[MAX_TRANSFER];
  uint8_t reg = REG_FDATA;
  uint8_t remaining = count;

  while (remaining > 0) {
    uint8_t chunk = remaining > entriesPerBurst ? entriesPerBurst : remaining;

    if (!readBytes(reg, buffer, (uint16_t)chunk * 2)) {
      return false;
    }

    for (uint8_t i = 0; i < chunk; i++) {
      entries[i] = (uint16_t)buffer[i * 2] | ((uint16_t)buffer[i * 2 + 1] << 8);
    }

    entries += chunk;
    remaining -= chunk;
  }

  return true;
}

bool TCS3448::clearFifo() {
  // Clear the request bit again so the control register does not stay asserted
  // if the bit turns out not to be self clearing.
  if (!modifyRegister(REG_CONTROL, CONTROL_FIFO_CLR, CONTROL_FIFO_CLR)) {
    return false;
  }

  return modifyRegister(REG_CONTROL, CONTROL_FIFO_CLR, 0);
}

bool TCS3448::setLedEnabled(bool enable) {
  return modifyRegister(REG_LED, LED_ACT, enable ? LED_ACT : 0);
}

bool TCS3448::setLedDriveCurrent(uint8_t code) {
  if (code > LED_DRIVE_MASK) {
    return false;
  }

  return modifyRegister(REG_LED, LED_DRIVE_MASK, code);
}

bool TCS3448::setLedCurrent(uint16_t milliamps) {
  // 4 mA to 258 mA in 2 mA steps, datasheet table 13.
  if (milliamps < 4 || milliamps > 258 || (milliamps % 2) != 0) {
    return false;
  }

  return setLedDriveCurrent((uint8_t)((milliamps - 4) / 2));
}

bool TCS3448::setGpioInverted(bool inverted) {
  return modifyRegister(REG_GPIO, GPIO_INV, inverted ? GPIO_INV : 0);
}

bool TCS3448::setGpioInputEnabled(bool enable) {
  return modifyRegister(REG_GPIO, GPIO_IN_EN, enable ? GPIO_IN_EN : 0);
}

bool TCS3448::setGpioOutput(bool high) {
  return modifyRegister(REG_GPIO, GPIO_OUT, high ? GPIO_OUT : 0);
}

bool TCS3448::readGpio() {
  uint8_t value = 0;
  if (!readRegister(REG_GPIO, &value)) {
    return false;
  }

  return (value & GPIO_IN) != 0;
}

bool TCS3448::setLowPowerIdle(bool enable) {
  return modifyRegister(REG_CFG0, CFG0_LOW_POWER, enable ? CFG0_LOW_POWER : 0);
}

bool TCS3448::ensureRegisterBank(uint8_t reg) {
  uint8_t required = reg < REG_BANK_LIMIT ? CFG0_REG_BANK : 0;
  if ((_cfg0 & CFG0_REG_BANK) == required) {
    return true;
  }

  uint8_t cfg0 = (_cfg0 & ~CFG0_REG_BANK) | required;
  if (!writeBytes(REG_CFG0, &cfg0, 1)) {
    return false;
  }
  _cfg0 = cfg0;

  return true;
}

bool TCS3448::writeBytes(uint8_t reg, const uint8_t *data, uint8_t length) {
  _wire.beginTransmission(_address);
  _wire.write(reg);
  for (uint8_t i = 0; i < length; i++) {
    _wire.write(data[i]);
  }

  return _wire.endTransmission() == 0;
}

bool TCS3448::readBytes(uint8_t reg, uint8_t *data, uint16_t length) {
  while (length > 0) {
    uint8_t chunk =
        length > MAX_TRANSFER ? MAX_TRANSFER : (uint8_t)length;

    _wire.beginTransmission(_address);
    _wire.write(reg);
    if (_wire.endTransmission() != 0) {
      return false;
    }

    if (_wire.requestFrom(_address, chunk) != chunk) {
      return false;
    }

    for (uint8_t i = 0; i < chunk; i++) {
      if (_wire.available() <= 0) {
        return false;
      }
      data[i] = (uint8_t)_wire.read();
    }

    data += chunk;
    reg += chunk;
    length -= chunk;
  }

  return true;
}

bool TCS3448::modifyRegister(uint8_t reg, uint8_t mask, uint8_t value) {
  uint8_t current = 0;
  if (!readRegister(reg, &current)) {
    return false;
  }

  return writeRegister(reg, (current & ~mask) | (value & mask));
}

bool TCS3448::writeRegister16(uint8_t reg, uint16_t value) {
  // Low byte first, immediately followed by the high byte, section 9.
  const uint8_t buffer[2] = {(uint8_t)(value & 0xFF), (uint8_t)(value >> 8)};

  if (!ensureRegisterBank(reg)) {
    return false;
  }

  return writeBytes(reg, buffer, 2);
}

bool TCS3448::readRegister16(uint8_t reg, uint16_t *value) {
  uint8_t buffer[2];

  if (!ensureRegisterBank(reg)) {
    return false;
  }

  if (!readBytes(reg, buffer, 2)) {
    return false;
  }

  *value = (uint16_t)buffer[0] | ((uint16_t)buffer[1] << 8);
  return true;
}
