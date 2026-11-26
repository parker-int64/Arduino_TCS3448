/*
  AmbientLight

  Reads the 14 spectral channels of the TCS3448 and prints a normalised
  spectral profile, which is the raw material for the camera enhancement
  applications listed in the datasheet: automatic white balance, light source
  classification and exposure control.

  The gain is auto ranged from the saturation flag of the ASTATUS register, so
  the profile stays inside the usable range under any illuminant.

  Datasheet DS001121 v2-00:
    1.2      - Accurate ambient light measurement for camera enhancement
    table 5  - peak wavelength of every channel
    table 21 - AGAIN gain settings
    table 40 - ASTATUS saturation and gain status
    10.2.7   - latched readout of the ALS data

  Wiring: see README.md, I2C address 0x59.
*/

#include <Wire.h>
#include <TCS3448.h>

TCS3448 sensor;

// Peak wavelengths from datasheet table 5, ordered from short to long. VIS and
// FD are broadband, so no wavelength is given for them.
struct ChannelEntry {
  TCS3448::Channel channel;
  const char *name;
  uint16_t wavelength;
};

const ChannelEntry kChannelMap[] = {
    {TCS3448::CHANNEL_F1, "F1", 407}, {TCS3448::CHANNEL_F2, "F2", 424},
    {TCS3448::CHANNEL_FZ, "FZ", 450}, {TCS3448::CHANNEL_F3, "F3", 473},
    {TCS3448::CHANNEL_F4, "F4", 516}, {TCS3448::CHANNEL_F5, "F5", 546},
    {TCS3448::CHANNEL_FY, "FY", 560}, {TCS3448::CHANNEL_FXL, "FXL", 596},
    {TCS3448::CHANNEL_F6, "F6", 636}, {TCS3448::CHANNEL_F7, "F7", 687},
    {TCS3448::CHANNEL_F8, "F8", 748}, {TCS3448::CHANNEL_NIR, "NIR", 855},
    {TCS3448::CHANNEL_VIS, "VIS", 0}, {TCS3448::CHANNEL_FD, "FD", 0},
};

const uint8_t kChannelCount = sizeof(kChannelMap) / sizeof(kChannelMap[0]);

TCS3448::Gain gain = TCS3448::GAIN_128X;
uint16_t fullScale = 0;

void printChannels(const uint16_t *channels);
void printProfile(const uint16_t *channels);
uint16_t peakCount(const uint16_t *channels);
bool stepGain(int8_t direction);

void setup() {
  Serial.begin(115200);
  while (!Serial) {
  }

  if (!sensor.begin()) {
    Serial.println(F("TCS3448 not found"));
    while (true) {
    }
  }

  // Only the 18 channel mode converts all 14 channels, datasheet table 47.
  sensor.setChannelMode(TCS3448::MODE_18_CHANNELS);

  // 27.8 ms is the integration time of the datasheet characterisation, table 6
  // additionally uses 1024x gain there.
  sensor.setIntegrationTime(28);
  sensor.setGain(gain);

  fullScale = sensor.getFullScale();
  sensor.startMeasurement();
}

void loop() {
  // AVALID (STATUS2, 0x90) is set when an ALS measurement has completed.
  while (!sensor.isMeasurementReady()) {
    delay(1);
  }

  uint16_t channels[TCS3448_ADC_COUNT];
  if (!sensor.readChannels(channels)) {
    Serial.println(F("I2C read failed"));
    return;
  }

  // Saturation means the result is clipped, so discard it and reduce the gain
  // by one 2x step, datasheet section 10.2.6.1.
  if (sensor.isDataSaturated()) {
    if (stepGain(-1)) {
      Serial.println(F("saturated, gain reduced"));
    } else {
      Serial.println(F("saturated at minimum gain"));
    }
    return;
  }

  // A peak below 1/16 of full scale wastes resolution, so raise the gain.
  if ((uint32_t)peakCount(channels) * 16 < fullScale) {
    if (stepGain(1)) {
      Serial.println(F("signal low, gain increased"));
      return;
    }
  }

  Serial.print(F("gain code "));
  Serial.print((int)gain);
  Serial.print(F(", full scale "));
  Serial.println(fullScale);

  printChannels(channels);
  printProfile(channels);

  delay(200);
}

void printChannels(const uint16_t *channels) {
  Serial.println(F("channel\tpeak\tcounts"));

  for (uint8_t i = 0; i < kChannelCount; i++) {
    Serial.print(kChannelMap[i].name);
    Serial.print('\t');

    if (kChannelMap[i].wavelength > 0) {
      Serial.print(kChannelMap[i].wavelength);
    } else {
      Serial.print(F("---"));
    }

    Serial.print('\t');
    Serial.println(channels[kChannelMap[i].channel]);
  }
}

// Counts relative to the clear channel. The result no longer depends on the
// illuminance, which is what a white balance or light source classification
// algorithm consumes.
void printProfile(const uint16_t *channels) {
  uint16_t reference = channels[TCS3448::CHANNEL_VIS];

  if (reference == 0) {
    Serial.println(F("clear channel is zero"));
    return;
  }

  Serial.println(F("profile, percent of clear channel"));

  for (uint8_t i = 0; i < kChannelCount; i++) {
    Serial.print(kChannelMap[i].name);
    Serial.print('\t');
    Serial.println(100.0 * channels[kChannelMap[i].channel] / reference, 2);
  }
}

uint16_t peakCount(const uint16_t *channels) {
  uint16_t peak = 0;

  for (uint8_t i = 0; i < kChannelCount; i++) {
    if (channels[kChannelMap[i].channel] > peak) {
      peak = channels[kChannelMap[i].channel];
    }
  }

  return peak;
}

// Moves one 2x step along the gain ladder of datasheet table 21.
bool stepGain(int8_t direction) {
  int16_t next = (int16_t)gain + direction;

  if (next < TCS3448::GAIN_0_5X || next > TCS3448::GAIN_2048X) {
    return false;
  }

  gain = (TCS3448::Gain)next;
  sensor.setGain(gain);

  return true;
}
