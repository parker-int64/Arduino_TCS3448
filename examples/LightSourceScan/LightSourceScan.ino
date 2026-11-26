/*
  LightSourceScan

  Identifies the light source (emissive) that illuminates the sensor and gives
  a coarse indoor / outdoor verdict.

  Datasheet DS001121 v2-00:
    table 1  - "Reflective, transmissive and emissive applications"
    1.2      - "Calculation of reconstructed spectra, light source ID"
    table 5  - peak wavelength of every channel
    table 7  - 37 deg half cone angle, the field of view is wide, so bright
               background light has to be shielded for a clean measurement
    table 39 - FD_STATUS 100 Hz / 120 Hz flicker flags

  How the verdict is reached:
    - A 50 Hz or 60 Hz mains driven lamp always flickers at 100 Hz or 120 Hz and
      the device flags it in hardware. Daylight does not flicker at all, so the
      flicker flag alone is the strongest indoor / outdoor criterion.
    - Sunlight contains a large amount of near infrared, most artificial light
      sources contain almost none. The NIR / clear ratio separates the two.
    - The colour ratios tell incandescent light (strong red, strong NIR apart
      from LED and fluorescent light).

  The thresholds below are NOT given by the datasheet. They are placeholders so
  that the sketch runs out of the box. Measure daylight, a fluorescent tube, an
  incandescent bulb and an LED lamp in your own setup and replace them with the
  values printed by this sketch.

  Wiring: see README.md, I2C address 0x59.
*/

#include <Wire.h>
#include <TCS3448.h>

TCS3448 sensor;

// Placeholder thresholds, see the note above.
const float kOutdoorNirMin = 0.20;      // NIR / clear above this is daylight
const float kOutdoorRedMax = 0.50;      // F6 / clear below this is daylight
const float kIndoorBlueMin = 0.35;      // FZ / clear above this is LED light
const float kIndoorRedMin = 0.45;       // F6 / clear above this is incandescent
const uint16_t kDarkClearCounts = 20;   // below this the sensor sees darkness

enum Scene {
  SCENE_DARK,
  SCENE_OUTDOOR_DAYLIGHT,
  SCENE_INDOOR_INCANDESCENT,
  SCENE_INDOOR_LED,
  SCENE_INDOOR_FLUORESCENT
};

float ratioToClear(const uint16_t *channels, TCS3448::Channel channel);
Scene classify(float nirRatio, float blueRatio, float redRatio, bool flicker,
               uint16_t clear);
void printScene(Scene scene, bool flicker);

void setup() {
  Serial.begin(115200);
  while (!Serial) {
  }

  if (!sensor.begin()) {
    Serial.println(F("TCS3448 not found"));
    while (true) {
    }
  }

  // The flicker result is needed for the indoor / outdoor decision, so the
  // flicker configuration has to be written before PON and FDEN are set.
  sensor.setFlickerGain(TCS3448::FD_GAIN_64X);
  sensor.setFlickerIntegrationTime(359);
  sensor.setFlickerEnabled(true);

  // 64x gain and about 27.8 ms integration keep the channels in range for
  // normal room and daylight levels. Switch to a lower gain for direct sun.
  sensor.setChannelMode(TCS3448::MODE_18_CHANNELS);
  sensor.setIntegrationTime(28);
  sensor.setGain(TCS3448::GAIN_64X);
  sensor.startMeasurement();
}

void loop() {
  while (!sensor.isMeasurementReady()) {
    delay(1);
  }

  uint16_t channels[TCS3448_ADC_COUNT];
  if (!sensor.readChannels(channels)) {
    Serial.println(F("I2C read failed"));
    return;
  }

  if (sensor.isDataSaturated()) {
    Serial.println(F("saturated, lower the gain"));
    delay(500);
    return;
  }

  uint16_t clear = channels[TCS3448::CHANNEL_VIS];
  float nirRatio = ratioToClear(channels, TCS3448::CHANNEL_NIR);
  float blueRatio = ratioToClear(channels, TCS3448::CHANNEL_FZ);
  float redRatio = ratioToClear(channels, TCS3448::CHANNEL_F6);

  // The flicker flags are read only and are updated by the device, no clearing
  // is needed for a continuous scan.
  uint8_t fdStatus = sensor.getFlickerStatus();
  bool flickerValid = (fdStatus & TCS3448::FD_VALID) != 0;
  bool flickerSaturated = (fdStatus & TCS3448::FD_SATURATED) != 0;
  bool flicker = flickerValid && !flickerSaturated &&
                 (fdStatus & (TCS3448::FD_100HZ | TCS3448::FD_120HZ)) != 0;

  Scene scene = classify(nirRatio, blueRatio, redRatio, flicker, clear);

  Serial.print(F("clear="));
  Serial.print(clear);
  Serial.print(F("  nir/clear="));
  Serial.print(nirRatio, 3);
  Serial.print(F("  FZ/clear="));
  Serial.print(blueRatio, 3);
  Serial.print(F("  F6/clear="));
  Serial.print(redRatio, 3);
  Serial.print(F("  flicker="));
  Serial.print(flicker ? 100 : 0);
  Serial.print(F("  "));

  printScene(scene, flicker);

  delay(500);
}

float ratioToClear(const uint16_t *channels, TCS3448::Channel channel) {
  uint16_t clear = channels[TCS3448::CHANNEL_VIS];

  if (clear == 0) {
    return 0.0;
  }

  return (float)channels[channel] / clear;
}

Scene classify(float nirRatio, float blueRatio, float redRatio, bool flicker,
               uint16_t clear) {
  if (clear < kDarkClearCounts) {
    return SCENE_DARK;
  }

  // Mains driven lamps flicker, so this branch is indoor by definition.
  if (flicker) {
    if (blueRatio >= kIndoorBlueMin) {
      return SCENE_INDOOR_LED;
    }
    if (redRatio >= kIndoorRedMin) {
      return SCENE_INDOOR_INCANDESCENT;
    }
    return SCENE_INDOOR_FLUORESCENT;
  }

  // No flicker and plenty of near infrared: either daylight or an incandescent
  // lamp running on a flicker free supply, which is told apart by the red end.
  if (nirRatio >= kOutdoorNirMin) {
    if (redRatio >= kOutdoorRedMax) {
      return SCENE_INDOOR_INCANDESCENT;
    }
    return SCENE_OUTDOOR_DAYLIGHT;
  }

  // No flicker and no near infrared: a flicker free LED or fluorescent lamp.
  return SCENE_INDOOR_LED;
}

void printScene(Scene scene, bool flicker) {
  Serial.print(F("mains "));
  Serial.print(flicker ? F("50/60 Hz") : F("none or invalid"));
  Serial.print(F(", scene "));

  switch (scene) {
    case SCENE_DARK:
      Serial.println(F("dark"));
      break;
    case SCENE_OUTDOOR_DAYLIGHT:
      Serial.println(F("outdoor daylight"));
      break;
    case SCENE_INDOOR_INCANDESCENT:
      Serial.println(F("indoor incandescent"));
      break;
    case SCENE_INDOOR_LED:
      Serial.println(F("indoor LED or flicker free lamp"));
      break;
    default:
      Serial.println(F("indoor fluorescent"));
      break;
  }
}
