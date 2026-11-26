/*
  Reflectance

  Measures the colour of a non-emitting object. The LED driven by the TCS3448
  LED driver illuminates the object and the sensor measures the light that
  comes back. The ambient light is measured first with the LED off and
  subtracted, so only the reflected part is left.

  Datasheet DS001121 v2-00:
    table 1  - "Reflective, transmissive and emissive applications"
    8.5      - programmable LED driver
    table 13 - LED current 4 mA .. 258 mA in 2 mA steps
    table 17 - ASTEP resolution
    table 21 - AGAIN gain settings
    table 23 - auto zero of the ALS engines, 15 ms typical

  Result: the spectral reflectance profile of the object relative to its own
  clear channel. That is enough to tell a red, a green, a blue and a white
  object apart, or to decide whether two objects have the same colour. Absolute
  reflectance needs a white reference measurement, see the note at the bottom.

  There is no hardware link between the LED driver and the ADC integration
  window in the datasheet, LED_ACT is a plain on/off bit, so the sketch has to
  sequence the phases in software and wait for one full conversion after every
  LED change.

  Wiring: LED anode to VLED (up to 3.6 V, see the absolute maximum ratings),
  LED cathode to pin LDR (pin 4). Keep the LED and the sensor optically
  separated so that no direct light from the LED reaches the aperture, and aim
  both at the same spot on the object.
*/

#include <Wire.h>
#include <TCS3448.h>

TCS3448 sensor;

// 20 mA is enough for objects a few millimetres away and keeps the LED and the
// supply cool, raise it for more signal or a larger distance.
const uint16_t kLedMilliamps = 20;

// ASTEP 599 is 1.67 ms per step (datasheet table 17). Six steps give about
// 10.0 ms, which is exactly one 100 Hz mains period, so 50 Hz and 60 Hz
// lighting flicker averages out of the measurement.
const uint16_t kAstep = 599;
const uint16_t kIntegrationMillis = 10;

// One LED phase has to cover a full conversion. The 18 channel mode runs three
// conversion cycles, so three integration times plus a margin are used.
const uint16_t kSettleMillis = 3 * kIntegrationMillis + 20;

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
};

const uint8_t kChannelCount = sizeof(kChannelMap) / sizeof(kChannelMap[0]);

void takeReading(bool ledOn, uint16_t *channels);
void printReflectance(const uint16_t *reflected, uint16_t reference);

void setup() {
  Serial.begin(115200);
  while (!Serial) {
  }

  if (!sensor.begin()) {
    Serial.println(F("TCS3448 not found"));
    while (true) {
    }
  }

  if (!sensor.setLedCurrent(kLedMilliamps)) {
    Serial.println(F("LED current out of range"));
  }
  if (!sensor.setAstep(kAstep) ||
      !sensor.setIntegrationTime(kIntegrationMillis)) {
    Serial.println(F("integration time out of range"));
  }

  sensor.setChannelMode(TCS3448::MODE_18_CHANNELS);
  sensor.setGain(TCS3448::GAIN_128X);
  sensor.startMeasurement();
}

void loop() {
  uint16_t ambient[TCS3448_ADC_COUNT];
  uint16_t illuminated[TCS3448_ADC_COUNT];

  takeReading(false, ambient);
  bool ambientSaturated = sensor.isDataSaturated();

  takeReading(true, illuminated);
  bool illuminatedSaturated = sensor.isDataSaturated();

  // Both phases occupy the same range, so either one saturating ruins the
  // subtraction.
  if (ambientSaturated || illuminatedSaturated) {
    Serial.println(F("saturated, lower the gain, the LED current or ATIME"));
    delay(500);
    return;
  }

  uint16_t illuminatedClear = illuminated[TCS3448::CHANNEL_VIS];
  uint16_t ambientClear = ambient[TCS3448::CHANNEL_VIS];

  if (illuminatedClear == 0) {
    Serial.println(F("no light at all, check the LED wiring"));
    delay(500);
    return;
  }

  float ambientShare = (float)ambientClear / illuminatedClear;

  // Only the reflected part is of interest.
  for (uint8_t i = 0; i < TCS3448_ADC_COUNT; i++) {
    illuminated[i] =
        illuminated[i] > ambient[i] ? illuminated[i] - ambient[i] : 0;
  }

  uint16_t reflectedClear = illuminated[TCS3448::CHANNEL_VIS];
  if (reflectedClear == 0) {
    Serial.println(F("no reflected light, move the object closer"));
    delay(500);
    return;
  }

  Serial.print(F("ambient share of clear channel: "));
  Serial.print(ambientShare * 100.0, 1);
  Serial.print(F(" %  reflected clear counts: "));
  Serial.println(reflectedClear);

  if (ambientShare > 0.5) {
    Serial.println(F("ambient light dominates, shield the object"));
  }

  printReflectance(illuminated, reflectedClear);

  delay(500);
}

void takeReading(bool ledOn, uint16_t *channels) {
  sensor.setLedEnabled(ledOn);

  // Give the LED time to settle and the ADC time to finish a full set of
  // conversions in the new lighting condition.
  delay(kSettleMillis);

  sensor.readChannels(channels);
}

// Reflectance relative to the clear channel, so the result does not depend on
// the LED current, the distance or the object brightness.
void printReflectance(const uint16_t *reflected, uint16_t reference) {
  Serial.println(F("channel\tpeak\treflectance rel. clear"));

  for (uint8_t i = 0; i < kChannelCount; i++) {
    Serial.print(kChannelMap[i].name);
    Serial.print('\t');
    Serial.print(kChannelMap[i].wavelength);
    Serial.print('\t');
    Serial.println(100.0 * reflected[kChannelMap[i].channel] / reference, 2);
  }
}

/*
  For an absolute reflectance, take one more reading with a white reference
  (a sheet of white paper is good enough) in place of the object and divide:

      reflectance[ch] = (object_led_on[ch] - object_led_off[ch])
                      / (white_led_on[ch]  - white_led_off[ch])

  That also removes the spectral shape of the LED itself. Without it the numbers
  are relative, which is all that a colour discrimination task needs.
*/
