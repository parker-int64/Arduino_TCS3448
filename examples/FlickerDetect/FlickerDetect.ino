/*
  FlickerDetect

  Flags 50 Hz and 60 Hz mains flicker. The datasheet lists this as the
  flicker detection channel that "can automatically flag ambient light flicker
  at 50/60 Hz", so the host does not have to run a spectrum analysis: the
  device reports the two frequencies directly in FD_STATUS.

  A 50 Hz mains produces 100 Hz light flicker, a 60 Hz mains produces 120 Hz.

  Datasheet DS001121 v2-00:
    1.1      - integrated flicker detection channel
    1.2      - ambient light flicker calculation
    table 19 - FD_TIME, must not change while FDEN and PON are both set
    table 20 - FD_GAIN
    table 39 - FD_STATUS
    table 47 - FD occupies ADC5 in the ALS cycle

  Wiring: see README.md, I2C address 0x59.
*/

#include <Wire.h>
#include <TCS3448.h>

TCS3448 sensor;

void setup() {
  Serial.begin(115200);
  while (!Serial) {
  }

  if (!sensor.begin()) {
    Serial.println(F("TCS3448 not found"));
    while (true) {
    }
  }

  // 64x is the flicker gain used for the responsivity measurement of the
  // datasheet, table 6.
  sensor.setFlickerGain(TCS3448::FD_GAIN_64X);

  // FD_TIME is an 11 bit field with a resolution of 2.78 us. 359 is the reset
  // default and gives an integration window of about 998 us.
  // It must be written while FDEN and PON are not both set, table 19.
  if (!sensor.setFlickerIntegrationTime(359)) {
    Serial.println(F("cannot set FD_TIME, power down first"));
  }

  sensor.setFlickerEnabled(true);

  // Flicker detection runs on ADC5 as part of the ALS cycle, so the ALS engine
  // has to be started as well. Fewer channels per cycle means a faster update
  // rate, so the 6 channel mode is used here. AGAIN and ATIME belong to the ALS
  // channels and do not affect the flicker measurement, which has its own gain
  // and integration time.
  sensor.setChannelMode(TCS3448::MODE_6_CHANNELS);
  sensor.setIntegrationTime(28);
  sensor.setGain(TCS3448::GAIN_128X);
  sensor.startMeasurement();

  Serial.print(F("FD_TIME = "));
  Serial.println(sensor.getFlickerIntegrationTime());
}

void loop() {
  uint8_t status = sensor.getFlickerStatus();

  Serial.print(F("FD_STATUS = 0x"));
  Serial.print(status, HEX);

  if ((status & TCS3448::FD_VALID) == 0) {
    Serial.println(F("  measurement pending"));
    delay(20);
    return;
  }

  if ((status & TCS3448::FD_SATURATED) != 0) {
    Serial.println(F("  saturated, use a lower FD_GAIN"));
    sensor.clearFlickerStatus();
    delay(200);
    return;
  }

  if ((status & TCS3448::FD_120HZ) != 0) {
    Serial.println(F("  120 Hz flicker, 60 Hz mains"));
  } else if ((status & TCS3448::FD_100HZ) != 0) {
    Serial.println(F("  100 Hz flicker, 50 Hz mains"));
  } else {
    Serial.println(F("  no flicker"));
  }

  // The two flicker flags are read only, but FD_MEASUREMENT_VALID has to be
  // cleared so that the next loop iteration reports a fresh measurement.
  sensor.clearFlickerStatus();

  delay(200);
}
