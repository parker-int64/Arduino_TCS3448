# TCS3448

Arduino driver for the ams OSRAM **TCS3448** 14-channel multi-spectral ambient
light sensor.

- 14 channels: 11 visible channels (F1, F2, F3, F4, F5, F6, F7, F8, FZ, FY, FXL)
  plus NIR, VIS/CLEAR and flicker detection (FD)
- Six 16-bit ADCs with up to 18 result registers (ADATA0…ADATA17)
- I²C slave address `0x59`, standard and fast mode, up to 1 MHz (datasheet table 9)
- Programmable gain 0.5x … 2048x, integration time `(ATIME+1) × (ASTEP+1) × 2.78 µs`
- ALS threshold interrupt, interrupt persistence (APERS), sleep-after-interrupt
- 50/60 Hz flicker detection channel
- 256 byte FIFO (128 entries of 16 bits)
- Programmable LED driver and GPIO

## Wiring

| TCS3448 pin | Connect to |
| --- | --- |
| 1 VDD | 1.8 V (1.7 … 1.98 V) |
| 2 SCL | MCU SCL, pulled up to 1.2 V or 1.8 V |
| 3 GND | GND |
| 4 LDR | external LED cathode, leave open when unused |
| 5 PGND | GND |
| 6 GPIO | **must** be tied to GND or to VDD / the bus supply, never left floating |
| 7 INT | MCU interrupt input, open drain active low, pulled up to 1.8 V, leave unconnected when unused |
| 8 SDA | MCU SDA, pulled up to 1.2 V or 1.8 V |

The GPIO pin is sampled once, **600 µs** after every power on reset, to select
the SCL/SDA I/O voltage: above 1.5 V (±0.15 V) selects 1.8 V, below selects
1.2 V (datasheet section 9.6). The pin must therefore never float; tying it to
GND fixes the bus at 1.2 V.

## Installation

Copy the whole `ams-tcs3448` folder into the Arduino `libraries` directory, or
use "Sketch → Include Library → Add .ZIP Library". The library follows the
Arduino 1.5 library specification (`library.properties` + `src/`).

## Quick start

```cpp
#include <Wire.h>
#include <TCS3448.h>

TCS3448 sensor;
uint16_t channels[TCS3448_ADC_COUNT];

void setup() {
  Serial.begin(115200);

  if (!sensor.begin()) {
    Serial.println("TCS3448 not found");
    while (true) {}
  }

  sensor.setGain(TCS3448::GAIN_128X);          // AGAIN = 8
  sensor.setIntegrationTime(28);               // about 27.8 ms
  sensor.setChannelMode(TCS3448::MODE_18_CHANNELS);
  sensor.startMeasurement();
}

void loop() {
  while (!sensor.isMeasurementReady()) {}

  if (sensor.readChannels(channels)) {
    Serial.println(channels[TCS3448::CHANNEL_F1]);
    Serial.println(channels[TCS3448::CHANNEL_NIR]);
    Serial.println(channels[TCS3448::CHANNEL_VIS]);
  }
}
```

## Examples

| Example | What it does | Datasheet application |
| --- | --- | --- |
| `examples/AmbientLight` | Reads the 14 channels, prints the raw counts and the spectral profile normalised to the clear channel, and auto ranges the gain from the ASTATUS saturation flag | section 1.2 "camera enhancement" (AWB / light source ID / exposure) |
| `examples/FlickerDetect` | Enables the flicker channel and reads the 100 Hz / 120 Hz flags directly | section 1.2 "ambient light flicker" |
| `examples/LightSourceScan` | Combines the spectral features with the flicker flag to decide indoor / outdoor and the light source class | table 1 "emissive applications", section 1.2 "light source ID" |
| `examples/Reflectance` | LED illumination with ambient background subtraction, giving the relative reflectance spectrum of an object | table 1 "reflective applications", section 8.5 LED driver |

## Application notes

| Application | Datasheet support | Recommendation |
| --- | --- | --- |
| 50/60 Hz flicker detection | Decided in hardware, `FD_STATUS` reports the 100/120 Hz flags | **First choice**, no calibration, works out of the box |
| Indoor / outdoor decision | Flicker flag (mains lighting always flickers) plus NIR/clear ratio (daylight carries a lot of near infrared) | **Feasible**, thresholds must be measured, `LightSourceScan` shows the decision tree |
| Emissive object identification (light source ID) | 14 channel spectral fingerprint, table 5 peak wavelengths | **Feasible**, separates broad spectral classes only, thresholds must be measured |
| Reflective object colour | Explicitly listed in table 1, LED driver 4…258 mA in 2 mA steps | **Feasible but relative colour only**, needs on/off subtraction and a white reference |
| Spectral profile / light source classification | 14 channels plus the table 5 peak wavelengths, ratio features are complete | **Worth doing**, use ratios as features |
| Camera enhancement: auto exposure / gain | `ASTATUS` saturation flag and the full scale formula are complete | **Worth doing**, the auto ranging loop closes directly |
| AWB gain coefficients | Needs a reference white source and unit to unit consistency data | Needs calibration, not given by the datasheet |
| Absolute illuminance (lux) | The datasheet only gives the single wavelength irradiance responsivity of table 6 | Needs calibration plus a CIE photopic integral, not derivable from the datasheet |
| Colour temperature (CCT) | Needs the full spectral response curve, the datasheet only gives peak and FWHM | Needs manufacturer calibration coefficients |

> Reflective measurement has three constraints the datasheet does not cover and
> that have to be handled by the application:
> `LED_ACT` is a plain on/off bit, there is no hardware link that pulses the LED
> inside the ADC integration window; the 37° half cone angle of the sensor is
> very wide, so direct light from the LED has to be optically isolated from the
> aperture; a single colour LED suffers from metamerism, use a white LED to
> judge colour.

## Channels and ADATA index

The device converts six ADCs (CH0…CH5) per integration cycle and, in 18 channel
mode, runs three cycles and stores the results in ADATA0…ADATA17
(0x95…0xB8, datasheet table 47):

| Cycle | ADATA index | Channels |
| --- | --- | --- |
| 1 | 0 … 5 | FZ, FY, FXL, NIR, VIS, FD |
| 2 | 6 … 11 | F2, F3, F4, F6, VIS, FD |
| 3 | 12 … 17 | F1, F7, F8, F5, VIS, FD |

The `TCS3448::Channel` enumerator values are exactly the ADATA index of the
table above, so `channels[TCS3448::CHANNEL_F1]` works directly. VIS and FD are
measured in every cycle and the enumerators refer to the first result.
`MODE_6_CHANNELS` provides cycle 1 only, `MODE_12_CHANNELS` provides cycles 1
and 2.

| Channel | Typical peak wavelength | Channel | Typical peak wavelength |
| --- | --- | --- | --- |
| F1 | 407 nm | F6 | 636 nm |
| F2 | 424 nm | F7 | 687 nm |
| F3 | 473 nm | F8 | 748 nm |
| F4 | 516 nm | FZ | 450 nm |
| F5 | 546 nm | FY | 560 nm |
| NIR | 855 nm | FXL | 596 nm |

(datasheet table 5)

## API

Every setter returns `bool`: `false` means the I²C transfer failed or the value
is outside the range the datasheet allows.

### Initialisation

| Method | Description |
| --- | --- |
| `begin()` | Starts `Wire`, waits 600 µs and checks that the ID reads `0x81` |
| `reset()` | Writes CONTROL.SW_RESET, waits and re-checks the ID |
| `isConnected()` | Reads the ID register and compares it |

### Identification

| Method | Register |
| --- | --- |
| `getPartId()` | 0x5A, always `0x81` |
| `getRevisionId()` | 0x59, lower 3 bits |
| `getAuxId()` | 0x58, lower 4 bits |

### Power and measurement

| Method | Description |
| --- | --- |
| `setPowerOn(bool)` | ENABLE.PON (0x80 bit0) |
| `setAlsEnabled(bool)` | ENABLE.ALS_EN (bit1) |
| `setWaitEnabled(bool)` | ENABLE.WEN (bit3) |
| `startMeasurement()` | PON = 1, then ALS_EN = 1 |
| `stopMeasurement()` | ALS_EN = 0 |
| `isMeasurementReady()` | STATUS2.AVALID (0x90 bit6) |
| `setLowPowerIdle(bool)` | CFG0.LOW_POWER (0xBF bit5) |

### Integration and wait time

| Method | Description |
| --- | --- |
| `setIntegrationTime(ms)` | Computes ATIME for the current ASTEP, nearest achievable value, 12800 ms maximum |
| `getIntegrationTimeMicros()` | `(ATIME+1) × (ASTEP+1) × 2.78 µs` |
| `setAtime(v)` / `getAtime()` | ATIME (0x81) |
| `setAstep(v)` / `getAstep()` | ASTEP (0xD4/0xD5), `0xFFFF` is reserved |
| `getFullScale()` | ADC full scale, `(ATIME+1) × (ASTEP+1)`, capped at 65535 |
| `setWaitTime(v)` / `getWaitTime()` | WTIME (0x83), waits `2.78 ms × (v+1)` |
| `setWaitLong(bool)` | CFG0.WLONG, multiplies WTIME by 16 |

ATIME and ASTEP must not both be zero. The reset defaults are ASTEP = 999
(2.78 ms per step) and ATIME = 0, so the device starts with an integration time
of 2.78 ms. For a finer granularity call `setAstep()` first, for example
`setAstep(599)` gives 1.67 ms per step.

### Gain and channel mode

| Method | Description |
| --- | --- |
| `setGain(TCS3448::Gain)` / `getGain()` | CFG1.AGAIN[4:0] (0xC6), 0.5x…2048x |
| `setChannelMode(...)` / `getChannelMode()` | CFG20.auto_smux (0xD6), 6/12/18 channels |

`auto_smux` should only be changed before a measurement is started.

### Reading data

| Method | Description |
| --- | --- |
| `readChannels(uint16_t *channels)` | Reads ASTATUS (0x94) first, which latches all 36 data bytes, then ADATA0…ADATA17 |
| `isDataSaturated()` | ASTATUS.ASAT_STATUS of that data set |
| `getDataGain()` | ASTATUS.AGAIN_STATUS of that data set |

`readChannels()` reads in bursts of eight channels so that the low byte first
latching of the 16-bit fields holds on every core. When saturation is reported,
discard the result and reduce the gain or the integration time.

### Status and interrupts

| Method | Description |
| --- | --- |
| `getStatus()` … `getStatus5()` | 0x93, 0x90, 0x91, 0xBC, 0xBB |
| `clearInterrupts()` | Reads STATUS and writes it back unchanged (write 1 to clear) |
| `setInterruptThresholds(low, high)` | Writes 0x84…0x87 in one transaction |
| `setInterruptLowThreshold(v)` / `setInterruptHighThreshold(v)` | Writes a single threshold pair |
| `setInterruptPersistence(apers)` | PERS.APERS[3:0] (0xCF) |
| `setInterruptChannel(ch)` | CFG12.ALS_TH_CH[2:0] (0x66, needs bank 1) |
| `setAlsInterruptEnabled(bool)` | INTENAB.ALS_IEN (0xF9 bit3) |
| `setFifoInterruptEnabled(bool)` | INTENAB.F_IEN (bit2) |
| `setSaturationInterruptEnabled(bool)` | INTENAB.ASIEN (bit7) |
| `setSystemInterruptEnabled(bool)` | INTENAB.SIEN (bit0) |
| `setSleepAfterInterrupt(bool)` | CFG3.SAI (0xC7 bit4) |
| `clearSleepAfterInterrupt()` | CONTROL.CLEAR_SAI_ACT (0xFA bit0) |

### Flicker detection

| Method | Description |
| --- | --- |
| `setFlickerEnabled(bool)` | ENABLE.FDEN (0x80 bit6) |
| `setFlickerGain(TCS3448::FlickerGain)` | FD_TIME_2.FD_GAIN[7:3] (0xE2) |
| `setFlickerIntegrationTime(v)` | FD_TIME[10:0], `v × 2.78 µs` |
| `getFlickerIntegrationTime()` | Reads FD_TIME back |
| `getFlickerStatus()` | FD_STATUS (0xE3) |
| `isFlickerDetected(100 / 120)` | Whether flicker was detected at that frequency |
| `clearFlickerStatus()` | Write 1 to clear the clearable bits of FD_STATUS |

FD_TIME must not be changed while FDEN = 1 and PON = 1; in that state
`setFlickerIntegrationTime()` returns `false` (datasheet table 19).

The bits of FD_STATUS are available as `TCS3448::FlickerStatus`: `FD_VALID`,
`FD_SATURATED`, `FD_120HZ_VALID`, `FD_100HZ_VALID`, `FD_120HZ`, `FD_100HZ`.

### FIFO

| Method | Description |
| --- | --- |
| `setFifoWriteMask(mask)` | FIFO_MAP (0xFC), bit1…bit6 = CH0…CH5, bit0 = ASTATUS |
| `setFifoThreshold(1/4/8/16)` | CFG8.FIFO_TH[7:6] (0xC9) |
| `getFifoLevel()` | FIFO_LVL (0xFD), 0…128 |
| `readFifo(entries, count)` | Reads `count` 16-bit entries starting at 0xFE |
| `clearFifo()` | CONTROL.FIFO_CLR |

### LED driver and GPIO

| Method | Description |
| --- | --- |
| `setLedEnabled(bool)` | LED.LED_ACT (0xCD bit7) |
| `setLedDriveCurrent(code)` | LED.LED_DRIVE[6:0], `4 mA + 2 mA × code` |
| `setLedCurrent(mA)` | 4…258 mA, must be an even number |
| `setGpioInverted(bool)` | GPIO.GPIO_INV (0x6B bit3) |
| `setGpioInputEnabled(bool)` | GPIO.GPIO_IN_EN (bit2) |
| `setGpioOutput(bool)` | GPIO.GPIO_OUT (bit1) |
| `readGpio()` | GPIO.GPIO_IN (bit0, needs bank 1) |

### Raw register access

| Method | Description |
| --- | --- |
| `readRegister(reg, &value)` | Selects the register bank automatically |
| `writeRegister(reg, value)` | Selects the register bank automatically and keeps the CFG0 shadow in sync |

## Implementation notes

- **Register bank**: registers below 0x80 are only reachable with
  CFG0.REG_BANK = 1. The driver switches the bank according to the target
  address and keeps a shadow of CFG0 so that `LOW_POWER` and `WLONG` are never
  clobbered.
- **16-bit fields**: the low byte has to be read or written first and the high
  byte immediately afterwards. The ALS thresholds and ASTEP are transferred in
  a single burst.
- **Reserved bits**: the datasheet requires reserved bits to stay unchanged, so
  every register that contains reserved bits is modified with a
  read-modify-write.
- **Power on timing**: no I²C traffic during the first 600 µs after power on
  (GPIO voltage scan) and initialisation finishes about 300 µs after that;
  `begin()` and `reset()` honour both delays.
- **I²C burst length**: single transfers are capped at 32 bytes to stay within
  the AVR TWI buffer.

## References

- TCS3448 [datasheet](https://look.ams-osram.com/asset/f9d3e1e5-ccd8-40d7-9fd6-8c177de38f03/TCS3448-14-Channel-multi-spectral-sensor.pdf) DS001121 v2-00, 2026-Jun-03, ams-OSRAM AG
- Arduino Library Specification 1.5
- Arduino Writing Style Guide / Library Style Guide
