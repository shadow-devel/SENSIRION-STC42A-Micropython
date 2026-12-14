# STC42A MicroPython Driver

A MicroPython driver for the **Sensirion STC42A** automotive-grade hydrogen
(H₂) thermal-conductivity sensor, targeting the **SEK-STC42A evaluation kit**
over I²C.

The STC42A measures H₂ concentration from **0–40 vol%** with ±(0.4 vol% + 2 %m.v.)
accuracy. The evaluation kit includes an on-board **SHT41A-AD1B** humidity/
temperature sensor, which the STC42A reads autonomously through its own I²C
controller interface to compensate the H₂ reading for absolute humidity.

- Datasheet: Sensirion STC42A datasheet (v1.2, April 2026) — available from the product page below
- Product page: https://sensirion.com/products/catalog/STC42A

---

## Contents

1. [Hardware & Wiring](#hardware--wiring)
2. [Installation](#installation)
3. [Quickstart](#quickstart)
4. [The Measurement Dict](#the-measurement-dict)
5. [API Reference](#api-reference)
   - [Construction & Probing](#construction--probing)
   - [Measurement Control](#measurement-control)
   - [Automatic Compensation (SHT41A-AD1B)](#automatic-compensation-sht41a-ad1b)
   - [Manual Compensation](#manual-compensation)
   - [Low-Power Mode & Alerts](#low-power-mode--alerts)
   - [Calibration (FRC & ASC)](#calibration-frc--asc)
   - [Power & Reset](#power--reset)
   - [Sensor Information](#sensor-information)
   - [Scale Factor](#scale-factor)
6. [Module-Level Functions](#module-level-functions)
7. [Exceptions](#exceptions)
8. [Status Word Reference](#status-word-reference)
9. [Conversion Formulas](#conversion-formulas)
10. [Notes & Gotchas](#notes--gotchas)

---

## Hardware & Wiring

The examples target a **Raspberry Pi Pico** (3.3 V logic, which matches the
STC42A I²C bus directly). Any board with `machine.I2C` works.

| STC42A pin | Signal | Pico pin |
|-----------|--------|----------|
| SDA       | I²C data (target interface) | GP0 (pin 1) |
| SCL       | I²C clock (target interface) | GP1 (pin 2) |
| VDD       | 3.15–5.25 V supply | 3V3(OUT) (pin 36) |
| VSS       | Ground | GND (pin 38) |
| INTR      | Alert interrupt (low-power mode) | GP2 (pin 4, optional) |
| ADDR      | Address select resistor | see below |

**Important wiring notes**

- Place a **100 nF decoupling capacitor** as close to VDD as possible.
- The STC42A target-interface SDA/SCL pins have **no internal pull-ups** — add
  external pull-ups (e.g. 4.7 kΩ to 3.3 V). On the SEK-STC42A eval-kit board these
  are already populated.
- The **I²C bus voltage must not exceed VDD.** Use a 3.3 V board (Pico, ESP32) or
  a level shifter.
- Clock stretching is **not** used; up to 1 MHz is supported.

**I²C address** (set by the ADDR-pin resistor, datasheet §2.6):

| Address | ADDR configuration | Constant |
|---------|--------------------|----------|
| `0x29`  | ADDR to GND (default) | `STC42A_I2C_ADDR_DEFAULT` |
| `0x2A`  | ADDR via 39 kΩ to VDD | `STC42A_I2C_ADDR_39K` |
| `0x2B`  | ADDR via 18 kΩ to VDD | `STC42A_I2C_ADDR_18K` |

---

## Installation

Copy `stc42a.py` to the board's filesystem (e.g. with
[Thonny](https://thonny.org/), `mpremote`, or `rshell`):

```bash
mpremote cp stc42a.py :
```

Then import it:

```python
from machine import I2C, Pin
from stc42a import STC42A

i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100_000)
sensor = STC42A(i2c)
```

The example scripts in `examples/` can be copied alongside `stc42a.py` and run
directly.

---

## Quickstart

Continuous measurement with automatic SHT41A-AD1B compensation:

```python
from machine import I2C, Pin
import time
from stc42a import STC42A, STC42AError, STC42ANoDataError

i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100_000)
sensor = STC42A(i2c)

if not sensor.begin():
    raise RuntimeError("STC42A not found!")

sensor.use_sht_compensation()          # pull RH/T from the on-board SHT41A-AD1B
sensor.start_continuous_measurement(1000)  # 1 sample/second

while True:
    try:
        m = sensor.read_measurement()
    except STC42ANoDataError:
        time.sleep_ms(50)      # no fresh sample yet
        continue
    except STC42AError as exc:
        print("Read error:", exc)
        time.sleep(1)
        continue
    print("H2: %.2f vol%%  T: %.1f C" % (m["h2"], m["temperature"]))
    time.sleep(1)
```

**Expected REPL output:**

```
H2: 0.02 vol%  T: 24.9 C
H2: 0.01 vol%  T: 24.9 C
...
```

---

## The Measurement Dict

[`read_measurement()`](#read_measurement) and
[`measure_single_shot()`](#measure_single_shot) return a `dict`:

| Key | Type | Description |
|-----|------|-------------|
| `"h2"` | `float` | H₂ concentration in **vol%** |
| `"temperature"` | `float` | T used for absolute-humidity compensation in **°C**: the SHT41A-AD1B value, the last `set_temperature()` value, or the internal sensor by default |
| `"humidity"` | `float` | RH used for compensation in **%RH** |
| `"pressure"` | `float` | Pressure used for compensation in **hPa** |
| `"status"` | `int` | Raw status word (see [Status Word Reference](#status-word-reference)) |
| `"scale_factor"` | `float` | Scale factor (SF) as reported. If 0, `h2` was computed with the last known SF |

```python
m = sensor.read_measurement()
# {'h2': 0.02, 'temperature': 24.86, 'humidity': 41.3,
#  'pressure': 1013.0, 'status': 0, 'scale_factor': 40.0}
```

---

## API Reference

> Command methods return `None` and raise an exception on failure (see
> [Exceptions](#exceptions)). Read methods return data or raise.

### Construction & Probing

#### `STC42A(i2c, address=STC42A_I2C_ADDR_DEFAULT)`

Create a driver for the sensor on the given `machine.I2C` bus.

```python
i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100_000)
sensor = STC42A(i2c)                              # 0x29 (default)
sensor2 = STC42A(i2c, address=0x2A)               # alternate address
```

#### `begin()`

```python
begin() -> bool
```

Call this once at start-up. Wakes the sensor, leaves low-power mode and **stops any
running measurement**, then returns `True` if an STC42A responds with the expected
product ID (`0x080301xx`). This lets it find a sensor that kept running through an
MCU-only reset. Never raises.

```python
if not sensor.begin():
    raise RuntimeError("Sensor not detected")
```

> Don't use `raise SystemExit(...)` here: MicroPython does not print its message.

#### `is_connected()`

```python
is_connected() -> bool
```

Same probe without changing the sensor's state. The sensor does not answer it while
measuring or asleep, so it returns `False` then even if the sensor is fine. Never
raises.

---

### Measurement Control

#### `start_continuous_measurement(interval_ms=1000)`

Starts autonomous periodic measurement. `interval_ms` is **1000–65535** ms;
values outside that range are clamped. Configure compensation **before** calling
this. The call blocks for ~80 ms, because the sensor accepts no commands while a
measurement is starting.

```python
sensor.start_continuous_measurement(1000)   # 1 Hz (recommended)
```

> Intervals other than 1000 ms may affect accuracy and/or lifetime (datasheet §2.8).

#### `start_single_measurement()`

Triggers exactly one measurement (argument 0). Data is ready after ~78 ms; read
it with `read_measurement()`. Prefer [`measure_single_shot()`](#measure_single_shot).

#### `measure_single_shot()`

```python
measure_single_shot() -> dict
```

Triggers a single measurement, waits ~80 ms, and returns the decoded
[measurement dict](#the-measurement-dict).

```python
m = sensor.measure_single_shot()
print(m["h2"])      # e.g. 0.03
```

#### `read_measurement()`

```python
read_measurement() -> dict
```

Reads one 6-word (18-byte) frame, verifies each CRC, and returns the decoded
[measurement dict](#the-measurement-dict). Caches the live scale factor.

- **Raises:** `STC42ANoDataError` if no fresh sample is available yet;
  `STC42ACRCError` on a checksum mismatch.

```python
try:
    m = sensor.read_measurement()
except STC42ANoDataError:
    pass    # not ready yet — try again shortly
```

#### `stop_measurement()`

Stops continuous measurement (sensor enters snooze mode).

```python
sensor.stop_measurement()
```

---

### Automatic Compensation (SHT41A-AD1B)

The STC42A reads humidity/temperature itself from the on-board SHT41A-AD1B — the
recommended approach. Configure **before** starting a measurement.

#### `compensate_humidity_with_sht()`

Enables automatic **RH** compensation from the SHT41A-AD1B (command `0x2657`).

#### `compensate_temperature_with_sht()`

Enables automatic **T** compensation from the SHT41A-AD1B (command `0x2628`).
This T is used only for the absolute-humidity calculation.

#### `use_sht_compensation()`

Convenience: enables both RH and T auto-compensation. RH and T must come from the
same source, so prefer this over mixing auto/manual.

```python
sensor.use_sht_compensation()
sensor.start_continuous_measurement(1000)
```

---

### Manual Compensation

Supply RH/T/P yourself instead of using the SHT41A-AD1B. RH and T **must both**
be manual. Update values whenever conditions change.

#### `enable_manual_humidity_compensation()`

Switches to manual RH compensation (default 0 %RH until set; command `0x264A`).

#### `set_humidity(relative_humidity)`

Writes the RH (%RH) used for compensation (command `0xE00B`). NaN or values outside
−6…119 %RH raise `ValueError`; the sensor clips the rest to 0–100 %RH.

```python
sensor.enable_manual_humidity_compensation()
sensor.set_humidity(50.0)     # 50 %RH
```

#### `enable_manual_temperature_compensation()`

Switches to manual T compensation (default: internal T sensor; command `0x2623`).

#### `set_temperature(temperature_c)`

Writes the T (°C) used for the AH calculation (command `0xE000`). NaN or values
outside −45…130 °C raise `ValueError`; the sensor clips the rest to −42.5…+107.5 °C.

```python
sensor.enable_manual_temperature_compensation()
sensor.set_temperature(25.0)  # 25 °C
```

#### `enable_pressure_compensation()`

Enables manual pressure compensation (default 0 hPa; 1013 hPa assumed after
power-up; command `0x2698`).

#### `set_pressure(pressure_hpa)`

Writes the ambient pressure (command `0xE016`). NaN or values outside the valid
**500–1200 hPa** range raise `ValueError` and are not sent. Note the unit: hPa, not Pa.

```python
sensor.enable_pressure_compensation()
sensor.set_pressure(1013)
```

> RH, T and P can be updated at any time during a running measurement; the H₂
> output continues uninterrupted.

---

### Low-Power Mode & Alerts

In low-power mode the sensor samples autonomously at low current and pulls
the **INTR pin LOW** when the concentration crosses a threshold. There is **no
data output** in this mode.

> **Current depends on the sampling interval.** The datasheet gives 7 µA at 0.03 Hz
> (about every 33 s) and 21 µA at 0.1 Hz (every 10 s). The examples sample every
> second, which detects H₂ sooner but uses much more; the datasheet gives no
> low-power figure for 1 Hz.

#### `enable_low_power_mode()`

Enables low-power mode and activates the INTR pin (command `0x3F90`). Start
measuring afterward with `start_continuous_measurement()`.

#### `exit_low_power_mode()`

Leaves low-power mode (command `0x3F11`). The datasheet does not say that this stops
the measurement, so call `stop_measurement()` next: starting, re-arming and
compensation commands are not executed while measuring.

#### `set_alert_upper_threshold(h2_vol_percent)`

Sets the upper H₂ alert threshold in **vol%**. 0 disables the upper test
(command `0x2787`). Values that cannot be encoded (outside about −20…60 vol% at
SF 40) raise `ValueError`.

```python
sensor.set_alert_upper_threshold(2.0)    # alarm above +2 vol% H2
```

#### `set_alert_lower_threshold(h2_vol_percent)`

Sets the lower H₂ alert threshold in **vol%** (may be negative). 0 disables it
(command `0x278C`).

```python
sensor.set_alert_lower_threshold(-1.0)   # alarm below -1 vol% H2
```

#### `disable_alerts()`

Clears both thresholds to `0x0000`, disabling the alarm function.

> The alarm is cleared by issuing a new start-measurement command. All status
> error flags (except the baseline *warning*) also trigger the alarm pin, so check
> `m["status"]` before treating an interrupt as a hydrogen alert.

**INTR pin handling** (see `examples/low_power_alert.py`):

```python
intr = Pin(2, Pin.IN, Pin.PULL_UP)
intr.irq(trigger=Pin.IRQ_FALLING, handler=on_alert)
```

---

### Calibration (FRC & ASC)

#### `perform_forced_recalibration(reference_vol_percent=0.0)`

Corrects the sensor offset to a known reference (typically clean air,
**0 vol% H₂**) after soldering/handling. Write correct RH/T/P and start a
measurement first, with stable ambient conditions. The correction is stored in
EEPROM and survives power cycles (command `0xE01D`). A reference outside 0–40 vol%
raises `ValueError`.

> **⚠ Warning:** Only run this in known hydrogen-free air (or at the stated
> reference). With H₂ present it stores a wrong zero point, and later readings stay
> too low until you recalibrate.

```python
sensor.use_sht_compensation()
sensor.enable_pressure_compensation()
sensor.set_pressure(1013)                  # your actual ambient pressure in hPa
sensor.start_continuous_measurement(1000)
time.sleep_ms(1200)                        # let a measurement complete
sensor.perform_forced_recalibration(0.0)   # declare "this is 0 vol% H2"
```

#### `enable_automatic_self_calibration()`

Enables ASC (the **default**; command `0x3F86`). Recommended when H₂ is absent
most of the time.

#### `disable_automatic_self_calibration()`

Disables ASC (command `0x3F07`). Recommended for a continuous H₂ background.

> The ASC correction is stored in EEPROM and reloaded after reset/power cycle.
> No baselines are written above 85 °C or when any status flag is set.

---

### Power & Reset

#### `enter_sleep_mode()`

Powers the sensor down and clears all register values (command `0x36E0`).

#### `exit_sleep_mode()`

Wakes the sensor and waits ~20 ms until ready (command `0x36F6`). The first I²C
byte wakes the device, so a NACK is expected and ignored. Re-apply configuration
afterward.

```python
sensor.enter_sleep_mode()
# ... later ...
sensor.exit_sleep_mode()
sensor.use_sht_compensation()      # reconfigure after waking
sensor.start_continuous_measurement(1000)
```

#### `soft_reset()`

Resets the sensor to its power-up state via an I²C general call (address `0x00`,
command `0x06`).

> **⚠ Warning:** This is a **general-call** reset — *every* device on the I²C bus
> that supports it will also reset. FRC/ASC EEPROM values are restored; RH/T/P
> return to defaults (0 %RH, internal T, 1013 hPa).

---

### Sensor Information

#### `read_product_info()`

```python
read_product_info() -> (product_number, serial_number)
```

Returns a tuple of the 32-bit product number and 64-bit unique serial number. The
serial number holds **8 ASCII characters**; use `serial_to_str()` to display it.

```python
pn, sn = sensor.read_product_info()
print("0x%x" % pn)   # 0x8030103
print(serial_to_str(sn))   # e.g. 12345678
```

#### `read_product_number()`

```python
read_product_number() -> int
```

Returns just the 32-bit product number (STC42A = `0x08030103`).

#### `read_sht_serial_number()`

```python
read_sht_serial_number() -> int
```

Returns the 32-bit serial number of the on-board SHT41A-AD1B.

```python
print("0x%x" % sensor.read_sht_serial_number())
```

---

### Scale Factor

The **scale factor (SF)** relates raw H₂ ticks to vol%. The sensor reports the
live SF in every frame (`m["scale_factor"]`), and the driver caches it on the
`scale_factor` attribute. The nominal value is **40** and is used for
threshold/FRC conversions until the first measurement is read.

#### `set_scale_factor(sf)` / `scale_factor`

```python
print(sensor.scale_factor)     # 40.0 (default; updated after each read)
sensor.set_scale_factor(40.0)  # override if needed
```

> For the most accurate thresholds, read one measurement (caching the live SF)
> before setting thresholds. FRC to 0 vol% is SF-independent.

---

## Module-Level Functions

These are importable directly from `stc42a` and need no instance:

```python
from stc42a import (crc8, decode_status, serial_to_str,
                    h2_ticks_to_vol_percent, h2_vol_percent_to_ticks,
                    ticks_to_humidity, humidity_to_ticks,
                    ticks_to_temperature, temperature_to_ticks)
```

| Function | Returns | Example (verified vs datasheet) |
|----------|---------|--------------------------------|
| `crc8(data)` | `int` | `crc8(b"\xBE\xEF")` → `0x92` |
| `h2_ticks_to_vol_percent(ticks, sf)` | `float` | `h2_ticks_to_vol_percent(32768, 40)` → `20.0` |
| `h2_vol_percent_to_ticks(vol, sf)` | `int` | `h2_vol_percent_to_ticks(0, 40)` → `16384` |
| `ticks_to_humidity(ticks)` | `float` | `ticks_to_humidity(29360)` → `50.0` |
| `humidity_to_ticks(rh)` | `int` | `humidity_to_ticks(50)` → `29360` |
| `ticks_to_temperature(ticks)` | `float` | `ticks_to_temperature(26214)` → `25.0` |
| `temperature_to_ticks(t)` | `int` | `temperature_to_ticks(25)` → `26214` |
| `serial_to_str(serial)` | `str` | `serial_to_str(0x3132333435363738)` → `'12345678'` |
| `decode_status(status)` | `list[str]` | `decode_status(0x0800)` → `['VDD out of limits ...']` |

```python
from stc42a import decode_status
for message in decode_status(m["status"]):
    print("warning:", message)
```

---

## Exceptions

All inherit from `STC42AError`, so you can catch them broadly or specifically.
Out-of-range or NaN arguments raise the built-in `ValueError` instead.

| Exception | Raised when |
|-----------|-------------|
| `STC42AError` | Base class for all driver errors |
| `STC42AI2CError` | A command write was not acknowledged (NACK) / bus error |
| `STC42ACRCError` | A received data word failed its CRC-8 check |
| `STC42ANoDataError` | A read returned no data (no sample ready, or no response) |

```python
from stc42a import STC42AError, STC42ANoDataError

try:
    m = sensor.read_measurement()
except STC42ANoDataError:
    ...   # sample not ready yet
except STC42AError as exc:
    print("sensor error:", exc)
```

---

## Status Word Reference

`m["status"]` is a 16-bit int; bits 8–15 carry health/quality flags (datasheet
§3.4.2). Test them with the module constants, or use `decode_status()`.

| Constant | Bit | Meaning |
|----------|-----|---------|
| `STATUS_SHT_COMM_ERROR` | 8 | I²C communication error with SHT41A-AD1B |
| `STATUS_RANGE_ERROR` | 9 | T, dew point, or P outside specified range |
| `STATUS_MEAS_ERROR` | 10 | Measurement error limit (< −10 %) |
| `STATUS_VDD_ERROR` | 11 | VDD outside limits (<2.9 V / >5.5 V) |
| `STATUS_NO_BASELINE` | 12 | No baseline found; ASC disabled — try FRC |
| `STATUS_MEMORY_ERROR` | 13 | EEPROM error; ASC & FRC disabled |
| `STATUS_BASELINE_ERROR` | 14 | Baseline outside error limits — replace sensor |
| `STATUS_BASELINE_WARN` | 15 | Baseline outside warning limits — replace soon |

`STATUS_ERROR_MASK` combines all of the above **except** the baseline *warning*.

```python
from stc42a import STATUS_ERROR_MASK, STATUS_VDD_ERROR

if m["status"] & STATUS_ERROR_MASK:
    print("Reading may be unreliable")
if m["status"] & STATUS_VDD_ERROR:
    print("Check supply voltage")
```

---

## Conversion Formulas

(Datasheet §3.5. `SF` = scale factor, nominally 40.)

| Signal | Output (ticks → value) | Input (value → ticks) |
|--------|------------------------|------------------------|
| H₂ [vol%] | `(ticks − 2¹⁴) / 2¹⁵ · SF` | `value · 2¹⁵ / SF + 2¹⁴` |
| RH [%RH] | `125 · ticks / (2¹⁶−1) − 6` | `(value + 6)(2¹⁶−1) / 125` |
| T [°C] | `175 · ticks / (2¹⁶−1) − 45` | `(value + 45)(2¹⁶−1) / 175` |
| P [hPa] | `ticks` | `value` (tick == hPa) |

**Data framing:** all words are 16-bit, MSB first, each followed by a CRC-8 byte
(poly `0x31`, init `0xFF`, no reflection, final XOR `0x00`). The driver adds the
CRC to written arguments and verifies it on reads.

The `read_measurement` frame is 6 words in order: **gas concentration,
temperature, relative humidity, pressure, status, scale factor.**

---

## Notes & Gotchas

- **Configure compensation before starting a measurement.** RH/T/P set the
  baseline for the H₂ calculation.
- **`read_measurement()` raises `STC42ANoDataError` until a sample is ready.**
  In continuous mode at 1 Hz, catch it and retry, or pace your loop to the
  interval. This is normal for up to a few intervals. If it lasts longer, treat it
  as a fault: the sensor has probably reset, so configure compensation and start
  again (see `examples/continuous.py`).
- **First reading after power-up:** RH defaults to 0 %RH and P to 1013 hPa. For
  spec accuracy, configure compensation (and run an FRC in clean air after
  soldering) before trusting the H₂ value.
- **`soft_reset()` resets every general-call device on the bus** — use with care
  on shared buses; prefer power-cycling or sleep/wake for a single device.
- **This product is not a safety or emergency-stop device** (datasheet "Important
  Notices"). Do not use it where failure could cause injury.

---

## License

MIT. The STC42A and SHT41A-AD1B are products of Sensirion AG; this is an
independent, unofficial driver.
