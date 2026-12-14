"""
stc42a.py - MicroPython driver for the Sensirion STC42A hydrogen (H2) sensor.

The STC42A is an automotive-grade thermal-conductivity hydrogen sensor with a
digital I2C interface. This driver targets the SEK-STC42A evaluation kit, which
pairs an STC42A with an on-board SHT41A-AD1B humidity/temperature sensor for
automatic absolute-humidity compensation.

Datasheet: TC_DS_STC42A_D1.pdf (Version 1.2, April 2026).

Bus: I2C up to 1 MHz (Standard / Fast / Fast-mode Plus). Clock stretching is
     NOT used. Data is transferred as 16-bit words, MSB first, each followed by
     a CRC-8 byte.

Typical use (Raspberry Pi Pico):

    import time
    from machine import I2C, Pin
    from stc42a import STC42A

    i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100_000)
    sensor = STC42A(i2c)
    if not sensor.begin():
        raise RuntimeError("STC42A not found")
    sensor.use_sht_compensation()
    sensor.start_continuous_measurement(1000)
    time.sleep_ms(1100)  # wait for the first sample
    m = sensor.read_measurement()
    print(m["h2"], "vol%")

Licensed under the MIT License.
"""

import time

# sleep_ms exists on MicroPython; fall back to time.sleep on CPython (for tests).
try:
    _sleep_ms = time.sleep_ms
except AttributeError:  # pragma: no cover - CPython only
    def _sleep_ms(ms):
        time.sleep(ms / 1000.0)


# --- I2C addresses (set by the ADDR-pin resistor on the sensor) ---
STC42A_I2C_ADDR_DEFAULT = 0x29  # ADDR to GND (factory default)
STC42A_I2C_ADDR_39K = 0x2A      # ADDR via 39 kOhm to VDD
STC42A_I2C_ADDR_18K = 0x2B      # ADDR via 18 kOhm to VDD

# Nominal scale factor used until the first measurement reports the live value.
DEFAULT_SCALE_FACTOR = 40.0

# Expected 24-bit product identifier (low byte is a revision and is ignored).
PRODUCT_ID = 0x080301

# --- Status-word bit masks (word index 4 of the measurement frame) ---
STATUS_SHT_COMM_ERROR = 1 << 8   # I2C error with SHT41A-AD1B
STATUS_RANGE_ERROR = 1 << 9      # T, dew point or P out of range
STATUS_MEAS_ERROR = 1 << 10      # measurement error limit (< -10%)
STATUS_VDD_ERROR = 1 << 11       # VDD out of limits (<2.9 V / >5.5 V)
STATUS_NO_BASELINE = 1 << 12     # no baseline found; ASC disabled
STATUS_MEMORY_ERROR = 1 << 13    # EEPROM error; ASC & FRC disabled
STATUS_BASELINE_ERROR = 1 << 14  # baseline outside error limits
STATUS_BASELINE_WARN = 1 << 15   # baseline outside warning limits

# Any of these (except the baseline *warning*) means the H2 reading may be
# unreliable and will also trigger the low-power alert pin.
STATUS_ERROR_MASK = (
    STATUS_SHT_COMM_ERROR | STATUS_RANGE_ERROR | STATUS_MEAS_ERROR |
    STATUS_VDD_ERROR | STATUS_NO_BASELINE | STATUS_MEMORY_ERROR |
    STATUS_BASELINE_ERROR
)

# Human-readable descriptions for each status bit.
_STATUS_MESSAGES = (
    (STATUS_SHT_COMM_ERROR, "SHT41A-AD1B I2C communication error"),
    (STATUS_RANGE_ERROR, "T / dew point / P out of specified range"),
    (STATUS_MEAS_ERROR, "measurement error limit (< -10%)"),
    (STATUS_VDD_ERROR, "VDD out of limits (<2.9 V / >5.5 V)"),
    (STATUS_NO_BASELINE, "no baseline found (ASC disabled; attempt FRC)"),
    (STATUS_MEMORY_ERROR, "EEPROM/memory error (ASC & FRC disabled)"),
    (STATUS_BASELINE_ERROR, "baseline outside error limits (replace sensor)"),
    (STATUS_BASELINE_WARN, "baseline outside warning limits (replace soon)"),
)


# --- Command codes (datasheet Table 12) ---
_CMD_START_MEASUREMENT = 0x2152
_CMD_READ_MEASUREMENT = 0xEC05
_CMD_STOP_MEASUREMENT = 0x3FF9
_CMD_ENABLE_LOW_POWER = 0x3F90
_CMD_SET_ALERT_UPPER = 0x2787
_CMD_SET_ALERT_LOWER = 0x278C
_CMD_EXIT_LOW_POWER = 0x3F11
_CMD_COMPENSATE_RH_WITH_SHT = 0x2657
_CMD_COMPENSATE_T_WITH_SHT = 0x2628
_CMD_ENABLE_MANUAL_RH = 0x264A
_CMD_SET_HUMIDITY = 0xE00B
_CMD_ENABLE_MANUAL_T = 0x2623
_CMD_SET_TEMPERATURE = 0xE000
_CMD_ENABLE_PRESSURE = 0x2698
_CMD_SET_PRESSURE = 0xE016
_CMD_FORCED_RECALIBRATION = 0xE01D
_CMD_ENABLE_ASC = 0x3F86
_CMD_DISABLE_ASC = 0x3F07
_CMD_ENTER_SLEEP = 0x36E0
_CMD_EXIT_SLEEP = 0x36F6
_CMD_READ_PRODUCT_INFO = 0x365B
_CMD_GET_SHT_SERIAL = 0x2A01

_GENERAL_CALL_ADDRESS = 0x00
_SOFT_RESET_COMMAND = 0x06

# The sensor only ACKs again once the previous command has finished (Section
# 3.2). Most commands take < 1 ms (Table 12); starting a measurement ~78 ms.
_COMMAND_TIME_MS = 1
_MEASUREMENT_TIME_MS = 80


class STC42AError(Exception):
    """Base class for all STC42A driver errors."""


class STC42AI2CError(STC42AError):
    """An I2C write was not acknowledged, or the bus failed."""


class STC42ACRCError(STC42AError):
    """A received data word failed its CRC-8 check."""


class STC42ANoDataError(STC42AError):
    """A read returned no data (no sample ready yet, or no response)."""


def crc8(data):
    """CRC-8 over an iterable of bytes (poly 0x31, init 0xFF, no reflection)."""
    crc = 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x31) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


# --- Conversion helpers (datasheet Section 3.5) ---
def h2_ticks_to_vol_percent(ticks, sf):
    """Convert a raw H2 output word to vol% using scale factor sf."""
    return (ticks - 16384.0) / 32768.0 * sf


def h2_vol_percent_to_ticks(vol_percent, sf):
    """Convert an H2 vol% value (threshold/FRC) to a raw input word."""
    if sf == 0:
        sf = DEFAULT_SCALE_FACTOR
    ticks = int(round(vol_percent * 32768.0 / sf + 16384.0))
    return max(0, min(65535, ticks))


def ticks_to_humidity(ticks):
    """Convert a raw RH word to %RH."""
    return 125.0 * ticks / 65535.0 - 6.0


def humidity_to_ticks(relative_humidity):
    """Convert a %RH value to a raw RH input word."""
    ticks = int(round((relative_humidity + 6.0) * 65535.0 / 125.0))
    return max(0, min(65535, ticks))


def ticks_to_temperature(ticks):
    """Convert a raw temperature word to degC."""
    return 175.0 * ticks / 65535.0 - 45.0


def temperature_to_ticks(temperature_c):
    """Convert a degC value to a raw temperature input word."""
    ticks = int(round((temperature_c + 45.0) * 65535.0 / 175.0))
    return max(0, min(65535, ticks))


def serial_to_str(serial_number):
    """Convert the 64-bit STC42A serial number to its ASCII text."""
    chars = [(serial_number >> shift) & 0xFF for shift in range(56, -1, -8)]
    return "".join(chr(c) if 32 <= c < 127 else "?" for c in chars if c)


def _check_range(name, value, low, high):
    """Raise ValueError unless low <= value <= high (NaN always fails)."""
    if not low <= value <= high:
        raise ValueError("%s out of range (%s..%s): %s" % (name, low, high, value))


def decode_status(status):
    """Return a list of human-readable strings for the set status-word flags."""
    return [msg for mask, msg in _STATUS_MESSAGES if status & mask]


class STC42A:
    """Driver for a single STC42A sensor on a machine.I2C bus."""

    def __init__(self, i2c, address=STC42A_I2C_ADDR_DEFAULT):
        """i2c: a machine.I2C instance. address: 7-bit I2C address (0x29 default)."""
        self.i2c = i2c
        self.address = address
        self.scale_factor = DEFAULT_SCALE_FACTOR

    # ----- probing -----
    def begin(self):
        """Bring the sensor to a known idle state and probe it.

        Wakes the sensor, leaves low-power mode and stops any running measurement
        (it may still be running after an MCU-only reset). Returns True if an
        STC42A responds with the expected product ID.
        """
        self.exit_sleep_mode()
        for command in (self.exit_low_power_mode, self.stop_measurement):
            try:
                command()
            except STC42AError:
                pass  # the probe below decides
        return self.is_connected()

    def is_connected(self):
        """Return True if an idle STC42A responds with the expected product ID.

        The sensor does not answer this while measuring or asleep, so use begin()
        at start-up.
        """
        try:
            return (self.read_product_number() >> 8) == PRODUCT_ID
        except STC42AError:
            return False

    # ----- measurement control (Sections 3.4.1 - 3.4.3) -----
    def start_continuous_measurement(self, interval_ms=1000):
        """Start continuous measurement. interval_ms is 1000..65535 (clamped)."""
        interval_ms = max(1000, min(65535, int(interval_ms)))
        self._send_command_arg(_CMD_START_MEASUREMENT, interval_ms)
        _sleep_ms(_MEASUREMENT_TIME_MS)  # no commands are accepted while starting

    def start_single_measurement(self):
        """Trigger one measurement (argument 0). Data is ready after ~78 ms."""
        self._send_command_arg(_CMD_START_MEASUREMENT, 0)

    def measure_single_shot(self):
        """Trigger one measurement, wait ~78 ms, and return the decoded result."""
        self.start_single_measurement()
        _sleep_ms(_MEASUREMENT_TIME_MS)
        return self.read_measurement()

    def read_measurement(self):
        """Read and decode the latest measurement frame.

        Returns a dict with keys: h2 (vol%), temperature (degC), humidity (%RH),
        pressure (hPa), status (int), scale_factor (float).
        temperature is the T used for absolute-humidity compensation: the SHT
        value, the last set_temperature() value, or (default) the internal sensor.
        scale_factor is as reported; if 0, h2 uses the last known value instead.
        Raises STC42ANoDataError if no fresh sample is available.
        """
        w = self._read_command(_CMD_READ_MEASUREMENT, 6, 2)
        sf_raw = w[5] & 0x0FFF  # SF carried in bits 0..11
        sf = float(sf_raw) if sf_raw else self.scale_factor
        self.scale_factor = sf  # cache live SF for later input conversions
        return {
            "h2": h2_ticks_to_vol_percent(w[0], sf),
            "temperature": ticks_to_temperature(w[1]),
            "humidity": ticks_to_humidity(w[2]),
            "pressure": float(w[3]),
            "status": w[4],
            "scale_factor": float(sf_raw),
        }

    def stop_measurement(self):
        """Stop continuous measurement (sensor enters snooze mode)."""
        self._send_command(_CMD_STOP_MEASUREMENT)

    # ----- automatic compensation via SHT41A-AD1B (Section 3.4.5) -----
    def compensate_humidity_with_sht(self):
        """Pull RH for compensation from the on-board SHT41A-AD1B."""
        self._send_command(_CMD_COMPENSATE_RH_WITH_SHT)

    def compensate_temperature_with_sht(self):
        """Pull T (for AH calculation) from the on-board SHT41A-AD1B."""
        self._send_command(_CMD_COMPENSATE_T_WITH_SHT)

    def use_sht_compensation(self):
        """Enable automatic RH and T compensation from the SHT41A-AD1B."""
        self.compensate_humidity_with_sht()
        self.compensate_temperature_with_sht()

    # ----- manual compensation (Sections 3.4.5 / 3.4.6) -----
    def enable_manual_humidity_compensation(self):
        """Switch to manual RH compensation (default 0 %RH until set)."""
        self._send_command(_CMD_ENABLE_MANUAL_RH)

    def set_humidity(self, relative_humidity):
        """Write the RH value (%RH) used for manual compensation."""
        # Encodable range; the sensor itself clips to 0..100 %RH (Section 3.5).
        _check_range("humidity", relative_humidity, -6, 119)
        self._send_command_arg(_CMD_SET_HUMIDITY, humidity_to_ticks(relative_humidity))

    def enable_manual_temperature_compensation(self):
        """Switch to manual T compensation (default internal T sensor)."""
        self._send_command(_CMD_ENABLE_MANUAL_T)

    def set_temperature(self, temperature_c):
        """Write the T value (degC) used for AH calculation."""
        # Encodable range; the sensor itself clips to -42.5..+107.5 degC.
        _check_range("temperature", temperature_c, -45, 130)
        self._send_command_arg(_CMD_SET_TEMPERATURE, temperature_to_ticks(temperature_c))

    def enable_pressure_compensation(self):
        """Enable manual pressure compensation (default 0 hPa until set)."""
        self._send_command(_CMD_ENABLE_PRESSURE)

    def set_pressure(self, pressure_hpa):
        """Write the ambient pressure (hPa) used for density compensation."""
        _check_range("pressure", pressure_hpa, 500, 1200)
        self._send_command_arg(_CMD_SET_PRESSURE, int(round(pressure_hpa)))  # tick == hPa

    # ----- low-power mode & alerts (Section 3.4.4) -----
    def enable_low_power_mode(self):
        """Enable low-power autonomous mode and activate the INTR pin."""
        self._send_command(_CMD_ENABLE_LOW_POWER)

    def exit_low_power_mode(self):
        """Leave low-power mode."""
        self._send_command(_CMD_EXIT_LOW_POWER)

    def set_alert_upper_threshold(self, h2_vol_percent):
        """Set the upper H2 alert threshold (vol%). 0 disables the upper test."""
        self._set_alert_threshold(_CMD_SET_ALERT_UPPER, h2_vol_percent)

    def set_alert_lower_threshold(self, h2_vol_percent):
        """Set the lower H2 alert threshold (vol%). 0 disables the lower test."""
        self._set_alert_threshold(_CMD_SET_ALERT_LOWER, h2_vol_percent)

    def disable_alerts(self):
        """Clear both alert thresholds (0x0000), disabling the alarm function."""
        self._send_command_arg(_CMD_SET_ALERT_UPPER, 0x0000)
        self._send_command_arg(_CMD_SET_ALERT_LOWER, 0x0000)

    # ----- calibration (Sections 3.4.7 / 3.4.8) -----
    def perform_forced_recalibration(self, reference_vol_percent=0.0):
        """Force the current reading to a known reference (default 0 vol% H2)."""
        # Limit to the sensor's measuring range: the result is written to EEPROM.
        _check_range("reference", reference_vol_percent, 0, 40)
        self._send_command_arg(
            _CMD_FORCED_RECALIBRATION,
            h2_vol_percent_to_ticks(reference_vol_percent, self.scale_factor),
        )

    def enable_automatic_self_calibration(self):
        """Enable Automatic Self-Calibration (ASC) - the default mode."""
        self._send_command(_CMD_ENABLE_ASC)

    def disable_automatic_self_calibration(self):
        """Disable ASC (for a continuous H2 background application)."""
        self._send_command(_CMD_DISABLE_ASC)

    # ----- power & reset (Sections 3.4.9 / 3.4.10) -----
    def enter_sleep_mode(self):
        """Power down the sensor; all register values are cleared."""
        self._send_command(_CMD_ENTER_SLEEP)

    def exit_sleep_mode(self):
        """Wake the sensor. ~20 ms until ready; configuration must be re-applied."""
        # The first byte wakes the device; a NACK on this command is expected.
        try:
            self.i2c.writeto(self.address, bytes([_CMD_EXIT_SLEEP >> 8,
                                                  _CMD_EXIT_SLEEP & 0xFF]))
        except OSError:
            pass
        _sleep_ms(20)

    def soft_reset(self):
        """I2C general-call reset. WARNING: resets ALL devices on the bus."""
        try:
            self.i2c.writeto(_GENERAL_CALL_ADDRESS, bytes([_SOFT_RESET_COMMAND]))
        except OSError:
            pass  # the reset command is not acknowledged
        _sleep_ms(20)

    # ----- sensor information (Sections 3.4.11 / 3.4.12) -----
    def read_product_info(self):
        """Return (product_number, serial_number) as a 32-bit and 64-bit int.

        The serial number holds 8 ASCII characters, first character in the top
        byte; use serial_to_str() to display it.
        """
        w = self._read_command(_CMD_READ_PRODUCT_INFO, 6, 5)
        product_number = (w[0] << 16) | w[1]
        serial_number = (w[2] << 48) | (w[3] << 32) | (w[4] << 16) | w[5]
        return product_number, serial_number

    def read_product_number(self):
        """Return the 32-bit product number (STC42A = 0x08030103)."""
        return self.read_product_info()[0]

    def read_sht_serial_number(self):
        """Return the 32-bit serial number of the on-board SHT41A-AD1B."""
        w = self._read_command(_CMD_GET_SHT_SERIAL, 2, 20)  # ~13 ms typ.
        return (w[0] << 16) | w[1]

    # ----- scale factor -----
    def set_scale_factor(self, sf):
        """Override the scale factor used for threshold/FRC input conversions."""
        self.scale_factor = float(sf)

    # ----- private I2C primitives -----
    def _write(self, payload):
        acks = self.i2c.writeto(self.address, payload)
        # Some ports (e.g. RP2) report a NACKed data byte only as a short count.
        if acks is not None and acks != len(payload):
            raise OSError("NACK after %d of %d bytes" % (acks, len(payload)))
        _sleep_ms(_COMMAND_TIME_MS)

    def _send_command(self, cmd):
        try:
            self._write(bytes([cmd >> 8, cmd & 0xFF]))
        except OSError as exc:
            raise STC42AI2CError("write 0x%04X failed: %s" % (cmd, exc))

    def _send_command_arg(self, cmd, arg):
        arg_bytes = bytes([(arg >> 8) & 0xFF, arg & 0xFF])
        payload = bytes([cmd >> 8, cmd & 0xFF]) + arg_bytes + bytes([crc8(arg_bytes)])
        try:
            self._write(payload)
        except OSError as exc:
            raise STC42AI2CError("write 0x%04X arg=%d failed: %s" % (cmd, arg, exc))

    def _set_alert_threshold(self, cmd, h2_vol_percent):
        # Raw 0x0000 switches the test off, whereas 0 vol% would convert to 16384.
        if h2_vol_percent == 0:
            self._send_command_arg(cmd, 0x0000)
            return
        # Reject values that cannot be encoded, including any that would become
        # raw 0 and silently disable the alarm.
        _check_range("threshold", h2_vol_percent,
                     h2_ticks_to_vol_percent(1, self.scale_factor),
                     h2_ticks_to_vol_percent(65535, self.scale_factor))
        self._send_command_arg(
            cmd, h2_vol_percent_to_ticks(h2_vol_percent, self.scale_factor))

    def _read_words(self, count):
        try:
            raw = self.i2c.readfrom(self.address, count * 3)
        except OSError:
            raise STC42ANoDataError("no data available (sensor NACK)")
        words = []
        for i in range(count):
            b0 = raw[i * 3]
            b1 = raw[i * 3 + 1]
            crc = raw[i * 3 + 2]
            if crc8(bytes([b0, b1])) != crc:
                raise STC42ACRCError("CRC mismatch at word %d" % i)
            words.append((b0 << 8) | b1)
        return words

    def _read_command(self, cmd, count, delay_ms):
        self._send_command(cmd)
        if delay_ms:
            _sleep_ms(delay_ms)
        return self._read_words(count)
