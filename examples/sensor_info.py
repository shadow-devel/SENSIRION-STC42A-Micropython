"""
sensor_info.py - Read identity info and demonstrate the maintenance commands.

Shows:
  - product number & 64-bit serial number of the STC42A
  - serial number of the on-board SHT41A-AD1B
  - Forced Recalibration (FRC) to 0 vol% H2 in clean air (off by default, see
    RUN_FRC below)
  - enabling Automatic Self-Calibration (ASC)
  - decoding the status word

Board: Raspberry Pi Pico (SDA -> GP0, SCL -> GP1).

Expected REPL output:

    STC42A product number : 0x8030103
    STC42A serial number  : 12345678
    SHT41A-AD1B serial    : 0x1234abcd
    ASC enabled (default).
    FRC skipped (set RUN_FRC = True to recalibrate in clean air).
    H2: 0.00 vol%  SF: 40.0  status: 0x0000
    status: all clear
"""

from machine import I2C, Pin
import time
from stc42a import STC42A, decode_status, serial_to_str

# Set to True ONLY in known hydrogen-free air. FRC overwrites the zero point stored
# in the sensor's EEPROM; with H2 present, all later readings will be too low.
RUN_FRC = False

PRESSURE_HPA = 1013  # set to your actual ambient pressure

i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100_000)
sensor = STC42A(i2c)

if not sensor.begin():
    raise RuntimeError("STC42A not found - check wiring.")

# --- Identity ---
product, serial = sensor.read_product_info()
print("STC42A product number : 0x%x" % product)
print("STC42A serial number  : %s" % serial_to_str(serial))
print("SHT41A-AD1B serial    : 0x%x" % sensor.read_sht_serial_number())

# --- Calibration controls ---
# ASC is ON by default. Disable it for a constant H2 background instead.
sensor.enable_automatic_self_calibration()
print("ASC enabled (default).")

# Correct RH/T/P must be configured before measuring (and before any FRC).
sensor.use_sht_compensation()
sensor.enable_pressure_compensation()
sensor.set_pressure(PRESSURE_HPA)
sensor.start_continuous_measurement(1000)

if RUN_FRC:
    # Forced Recalibration: run in known clean air (0 vol% H2) with stable RH/T/P.
    # The correction is written to EEPROM and survives power cycles.
    time.sleep_ms(1200)                       # let one measurement complete
    sensor.perform_forced_recalibration(0.0)  # set current reading to 0 vol% H2
    print("FRC applied (reference 0 vol% H2).")
else:
    print("FRC skipped (set RUN_FRC = True to recalibrate in clean air).")

# --- One decoded measurement with status flags ---
time.sleep_ms(1200)
m = sensor.read_measurement()
print("H2: %.2f vol%%  SF: %.1f  status: 0x%04X" % (
    m["h2"], m["scale_factor"], m["status"]))

flags = decode_status(m["status"])
if flags:
    for message in flags:
        print("  - " + message)
else:
    print("status: all clear")
