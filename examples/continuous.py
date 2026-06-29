"""
continuous.py - Quickstart: continuous H2 measurement on the SEK-STC42A using
AUTOMATIC humidity/temperature compensation from the on-board SHT41A-AD1B.

Board:  Raspberry Pi Pico (MicroPython).
Wiring: STC42A SDA -> GP0,  STC42A SCL -> GP1,
        VDD -> 3V3(OUT, pin 36),  VSS -> GND.
        (100 nF decoupling cap close to VDD.)

Copy stc42a.py to the Pico, then run this file.

Expected REPL output (once per second):

    STC42A found. product=0x8030103 serial=0xa1b2c3d4e5f60718
    H2: 0.02 vol%  T: 24.86 C  RH: 41.3 %  P: 1013 hPa  status: 0x0000
    H2: 0.01 vol%  T: 24.88 C  RH: 41.2 %  P: 1013 hPa  status: 0x0000
    ...
"""

from machine import I2C, Pin
import time
from stc42a import STC42A, decode_status, STC42ANoDataError

i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100_000)
sensor = STC42A(i2c)

if not sensor.is_connected():
    raise SystemExit("STC42A not found - check wiring and I2C address.")

product, serial = sensor.read_product_info()
print("STC42A found. product=0x%x serial=0x%x" % (product, serial))

# Configure compensation BEFORE starting the measurement.
sensor.use_sht_compensation()          # pull RH/T from the on-board SHT41A-AD1B
sensor.enable_pressure_compensation()  # optional: provide ambient pressure
sensor.set_pressure(1013)              # hPa (defaults to 1013 if not set)

# Sample once per second.
sensor.start_continuous_measurement(1000)

while True:
    try:
        m = sensor.read_measurement()
    except STC42ANoDataError:
        time.sleep_ms(50)              # no fresh sample yet
        continue

    print("H2: %.2f vol%%  T: %.2f C  RH: %.1f %%  P: %.0f hPa  status: 0x%04X" % (
        m["h2"], m["temperature"], m["humidity"], m["pressure"], m["status"]))

    for message in decode_status(m["status"]):
        print("  ! " + message)

    time.sleep(1)
