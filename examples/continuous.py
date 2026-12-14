"""
continuous.py - Quickstart: continuous H2 measurement on the SEK-STC42A using
AUTOMATIC humidity/temperature compensation from the on-board SHT41A-AD1B.

Board:  Raspberry Pi Pico (MicroPython).
Wiring: STC42A SDA -> GP0,  STC42A SCL -> GP1,
        VDD -> 3V3(OUT, pin 36),  VSS -> GND.
        (100 nF decoupling cap close to VDD.)

Copy stc42a.py to the Pico, then run this file.

Expected REPL output (once per second):

    STC42A found. product=0x8030103 serial=12345678
    H2: 0.02 vol%  T: 24.86 C  RH: 41.3 %  P: 1013 hPa  status: 0x0000
    H2: 0.01 vol%  T: 24.88 C  RH: 41.2 %  P: 1013 hPa  status: 0x0000
    ...
"""

from machine import I2C, Pin
import time
from stc42a import (STC42A, STC42AError, STC42ANoDataError, decode_status,
                    serial_to_str)

i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100_000)
sensor = STC42A(i2c)

if not sensor.begin():
    raise RuntimeError("STC42A not found - check wiring and I2C address.")

product, serial = sensor.read_product_info()
print("STC42A found. product=0x%x serial=%s" % (product, serial_to_str(serial)))

INTERVAL_MS = 1000                     # sample once per second
NO_DATA_LIMIT_MS = 3 * INTERVAL_MS     # no sample for this long means a fault


def start_sensor():
    """Configure compensation and start measuring.

    Also used to recover from a fault: a sensor reset clears the compensation
    settings as well as the measurement.
    """
    sensor.stop_measurement()              # setup is not allowed while measuring
    # Configure compensation BEFORE starting the measurement.
    sensor.use_sht_compensation()          # pull RH/T from the on-board SHT41A-AD1B
    sensor.enable_pressure_compensation()  # optional: provide ambient pressure
    sensor.set_pressure(1013)              # hPa (defaults to 1013 if not set)
    sensor.start_continuous_measurement(INTERVAL_MS)


start_sensor()
last_sample = time.ticks_ms()

while True:
    try:
        m = sensor.read_measurement()
    except STC42AError as exc:
        # A missing sample now and then is normal; a long gap is not. The sensor
        # has probably reset or lost power, so set it up again.
        if time.ticks_diff(time.ticks_ms(), last_sample) > NO_DATA_LIMIT_MS:
            print("No data from the sensor - restarting it.")
            try:
                start_sensor()
            except STC42AError as setup_exc:
                print("Sensor setup failed:", setup_exc)
            last_sample = time.ticks_ms()
        elif isinstance(exc, STC42ANoDataError):
            time.sleep_ms(50)              # no fresh sample yet
        else:
            print("Read error:", exc)
            time.sleep(1)
        continue
    last_sample = time.ticks_ms()

    print("H2: %.2f vol%%  T: %.2f C  RH: %.1f %%  P: %.0f hPa  status: 0x%04X" % (
        m["h2"], m["temperature"], m["humidity"], m["pressure"], m["status"]))

    for message in decode_status(m["status"]):
        print("  ! " + message)

    time.sleep_ms(INTERVAL_MS)
