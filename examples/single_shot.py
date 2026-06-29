"""
single_shot.py - On-demand (single-shot) H2 measurement on the SEK-STC42A.

Each call triggers one conversion, waits ~78 ms, and reads the result - ideal
for low-duty-cycle / battery use where you sample occasionally.

Board:  Raspberry Pi Pico.
Wiring: STC42A SDA -> GP0, SCL -> GP1, VDD -> 3V3, VSS -> GND.

Expected REPL output (every 5 s):

    Single-shot H2: 0.03 vol%   T: 24.9 C
    Single-shot H2: 0.02 vol%   T: 24.9 C
    ...
"""

from machine import I2C, Pin
import time
from stc42a import STC42A, STC42AError

i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100_000)
sensor = STC42A(i2c)

if not sensor.is_connected():
    raise SystemExit("STC42A not found - check wiring.")

# Use the on-board SHT41A-AD1B for RH/T compensation.
sensor.use_sht_compensation()
sensor.enable_pressure_compensation()
sensor.set_pressure(1013)

while True:
    try:
        m = sensor.measure_single_shot()
        print("Single-shot H2: %.2f vol%%   T: %.1f C" % (m["h2"], m["temperature"]))
    except STC42AError as exc:
        print("Measurement failed:", exc)

    time.sleep(5)
