"""
low_power_alert.py - Low-power autonomous monitoring with a hardware interrupt.

The STC42A samples on its own at low current and pulls the INTR pin LOW
when the H2 concentration crosses a configured threshold, waking the Pico.
In low-power mode there is NO data output; after a wake-up you exit low-power
mode and take a normal measurement to read the actual concentration.

Board:  Raspberry Pi Pico.
Wiring: STC42A SDA  -> GP0
        STC42A SCL  -> GP1
        STC42A INTR -> GP2   (interrupt input; idle HIGH, alert LOW)
        VDD -> 3V3, VSS -> GND.

Expected REPL output: takes a reading whenever INTR goes LOW. Prints "ALERT: H2
threshold crossed!" if H2 is above 2 vol%, or "Sensor fault" if an error flag caused
the interrupt: every status flag except the baseline warning also pulls INTR LOW.
"""

from machine import I2C, Pin
import time
from stc42a import (STC42A, STC42AError, STATUS_ERROR_MASK, decode_status)

H2_LIMIT = 2.0  # upper alert threshold, vol% H2

# Current depends on how often it samples: the datasheet gives 7 uA at
# 0.03 Hz (about every 33 s) and 21 uA at 0.1 Hz (every 10 s). Sampling every second
# detects H2 sooner but uses much more. The datasheet gives no figure for that.
# Intervals other than 1000 ms may also affect accuracy and sensor lifetime.
SAMPLE_INTERVAL_MS = 1000

i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100_000)
sensor = STC42A(i2c)

if not sensor.begin():
    raise RuntimeError("STC42A not found - check wiring.")

intr = Pin(2, Pin.IN, Pin.PULL_UP)  # INTR idles HIGH, pulses LOW on alert
alert_flag = False


def on_alert(pin):
    global alert_flag
    alert_flag = True


intr.irq(trigger=Pin.IRQ_FALLING, handler=on_alert)


def stop_monitoring():
    """Leave low-power mode and stop measuring.

    Most commands are not executed while a measurement is running, so this must
    come before reading or re-arming.
    """
    sensor.exit_low_power_mode()
    sensor.stop_measurement()


def arm_monitoring():
    """Configure and start low-power monitoring. Returns False if a step failed."""
    global alert_flag
    try:
        stop_monitoring()
        sensor.use_sht_compensation()
        sensor.enable_low_power_mode()             # also activates the INTR pin
        sensor.set_alert_upper_threshold(H2_LIMIT)
        # sensor.set_alert_lower_threshold(-1.0)   # (optional) lower limit
        alert_flag = False
        sensor.start_continuous_measurement(SAMPLE_INTERVAL_MS)  # clears the alarm
    except STC42AError as exc:
        print("Arming failed, will retry:", exc)
        return False
    return True


def report_cause():
    """Take a normal measurement and report why INTR fired."""
    try:
        stop_monitoring()
        m = sensor.measure_single_shot()
    except STC42AError as exc:
        print("INTR fired, cause unknown (read failed: %s)" % exc)
        return

    fault = m["status"] & STATUS_ERROR_MASK
    if m["h2"] >= H2_LIMIT:
        print("ALERT: H2 threshold crossed!")
    elif not fault:
        print("INTR fired, but H2 is back below the limit.")
    if fault:
        print("Sensor fault, reading may be unreliable:")
        for message in decode_status(fault):
            print("  ! " + message)
    print("  Measured H2: %.2f vol%%" % m["h2"])


armed = arm_monitoring()
if armed:
    print("Low-power monitoring armed. Waiting for H2 alert...")

while True:
    if not armed:
        time.sleep(1)
        armed = arm_monitoring()
        if armed:
            print("Low-power monitoring armed. Waiting for H2 alert...")
    elif alert_flag:
        report_cause()
        armed = arm_monitoring()  # restarting the measurement clears the alarm

    time.sleep_ms(10)
