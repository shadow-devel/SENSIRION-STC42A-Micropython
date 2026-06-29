"""
low_power_alert.py - Low-power autonomous monitoring with a hardware interrupt.

The STC42A samples on its own at very low current and pulls the INTR pin LOW
when the H2 concentration crosses a configured threshold, waking the Pico.
In low-power mode there is NO data output; after a wake-up you exit low-power
mode and take a normal measurement to read the actual concentration.

Board:  Raspberry Pi Pico.
Wiring: STC42A SDA  -> GP0
        STC42A SCL  -> GP1
        STC42A INTR -> GP2   (interrupt input; idle HIGH, alert LOW)
        VDD -> 3V3, VSS -> GND.

Expected REPL output: prints "ALERT: H2 threshold crossed!" with the measured
concentration whenever H2 rises above 2 vol%.
"""

from machine import I2C, Pin
import time
from stc42a import STC42A

i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100_000)
sensor = STC42A(i2c)

if not sensor.is_connected():
    raise SystemExit("STC42A not found - check wiring.")

intr = Pin(2, Pin.IN, Pin.PULL_UP)  # INTR idles HIGH, pulses LOW on alert
alert_flag = False


def on_alert(pin):
    global alert_flag
    alert_flag = True


intr.irq(trigger=Pin.IRQ_FALLING, handler=on_alert)


def arm_monitoring():
    """Enable low-power mode, set the 2 vol% upper alert, and start sampling."""
    sensor.use_sht_compensation()
    sensor.enable_low_power_mode()        # also activates the INTR pin
    sensor.set_alert_upper_threshold(2.0)  # alarm above +2 vol% H2
    # sensor.set_alert_lower_threshold(-1.0)  # (optional) lower limit
    sensor.start_continuous_measurement(1000)


arm_monitoring()
print("Low-power monitoring armed. Waiting for H2 alert...")

while True:
    if alert_flag:
        alert_flag = False
        print("ALERT: H2 threshold crossed!")

        # Read the real concentration.
        sensor.exit_low_power_mode()
        try:
            m = sensor.measure_single_shot()
            print("  Measured H2: %.2f vol%%" % m["h2"])
        except Exception as exc:
            print("  read failed:", exc)

        # Re-arm; restarting the measurement clears the alarm.
        arm_monitoring()

    time.sleep_ms(10)
