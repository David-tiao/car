"""Bare H7 Plus + unloaded SG90. Run from IDE, never as boot main.py.

Remove LCD with power off. Signal P7 (or P8), external rated servo
supply, common GND. See OpenMV firmware 5.0.0 pyb.Servo docs.
"""

MODE = "SERVO"  # Official pyb.Servo; alternative: "PWM"
CHANNEL = 1     # H7 Plus: 1=P7, 2=P8; no channel 3


def run():
    import time

    if CHANNEL not in (1, 2) or MODE not in ("SERVO", "PWM"):
        raise ValueError("H7 Plus: use P7/P8 only for this bare-board test")
    pin = "P7" if CHANNEL == 1 else "P8"
    print("Bare board, LCD removed, unloaded SG90:", MODE, pin)
    time.sleep_ms(3000)
    if MODE == "SERVO":
        import pyb
        servo = pyb.Servo(CHANNEL)
        print("Servo calibration:", servo.calibration())
        set_pulse = servo.pulse_width
    else:
        from machine import Pin, PWM
        servo = PWM(Pin(pin), freq=50, duty_ns=1500000)
        set_pulse = lambda us: servo.duty_ns(us * 1000)
    try:
        for us in (1500, 1000, 1500, 2000, 1500):
            set_pulse(us)
            print("Command:", us, "us")
            time.sleep_ms(3000)
        print("Sequence complete; verify actual motion")
    finally:
        if MODE == "PWM":
            servo.deinit()
        print("Cut servo power before touching or changing wiring.")


if __name__ == "__main__":
    run()
