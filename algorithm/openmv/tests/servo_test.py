"""Standalone, unloaded servo bench test; never deploy as main.py."""

# MV LCD Rev6: upper SERVO3 header marked P9. H7 Plus P9 is GPIO only.
# For a bare board with LCD removed, select NATIVE_P7 or NATIVE_P8.
MODE = "P9_GPIO"
CENTER_US = 1500
DELTA_US = 100
PERIOD_US = 20000
HOLD_MS = 1000
CYCLES = 2


def run():
    import pyb
    import time

    if MODE not in ("P9_GPIO", "NATIVE_P7", "NATIVE_P8"):
        raise ValueError("Unknown bench mode")
    if not (1 <= DELTA_US <= 100 and 1400 <= CENTER_US - DELTA_US and
            CENTER_US + DELTA_US <= 1600 and 1 <= CYCLES <= 3 and
            PERIOD_US == 20000 and HOLD_MS == 1000):
        raise ValueError("Bench pulse or cycle limit exceeded")
    print("BENCH ONLY: unloaded servo, isolated rated supply, STM32 disconnected")
    print("%s: starting in 3 seconds" % MODE)
    time.sleep_ms(3000)
    pin = None
    servo = None
    try:
        if MODE == "P9_GPIO":
            # No hardware PWM on H7 Plus P9. Timing is approximate.
            pin = pyb.Pin("P9", pyb.Pin.OUT_PP)
            pin.low()
        else:
            servo = pyb.Servo(1 if MODE == "NATIVE_P7" else 2)

        def hold(pulse):
            print("CMD %d us" % pulse)
            if pin is None:
                servo.pulse_width(pulse)
                time.sleep_ms(HOLD_MS)
            else:
                # Blocking test only: no camera, LCD or UART work in this loop.
                for _ in range(HOLD_MS * 1000 // PERIOD_US):
                    pin.high()
                    try:
                        time.sleep_us(pulse)
                    finally:
                        pin.low()
                    time.sleep_us(PERIOD_US - pulse)

        for _ in range(CYCLES):
            for pulse in (CENTER_US, CENTER_US - DELTA_US,
                          CENTER_US, CENTER_US + DELTA_US):
                hold(pulse)
        hold(CENTER_US)
        print("SEQUENCE COMPLETE: observe movement; command is not feedback")
    finally:
        if pin is not None:
            pin.low()
        # Native Servo may keep outputting PWM. Disconnect servo power.
        print("Disconnect servo power before changing wiring or restarting.")


if __name__ == "__main__":
    run()
