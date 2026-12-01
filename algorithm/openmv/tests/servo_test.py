"""Standalone SG90 bench diagnosis; never deploy as main.py."""

# Confirm the physical signal pin by silkscreen/continuity with power off.
# GPIO modes: unloaded servo only, rated separate supply, common ground.
# LEVEL modes: disconnect servo completely; measure signal to GND only.
# NATIVE modes: bare OpenMV, LCD removed.
MODE = "P9_GPIO"
CENTER_US = 1500
DELTA_US = 500
PERIOD_US = 20000
HOLD_MS = 2000
CYCLES = 2


def run():
    import pyb
    import time

    gpio_modes = ("P9_GPIO", "P1_GPIO")
    level_modes = ("P9_LEVEL", "P1_LEVEL")
    native_modes = ("NATIVE_P7", "NATIVE_P8")
    if MODE not in gpio_modes + level_modes + native_modes:
        raise ValueError("Unknown bench mode")
    if not (1 <= DELTA_US <= 500 and 1000 <= CENTER_US - DELTA_US and
            CENTER_US + DELTA_US <= 2000 and 1 <= CYCLES <= 3 and
            PERIOD_US == 20000 and HOLD_MS == 2000):
        raise ValueError("Bench pulse or cycle limit exceeded")
    print("BENCH ONLY: STM32 disconnected; confirm signal pin and no output conflict")
    print("LEVEL mode requires servo disconnected; GPIO/native requires unloaded servo")
    print("%s: starting in 3 seconds" % MODE)
    time.sleep_ms(3000)
    pin = None
    servo = None
    try:
        if MODE in gpio_modes + level_modes:
            # GPIO only. No camera, display or UART work in this test.
            pin = pyb.Pin(MODE.split("_")[0], pyb.Pin.OUT_PP)
            pin.low()
            print("GPIO:", pin)
            if MODE in level_modes:
                for _ in range(2):
                    print("MEASURE LOW: about 0 V, 5 seconds")
                    time.sleep_ms(5000)
                    pin.high()
                    print("MEASURE HIGH: about 3.3 V, 5 seconds")
                    time.sleep_ms(5000)
                    pin.low()
                print("LEVEL SEQUENCE COMPLETE")
                return
        else:
            servo = pyb.Servo(1 if MODE == "NATIVE_P7" else 2)

        def hold(pulse):
            print("CMD %d us" % pulse)
            if pin is None:
                servo.pulse_width(pulse)
                time.sleep_ms(HOLD_MS)
            else:
                for _ in range(HOLD_MS * 1000 // PERIOD_US):
                    pin.high()
                    try:
                        pyb.udelay(pulse)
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
