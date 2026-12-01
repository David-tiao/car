"""H7 Plus bench test only. Remove LCD shield and disconnect STM32 first."""

# P7 = Servo(1); P8 = Servo(2). Both conflict with standard LCD shield.
SERVO_ID = 1
CENTER_US = 1500
DELTA_US = 100
HOLD_MS = 1000
CYCLES = 2


def run():
    import pyb
    import time

    if SERVO_ID not in (1, 2):
        raise ValueError("H7 Plus: use channel 1 (P7) or 2 (P8)")
    if not (1 <= DELTA_US <= 100 and 1400 <= CENTER_US - DELTA_US and
            CENTER_US + DELTA_US <= 1600 and 1 <= CYCLES <= 3):
        raise ValueError("Bench pulse or cycle limit exceeded")
    print("BENCH ONLY: LCD removed; unloaded servo; independent rated supply")
    print("P%d: starting in 3 seconds" % (6 + SERVO_ID))
    time.sleep_ms(3000)
    servo = pyb.Servo(SERVO_ID)
    try:
        for _ in range(CYCLES):
            for pulse in (CENTER_US, CENTER_US - DELTA_US,
                          CENTER_US, CENTER_US + DELTA_US):
                servo.pulse_width(pulse)
                print("CMD %d us" % pulse)
                time.sleep_ms(HOLD_MS)
        servo.pulse_width(CENTER_US)
        time.sleep_ms(HOLD_MS)
        print("SEQUENCE COMPLETE: observe movement; command is not feedback")
    finally:
        # Native Servo has no public deinit; hold last commanded position.
        # Do not command another move after interruption or error.
        print("Disconnect servo power before changing wiring or restarting.")


if __name__ == "__main__":
    run()
