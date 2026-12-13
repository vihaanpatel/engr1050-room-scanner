# bench_test.py -- one-part-at-a-time bring-up. Run from Thonny (F5) with the
# other firmware files already copied to the Pico. Follow the prompts; each
# section prints PASS / FAIL and a hint. Nothing moves until you press Enter.
import sys, time
import config as C

print("\n=== Pico scanner bench test ===")
print("Pico alive. MicroPython", sys.version.split(";")[0])


def ask(msg):
    print("\n>> " + msg + "  [Enter to continue, s to skip]")
    return sys.stdin.readline().strip().lower() != "s"


# ---------------------------------------------------------------- 1. lidar
if ask("1/3 LIDAR: point the TF-Luna at a wall ~1 m away."):
    from tfluna import TFLuna
    lidar = TFLuna(C.LIDAR_UART_ID, C.LIDAR_TX, C.LIDAR_RX, C.LIDAR_BAUD)
    lidar.flush()
    raw = lidar.read_frame(500)
    if raw is None:
        print("FAIL: no valid frames in 0.5 s.")
        print("  - swap the TX/RX wires (RXD to GP0, TXD to GP1) -- this is the usual cause")
        print("  - check 5 V on the lidar's red wire and a common GND")
        print("  - green/white are TX/RX on Benewake cables; black GND, red 5 V")
    else:
        print("frames OK. 20 readings (cm, amp) -- move your hand in front, numbers should change:")
        good = 0
        for i in range(20):
            r = lidar.measure(C.LIDAR_SAMPLES, C.LIDAR_MIN_AMP)
            print("  ", r)
            good += r is not None
            time.sleep_ms(150)
        print("PASS" if good >= 15 else "WEAK: %d/20 valid -- low amplitude? aim at a matte wall, not glass" % good)

# ---------------------------------------------------------------- 2. servo
if ask("2/3 SERVO: horn free to turn, nothing attached."):
    from servo import Servo
    sv = Servo(C.SERVO_PIN)
    for a in (C.TILT_ZERO, C.TILT_ZERO - 30, C.TILT_ZERO + 60, C.TILT_ZERO):
        print("  angle", a)
        sv.angle(a)
        time.sleep_ms(700)
    sv.off()
    print("Did it move to 3 positions and back? If it twitched but didn't hold: 5 V sag, check the cap / supply.")
    print("If nothing: orange wire on GP18 (pin 24), brown on GND, red on 5 V.")

# ---------------------------------------------------------------- 3. stepper
if ask("3/3 STEPPER: shaft free. Put a tape flag on it so you can see one full turn."):
    from stepper import Stepper
    st = Stepper(C.STEPPER_PINS, C.STEP_DELAY_US, C.BACKLASH)
    print("  one full turn forward (~%d half-steps, ~%.0f s)..." % (C.HALF_STEPS_PER_REV, C.HALF_STEPS_PER_REV * C.STEP_DELAY_US / 1e6))
    st.step(C.HALF_STEPS_PER_REV)
    time.sleep_ms(500)
    print("  ...and back.")
    st.step(-C.HALF_STEPS_PER_REV)
    st.release()
    print("Flag back exactly where it started? If it overshoots/undershoots, adjust HALF_STEPS_PER_REV in config.py.")
    print("Jittering in place, no rotation: IN1-IN4 wired out of order -- they must be GP14,15,16,17 to IN1,IN2,IN3,IN4.")
    print("Stalling/skipping: raise STEP_DELAY_US to 2500; the four ULN2003 LEDs should chase in sequence.")

print("\n=== done. If all three passed, run main.py and send 'go' from the viewer. ===")
