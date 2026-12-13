# main.py -- 3D room scan: pan 360 deg with the stepper, step the tilt servo
# between rows, read the TF-Luna at every stop, stream points over USB serial.
#
# Output lines (the viewer and tools/log_serial.py both parse these):
#   H,az_deg,el_deg,dist_cm,amp      header
#   P,az,el,dist_cm,amp              one lidar point
#   R                                ready, waiting for "go"
#   D                                scan done
import sys
import time
import select

import config as C
from tfluna import TFLuna
from stepper import Stepper
from servo import Servo


def wait_for_start():
    """Block until a line starting with 'go' arrives on USB serial."""
    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)
    t0 = time.ticks_ms()
    while True:
        print("R")
        if poll.poll(1000):
            line = sys.stdin.readline()
            if line.strip().lower().startswith("go"):
                return
        if C.AUTO_START_S is not None:
            if time.ticks_diff(time.ticks_ms(), t0) > C.AUTO_START_S * 1000:
                return


def az_targets():
    """Half-step positions for one row: 0, AZ_STEP, ..., HALF_STEPS_PER_REV."""
    total = C.HALF_STEPS_PER_REV
    n = (total + C.AZ_STEP - 1) // C.AZ_STEP
    return [min(k * C.AZ_STEP, total) for k in range(n + 1)]


def scan():
    lidar = TFLuna(C.LIDAR_UART_ID, C.LIDAR_TX, C.LIDAR_RX, C.LIDAR_BAUD)
    pan = Stepper(C.STEPPER_PINS, C.STEP_DELAY_US, C.BACKLASH)
    tilt = Servo(C.SERVO_PIN)

    tilt.angle(C.TILT_ZERO)
    time.sleep_ms(C.TILT_SETTLE_MS)

    print("H,az_deg,el_deg,dist_cm,amp")
    targets = az_targets()
    deg_per_step = 360.0 / C.HALF_STEPS_PER_REV
    forward = True

    for el in C.ELEVATIONS:
        tilt.angle(C.TILT_ZERO + C.TILT_SIGN * el)
        time.sleep_ms(C.TILT_SETTLE_MS)

        # Serpentine: alternate direction each row so the lidar cable never
        # winds up more than one turn.
        row = targets if forward else list(reversed(targets))
        for t in row:
            pan.goto(t)
            time.sleep_ms(C.SETTLE_MS)
            r = lidar.measure(C.LIDAR_SAMPLES, C.LIDAR_MIN_AMP)
            if r is not None and r[0] >= C.LIDAR_MIN_CM:
                print("P,%.2f,%.2f,%d,%d" % (pan.pos * deg_per_step, el, r[0], r[1]))
        forward = not forward

    pan.goto(0)            # unwind the cable
    tilt.angle(C.TILT_ZERO)
    time.sleep_ms(C.TILT_SETTLE_MS)
    pan.release()
    tilt.off()
    print("D")


mics = None
if C.LISTEN_AFTER_SCAN:
    try:
        import gc
        gc.collect()
        from mics import MicArray, listen
        mics = MicArray()               # allocate the DMA buffers on a fresh heap, before the scan
    except Exception as e:
        print("E,mics disabled:", repr(e))
wait_for_start()
scan()
if mics is not None:
    print("L")                          # listening: clap and the viewer draws the ray
    try:
        listen(mics)
    except Exception as e:
        print("E,listen failed:", repr(e))
        raise
