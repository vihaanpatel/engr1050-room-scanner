# config.py -- all the numbers you will want to tweak live here.

# --- TF-Luna lidar (UART0) ---------------------------------------------
LIDAR_UART_ID = 0
LIDAR_TX = 0          # Pico GP0 -> TF-Luna RXD
LIDAR_RX = 1          # Pico GP1 <- TF-Luna TXD
LIDAR_BAUD = 115200   # TF-Luna default
LIDAR_SAMPLES = 3     # frames per point (median is used)
LIDAR_MIN_AMP = 100   # datasheet: amp < 100 means unreliable

# --- Pan axis: 28BYJ-48 + ULN2003 (IN1..IN4) ---------------------------
STEPPER_PINS = (2, 3, 4, 5)   # IN1..IN4
# Half-steps for one full turn of the output shaft. The geared motor is
# 63.684:1 and 8 half-steps/rev internally, so ~4076, not exactly 4096.
# Calibrate: mark the shaft, command one rev, nudge this until it returns.
HALF_STEPS_PER_REV = 4076
STEP_DELAY_US = 2000  # per half-step; raise if the motor skips or stalls
BACKLASH = 0          # extra half-steps taken when direction reverses
AZ_STEP = 32          # half-steps between samples (~2.8 deg; lidar beam ~2 deg)
SETTLE_MS = 40        # wait after each move so the head stops wobbling

# --- Tilt axis: SG90 servo ---------------------------------------------
SERVO_PIN = 16
TILT_ZERO = 90        # servo angle (deg) where the lidar points horizontal
TILT_SIGN = -1        # +1 if a larger servo angle tilts the lidar UP, -1 if it tilts it DOWN (yours: -1)
LIDAR_MIN_CM = 20     # TF-Luna minimum range; closer readings are junk
ELEVATIONS = (-30, -15, 0, 15, 30, 45, 60)   # deg above horizontal, per row
TILT_SETTLE_MS = 500

# --- Start behaviour ----------------------------------------------------
# None = wait until the viewer (or you, in the shell) sends "go".
# A number = auto-start after that many seconds.
AUTO_START_S = None

# --- Mic array: 4x INMP441, I2S via PIO + DMA ---------------------------
# All four share SCK and WS; each has its own SD line. SD pins MUST be
# consecutive (the PIO reads them as one 4-bit group). L/R tied to GND on all.
MIC_SCK = 10
MIC_WS = 11
MIC_SD_BASE = 12                 # GP12..GP15
MIC_ORDER = (14, 15, 13, 12)     # SD pin of mic 1, 2, 3, 4 (see cad/mic_positions.json for where each sits)
MIC_FS = 32000                   # sample rate (Hz); SCK = 64 x this
MIC_FRAMES = 1024                # samples per capture window (32 ms at 32 kHz)
MIC_PREROLL = 1024               # frames discarded while the mics lock to the clock
MIC_TRIGGER_RMS = 400            # int16 RMS above which a window is sent (tune with mics_test.py)
LISTEN_AFTER_SCAN = True         # after "D", keep capturing and send "M,..." windows on loud sounds
