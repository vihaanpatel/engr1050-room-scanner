# mics_test.py -- prints the RMS level of each mic twice a second. Tap near each
# pad in turn: the matching column should jump. All zeros on a channel = that
# mic has no data (check its SD wire and that L/R is on GND).
import time, config as C
from mics import MicArray
m = MicArray()
print("mic order = pads 1..4 on SD pins", C.MIC_ORDER, " fs", C.MIC_FS)
print("   mic1   mic2   mic3   mic4   (int16 RMS; tap each pad)")
while True:
    r = m.rms(m.capture())
    print("%7d%7d%7d%7d" % tuple(r))
    time.sleep_ms(300)
