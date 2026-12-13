# tfluna.py -- Benewake TF-Luna, UART mode, 9-byte frames.
# Frame: 0x59 0x59 DistL DistH AmpL AmpH TempL TempH Checksum
# Distance is in cm. Checksum is the low byte of the sum of bytes 0-7.
from machine import UART, Pin
import time


class TFLuna:
    def __init__(self, uart_id, tx, rx, baud=115200):
        self.u = UART(uart_id, baudrate=baud, tx=Pin(tx), rx=Pin(rx), rxbuf=512)
        self.buf = b""

    def flush(self):
        while self.u.any():
            self.u.read()
        self.buf = b""

    def read_frame(self, timeout_ms=100):
        """Return (dist_cm, amp) from the next valid frame, or None."""
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < timeout_ms:
            n = self.u.any()
            if n:
                self.buf += self.u.read(n)
            while len(self.buf) >= 9:
                if self.buf[0] == 0x59 and self.buf[1] == 0x59:
                    f = self.buf[:9]
                    if (sum(f[:8]) & 0xFF) == f[8]:
                        self.buf = self.buf[9:]
                        return (f[2] | (f[3] << 8), f[4] | (f[5] << 8))
                self.buf = self.buf[1:]   # resync one byte at a time
            time.sleep_ms(1)
        return None

    def measure(self, n=3, min_amp=100):
        """Median distance/amp over n fresh frames, or None if all invalid."""
        self.flush()
        ds, amps = [], []
        for _ in range(n):
            r = self.read_frame()
            if r is None:
                continue
            d, a = r
            if a < min_amp or a == 0xFFFF:   # weak signal or saturated
                continue
            ds.append(d)
            amps.append(a)
        if not ds:
            return None
        ds.sort()
        amps.sort()
        return ds[len(ds) // 2], amps[len(amps) // 2]
