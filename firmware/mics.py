# mics.py -- 4x INMP441 I2S capture on the Pico: one PIO state machine clocks
# SCK/WS and samples the four SD pins as a 4-bit group on every SCK rising edge
# during the LEFT slot; DMA drains the FIFO into RAM; a viper loop splits the
# bits into four int16 channels. Needs MicroPython >= 1.22 (rp2.DMA).
import rp2, machine, array, time
from machine import Pin
import config as C

PIO0_BASE = 0x50200000
RXF0 = 0x020
DREQ_PIO0_RX0 = 4


@rp2.asm_pio(sideset_init=(rp2.PIO.OUT_LOW, rp2.PIO.OUT_LOW),
             in_shiftdir=rp2.PIO.SHIFT_LEFT, autopush=True, push_thresh=32,
             fifo_join=rp2.PIO.JOIN_RX)
def i2s_4ch():
    # side-set bit0 = SCK, bit1 = WS.  2 PIO cycles per SCK period.
    wrap_target()
    set(x, 31)          .side(0b00)      # WS low: left slot
    label("l")
    in_(pins, 4)        .side(0b01)      # SCK high: sample 4 SD pins
    jmp(x_dec, "l")     .side(0b00)
    set(x, 31)          .side(0b10)      # WS high: right slot (nobody drives it)
    label("r")
    nop()               .side(0b11)
    jmp(x_dec, "r")     .side(0b10)
    wrap()


class MicArray:
    def __init__(self):
        for p in range(4):
            Pin(C.MIC_SD_BASE + p, Pin.IN, Pin.PULL_DOWN)
        self.sm = rp2.StateMachine(0, i2s_4ch, freq=2 * 64 * C.MIC_FS,
                                   sideset_base=Pin(C.MIC_SCK), in_base=Pin(C.MIC_SD_BASE))
        self.n = C.MIC_FRAMES
        self.total = C.MIC_PREROLL + self.n
        self.raw = bytearray(self.total * 16)          # 4 words per frame
        self.ch = array.array('h', bytes(self.n * 4 * 2))   # int16, interleaved m1 m2 m3 m4
        self.bitpos = [C.MIC_ORDER[i] - C.MIC_SD_BASE for i in range(4)]
        self.dma = rp2.DMA()

    def capture(self):
        """Fill self.ch with one window. Returns per-channel RMS (list of 4 ints)."""
        ctrl = self.dma.pack_ctrl(size=2, inc_read=False, inc_write=True, treq_sel=DREQ_PIO0_RX0)
        self.sm.active(0)
        self.sm.restart()
        self.dma.config(read=PIO0_BASE + RXF0, write=self.raw, count=self.total * 4, ctrl=ctrl, trigger=True)
        self.sm.active(1)
        while self.dma.active():
            time.sleep_us(200)
        self.sm.active(0)
        self._split(self.raw, self.ch, self.n, C.MIC_PREROLL, self.bitpos[0], self.bitpos[1], self.bitpos[2], self.bitpos[3])
        return self._rms(self.ch, self.n)

    @micropython.viper
    def _split(self, raw: ptr32, out: ptr16, n: int, skip: int, b0: int, b1: int, b2: int, b3: int):
        # word k of a frame holds SCK clocks 8k..8k+7; clock j's 4-bit slice sits at bits [31-4p .. 28-4p], p = j & 7.
        # The mic puts b23 on clock 1 ... b0 on clock 24. We take b23..b8 (clocks 1..16) -> int16.
        for f in range(n):
            base = (skip + f) * 4
            w0 = raw[base]; w1 = raw[base + 1]; w2 = raw[base + 2]
            for m in range(4):
                b = b0 if m == 0 else (b1 if m == 1 else (b2 if m == 2 else b3))
                v = 0
                for j in range(1, 17):
                    w = w0 if j < 8 else (w1 if j < 16 else w2)
                    p = j & 7
                    v = (v << 1) | ((w >> (28 - 4 * p + b)) & 1)
                if v & 0x8000:
                    v -= 0x10000
                out[f * 4 + m] = v & 0xFFFF

    @micropython.viper
    def _rms(self, ch: ptr16, n: int):
        acc0 = 0; acc1 = 0; acc2 = 0; acc3 = 0
        for f in range(n):
            a = int(ch[f * 4]); b = int(ch[f * 4 + 1]); c = int(ch[f * 4 + 2]); d = int(ch[f * 4 + 3])
            if a > 32767: a -= 65536
            if b > 32767: b -= 65536
            if c > 32767: c -= 65536
            if d > 32767: d -= 65536
            acc0 += (a * a) >> 8; acc1 += (b * b) >> 8; acc2 += (c * c) >> 8; acc3 += (d * d) >> 8
        return [acc0, acc1, acc2, acc3]

    def rms(self, acc):
        return [int(((a << 8) / self.n) ** 0.5) for a in acc]

    def emit(self):
        """Send the window as one line: M,fs,n,<hex int16 LE, interleaved m1..m4>."""
        import binascii
        print("M,%d,%d," % (C.MIC_FS, self.n), end="")
        mv = memoryview(self.ch)
        step = 512
        for i in range(0, len(mv), step):
            print(binascii.hexlify(bytes(mv[i:i + step])).decode(), end="")
        print()


def listen(mics, seconds=None):
    """Capture windows back to back; send any whose loudest channel exceeds MIC_TRIGGER_RMS."""
    t0 = time.ticks_ms()
    while seconds is None or time.ticks_diff(time.ticks_ms(), t0) < seconds * 1000:
        acc = mics.capture()
        r = mics.rms(acc)
        if max(r) >= C.MIC_TRIGGER_RMS:
            mics.emit()
