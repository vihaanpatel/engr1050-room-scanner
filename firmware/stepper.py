# stepper.py -- 28BYJ-48 through a ULN2003 driver, half-step drive.
from machine import Pin
import time

SEQ = (
    (1, 0, 0, 0), (1, 1, 0, 0), (0, 1, 0, 0), (0, 1, 1, 0),
    (0, 0, 1, 0), (0, 0, 1, 1), (0, 0, 0, 1), (1, 0, 0, 1),
)


class Stepper:
    def __init__(self, pins, delay_us=2000, backlash=0):
        self.coils = [Pin(p, Pin.OUT, value=0) for p in pins]
        self.delay_us = delay_us
        self.backlash = backlash
        self.i = 0        # position in the 8-phase sequence
        self.dir = 0      # last direction moved (+1 / -1 / 0 = none yet)
        self.pos = 0      # logical position in half-steps (backlash excluded)

    def _raw_step(self, d):
        self.i = (self.i + d) % 8
        for c, v in zip(self.coils, SEQ[self.i]):
            c.value(v)
        time.sleep_us(self.delay_us)

    def step(self, n):
        """Move n half-steps (signed). Backlash take-up is not counted in pos."""
        if n == 0:
            return
        d = 1 if n > 0 else -1
        if self.dir != 0 and d != self.dir:
            for _ in range(self.backlash):
                self._raw_step(d)
        self.dir = d
        for _ in range(abs(n)):
            self._raw_step(d)
        self.pos += n

    def goto(self, target):
        self.step(target - self.pos)

    def release(self):
        """De-energise the coils (stops the motor and driver getting warm)."""
        for c in self.coils:
            c.value(0)
