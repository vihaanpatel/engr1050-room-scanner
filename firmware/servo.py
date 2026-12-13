# servo.py -- SG90 hobby servo on a hardware PWM pin.
from machine import Pin, PWM


class Servo:
    def __init__(self, pin, min_us=600, max_us=2400, freq=50):
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(freq)
        self.min_us = min_us
        self.max_us = max_us
        self.period_us = 1000000 // freq

    def angle(self, deg):
        deg = max(0, min(180, deg))
        us = self.min_us + (self.max_us - self.min_us) * deg / 180
        self.pwm.duty_u16(int(us / self.period_us * 65535))

    def off(self):
        self.pwm.duty_u16(0)
