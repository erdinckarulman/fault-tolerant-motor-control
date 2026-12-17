"""
A08 D2 hardware access: L298N motor driver, LM393 optical sensor, ADS1115.

Requires: pigpiod running, python3-pigpio, python3-smbus2.
References:
  - pigpio Python API: https://abyz.me.uk/rpi/pigpio/python.html
  - TI ADS1115 data sheet (SBAS444), config register layout, section 8.6.3
"""
import collections
import time
import pigpio
from smbus2 import SMBus

# GPIO, BCM numbering (circuit v04, 06.12.2026)
PIN_ENA = 18              # L298N ENA, hardware PWM0, header pin 12
PIN_IN1 = 23              # L298N IN1, header pin 16
PIN_IN2 = 24              # L298N IN2, header pin 18
PIN_OPT = 17              # LM393 DO, header pin 11; LM393 at 3.3 V, DO direct to GPIO17 (no level shifter)

PWM_FREQ_HZ = 1000
SLOTS = 20                # encoder disk
GLITCH_US = 20            # ignore edges shorter than 20 us; 100 us lost ~27 % of real edges to PWM noise (test 09.12.2026)
OPT_TIMEOUT_US = 250_000  # no edge for 0,25 s -> speed 0

I2C_BUS = 1
ADS_ADDR = 0x48           # ADDR to GND
ADS_LSB_V = 4.096 / 32768 # PGA +-4,096 V -> 125 uV per bit
BEMF_SETTLE_S = 0.0008    # wait after ENA low before converting


def connect():
    """Return a connected pigpio handle or raise a readable error."""
    pi = pigpio.pi()
    if not pi.connected:
        raise RuntimeError("pigpiod not running: sudo systemctl start pigpiod")
    return pi


class Motor:
    """L298N bridge A: IN1/IN2 set direction (forward only), ENA gets hardware PWM."""

    def __init__(self, pi):
        self.pi = pi
        self.duty = 0.0
        for pin in (PIN_ENA, PIN_IN1, PIN_IN2):
            pi.set_mode(pin, pigpio.OUTPUT)
            pi.write(pin, 0)
        pi.write(PIN_IN1, 1)              # forward

    def set_duty(self, duty):
        """duty in % (0 ... 100)."""
        self.duty = max(0.0, min(duty, 100.0))
        if self.duty > 0.0:               # direction again every time: another program's stop() left IN1 = 0 and the motor dead (14.12.2026)
            self.pi.write(PIN_IN1, 1)
            self.pi.write(PIN_IN2, 0)
        self.pi.hardware_PWM(PIN_ENA, PWM_FREQ_HZ, int(self.duty * 10_000))

    def ena_off(self):
        """ENA low without changing self.duty (Back-EMF window)."""
        self.pi.hardware_PWM(PIN_ENA, PWM_FREQ_HZ, 0)

    def stop(self):
        """Safe state: ENA low (coast), IN1 = IN2 = 0."""
        self.duty = 0.0
        self.pi.hardware_PWM(PIN_ENA, 0, 0)
        self.pi.write(PIN_ENA, 0)
        self.pi.write(PIN_IN1, 0)
        self.pi.write(PIN_IN2, 0)


class OpticalSensor:
    """
    Speed from the LM393 falling edges, timed with pigpio hardware ticks (microseconds).
    rpm() uses the time between the newest edge of this call and the newest edge of an earlier
    call, so it measures the real period instead of counting a few edges per 50 ms. It goes back
    one full turn (SLOTS edges) if that is not older than OPT_TIMEOUT_US: the slots are not evenly
    spaced, and over 5 edges per cycle the reading at 300 min^-1 jumped by +/-50 (test 12.12.2026).
    """

    def __init__(self, pi):
        self.pi = pi
        self._snap = (0, None)            # (edge count, tick of the newest edge), one assignment = atomic
        self._hist = collections.deque(maxlen=8)   # snapshots of the earlier calls that saw new edges
        self._rpm = 0.0
        self.fresh = False                # True if rpm() saw new edges (not a held value)
        pi.set_mode(PIN_OPT, pigpio.INPUT)
        pi.set_glitch_filter(PIN_OPT, GLITCH_US)
        self._cb = pi.callback(PIN_OPT, pigpio.FALLING_EDGE, self._edge)

    def _edge(self, gpio, level, tick):
        self._snap = (self._snap[0] + 1, tick)

    def rpm(self):
        count, tick = self._snap
        self.fresh = count > (self._hist[-1][0] if self._hist else 0)
        if self.fresh:
            if self._hist:
                ref = self._hist[-1]
                for h in reversed(self._hist):
                    if pigpio.tickDiff(h[1], tick) > OPT_TIMEOUT_US:
                        break
                    ref = h
                    if count - h[0] >= SLOTS:
                        break
                dt = pigpio.tickDiff(ref[1], tick)   # handles the 32-bit wrap
                if dt > 0:
                    self._rpm = 60e6 * (count - ref[0]) / (SLOTS * dt)
            self._hist.append((count, tick))
        elif tick is None or pigpio.tickDiff(tick, self.pi.get_current_tick()) > OPT_TIMEOUT_US:
            self._rpm = 0.0
        return self._rpm

    def close(self):
        self._cb.cancel()


class ADS1115:
    """Single-shot reads via smbus2, PGA +-4,096 V, 860 SPS."""

    MUX_DIFF_01 = 0b000   # AIN0 - AIN1 (motor terminal voltage)

    def __init__(self):
        self.bus = SMBus(I2C_BUS)

    def read(self, mux):
        """One conversion, input voltage in V (ADC side). Raises OSError on I2C trouble."""
        cfg = (1 << 15) | (mux << 12) | (0b001 << 9) | (1 << 8) | (0b111 << 5) | 0b11
        self.bus.write_i2c_block_data(ADS_ADDR, 0x01, [cfg >> 8, cfg & 0xFF])
        for _ in range(20):               # 860 SPS -> about 1,2 ms; OS bit = 1 when done
            hi, lo = self.bus.read_i2c_block_data(ADS_ADDR, 0x01, 2)
            if hi & 0x80:
                break
        else:
            raise OSError("ADS1115 conversion timeout")
        hi, lo = self.bus.read_i2c_block_data(ADS_ADDR, 0x00, 2)
        code = (hi << 8) | lo
        if code & 0x8000:
            code -= 1 << 16
        return code * ADS_LSB_V

    def close(self):
        self.bus.close()


def bemf_sample(motor, ads, divider_factor):
    """
    Back-EMF measurement: ENA low, wait for the inductive current to decay,
    one differential conversion, restore PWM.
    Returns (motor voltage in V, window length in ms).
    """
    duty = motor.duty
    t0 = time.perf_counter()
    motor.ena_off()
    try:
        time.sleep(BEMF_SETTLE_S)
        v_adc = ads.read(ADS1115.MUX_DIFF_01)
    finally:
        motor.set_duty(duty)
    window_ms = (time.perf_counter() - t0) * 1000.0
    return abs(v_adc) * divider_factor, window_ms   # abs: sign of AIN0-AIN1 not confirmed yet, one direction only
