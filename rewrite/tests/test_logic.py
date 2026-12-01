"""Off-robot tests for the logic in main_v22.py (filters, steering, motors, state machine,
task choice). Plain Python 3, nothing to install:

    python3 -m unittest discover -s rewrite/tests -v

The Pico's `machine`, `time` and `neopixel` modules are replaced by the small fakes below, and
main_v22.py is imported under its own name so the robot program itself doesn't start.
"""
import importlib.util
import os
import sys
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
PROGRAM = os.path.join(os.path.dirname(HERE), "main_v22.py")


# ---------------------------------------------------------------- fake Pico
class Clock:
    ms = 0


class FakePin:
    IN, OUT = 0, 1
    levels = {}                  # pin number -> value, or a function of the clock

    def __init__(self, pin, mode=-1, value=None):
        self.pin = pin
        if value is not None:
            FakePin.levels[pin] = value

    def value(self, v=None):
        if v is None:
            level = FakePin.levels.get(self.pin, 0)
            return level(Clock.ms) if callable(level) else level
        FakePin.levels[self.pin] = v
        return None


class FakePWM:
    duties = {}

    def __init__(self, pin):
        self.pin = pin.pin

    def freq(self, f):
        pass

    def duty_u16(self, d):
        FakePWM.duties[self.pin] = d


def sleep_ms(ms):
    Clock.ms += ms


fake_machine = types.ModuleType("machine")
fake_machine.Pin, fake_machine.PWM = FakePin, FakePWM
fake_machine.time_pulse_us = lambda pin, level, timeout: -2
fake_time = types.ModuleType("time")
fake_time.ticks_ms = lambda: Clock.ms
fake_time.ticks_diff = lambda a, b: a - b
fake_time.ticks_add = lambda a, b: a + b
fake_time.sleep_ms = sleep_ms
fake_time.sleep_us = lambda us: None
fake_neopixel = types.ModuleType("neopixel")


class FakeStrip:
    def __init__(self, pin, n):
        self.buf = [(0, 0, 0)] * n

    def __setitem__(self, i, c):
        self.buf[i] = c

    def fill(self, c):
        self.buf = [c] * len(self.buf)

    def write(self):
        pass


fake_neopixel.NeoPixel = FakeStrip


def load_program():
    saved = {k: sys.modules.get(k) for k in ("machine", "time", "neopixel")}
    sys.modules.update(machine=fake_machine, time=fake_time, neopixel=fake_neopixel)
    try:
        spec = importlib.util.spec_from_file_location("main_v22", PROGRAM)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v
    return module


m = load_program()

# pings as the navigator receives them
def ok(cm):
    return (m.OK, float(cm))


NONE = (m.NO_ECHO, 0.0)
BUSY = (m.UNKNOWN, 0.0)
CENTRED = 8.8                    # side beam reading when centred (about CENTRE_SIDE_CM / 0.7071)


class Drive:
    """Feeds a Navigator one loop at a time, LOOP_MS apart."""

    def __init__(self, **kw):
        self.now = 0
        self.nav = m.Navigator(self.now, **kw)

    def step(self, left, front, right, loops=1):
        out = None
        for _ in range(loops):
            self.now += m.LOOP_MS
            out = self.nav.step((left, front, right), self.now)
        return out


# ---------------------------------------------------------------- tests
class TestFilters(unittest.TestCase):
    def test_median(self):
        self.assertEqual(m.median([5]), 5)
        self.assertEqual(m.median([4, 6]), 5)
        self.assertEqual(m.median([9, 1, 5]), 5)

    def test_single_spike_is_ignored(self):
        s = m.Sonar()
        for cm in (10, 10, 50):
            s.update(m.OK, cm)
        self.assertEqual(s.value, 10)

    def test_missed_reading_held_then_unknown(self):
        s = m.Sonar()
        s.update(m.OK, 12)
        for _ in range(m.HOLD_LOOPS):
            s.update(m.NO_ECHO, 0)
            self.assertEqual(s.value, 12)
        s.update(m.NO_ECHO, 0)
        self.assertIsNone(s.value)

    def test_busy_sensor_is_not_open(self):
        s = m.Sonar()
        s.update(m.UNKNOWN, 0)
        self.assertIsNone(m.side_evidence(s))
        s.update(m.NO_ECHO, 0)
        self.assertEqual(m.side_evidence(s), m.OPEN)

    def test_side_classes(self):
        for cm, expected in ((10, m.WALL), (40, m.GAP), (27, None)):
            s = m.Sonar()
            s.update(m.OK, cm)
            self.assertEqual(m.side_evidence(s), expected, cm)

    def test_confirm_needs_loops_in_a_row(self):
        c = m.Confirm(m.WALL, loops=3)
        c.update(m.GAP)
        c.update(m.GAP)
        c.update(m.WALL)             # interrupted: start again
        c.update(m.GAP)
        c.update(None)               # no evidence: no change either way
        c.update(m.GAP)
        self.assertEqual(c.state, m.WALL)
        c.update(m.GAP)
        self.assertEqual(c.state, m.GAP)


class TestSteering(unittest.TestCase):
    def test_deadband_is_smooth(self):
        self.assertEqual(m.deadband(m.DEADBAND_CM * 0.9), 0.0)
        self.assertAlmostEqual(m.deadband(m.DEADBAND_CM + 0.1), 0.1)
        self.assertAlmostEqual(m.deadband(-(m.DEADBAND_CM + 0.5)), -0.5)

    def test_error_sign(self):
        # longer left beam = closer to the right wall = right of centre = positive
        error, source = m.centre_error(12, 6)
        self.assertGreater(error, 0)
        self.assertEqual(source, "both")
        self.assertGreater(m.centre_error(None, 6)[0], 0)
        self.assertLess(m.centre_error(6, None)[0], 0)
        self.assertEqual(m.centre_error(None, None), (None, "none"))

    def test_pd_direction_and_limit(self):
        s = m.Steering()
        self.assertGreater(s.update(2.0, 0.04, 100), 0)       # right of centre: steer left
        self.assertEqual(s.update(50.0, 0.04, 12.0), 12.0)    # clamped
        self.assertEqual(s.update(None, 0.04, 12.0), 0.0)     # no walls: straight
        self.assertIsNone(s.last_error)

    def test_d_term_damps(self):
        approaching = m.Steering()
        approaching.update(3.0, 0.04, 100)
        moving_back = approaching.update(2.0, 0.04, 100)      # error shrinking
        steady = m.Steering()
        steady.update(2.0, 0.04, 100)
        self.assertLess(moving_back, steady.update(2.0, 0.04, 100))


class TestMotors(unittest.TestCase):
    def test_ramp(self):
        self.assertEqual(m.ramp(0, 40, 6), 6)
        self.assertEqual(m.ramp(40, 0, 6), 34)
        self.assertEqual(m.ramp(10, 12, 6), 12)

    def test_duty_minimum_and_trim(self):
        self.assertEqual(m.duty_percent(2, 1.0, 25), 0)          # tiny = off
        self.assertEqual(m.duty_percent(10, 1.0, 25), 25)        # raised to the minimum
        self.assertAlmostEqual(m.duty_percent(40, 0.92, 25), 36.8)   # trim kept

    def test_set_motors_ramps_and_sets_direction(self):
        m.stop_motors()
        m.set_motors(40, -40)
        left_en, right_en = m.LEFT_MOTOR_PINS[0], m.RIGHT_MOTOR_PINS[0]
        self.assertEqual(FakePWM.duties[left_en], int(m.MIN_PWM_LEFT * 655))  # 6 % -> minimum
        self.assertEqual(FakePin.levels[m.LEFT_MOTOR_PINS[1]], 1)    # left forward
        self.assertEqual(FakePin.levels[m.RIGHT_MOTOR_PINS[2]], 1)   # right reverse
        m.stop_motors()
        self.assertEqual(FakePWM.duties[left_en], 0)
        self.assertEqual(FakePWM.duties[right_en], 0)


class TestNavigator(unittest.TestCase):
    def test_centred_drives_straight(self):
        d = Drive()
        left, right = d.step(ok(CENTRED), NONE, ok(CENTRED), loops=5)
        self.assertEqual(d.nav.state, m.FOLLOW)
        self.assertAlmostEqual(left, right, delta=0.5)
        self.assertAlmostEqual(left, m.BASE_SPEED, delta=1)

    def test_one_long_reading_does_not_steer_or_turn(self):
        d = Drive()
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=5)
        left, right = d.step(ok(CENTRED), NONE, ok(45))           # one stray long echo
        self.assertEqual(d.nav.state, m.FOLLOW)
        self.assertAlmostEqual(left, right, delta=1)              # not "power to the right"

    def test_opening_turns_only_when_front_wall_near(self):
        d = Drive()
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=10)
        d.step(ok(CENTRED), ok(40), ok(45), loops=10)             # opening, front still far
        self.assertEqual(d.nav.state, m.FOLLOW)
        self.assertEqual(d.nav.right_side.state, m.GAP)
        d.step(ok(CENTRED), ok(m.ARC_START_CM - 1), ok(45))      # median still says 40...
        self.assertEqual(d.nav.state, m.FOLLOW)
        d.step(ok(CENTRED), ok(m.ARC_START_CM - 1), ok(45))      # ...a second reading moves it
        self.assertEqual(d.nav.state, m.TURN)
        self.assertEqual(d.nav.turn_dir, m.RIGHT)
        left, right = d.step(ok(30), ok(m.ARC_START_CM - 2), ok(45), loops=3)   # left looks open too
        self.assertEqual(d.nav.turn_dir, m.RIGHT)                 # locked
        self.assertGreater(left, right)

    def test_turn_ends_when_front_clear(self):
        d = Drive()
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=10)
        d.step(ok(CENTRED), ok(20), ok(45), loops=10)
        self.assertEqual(d.nav.state, m.TURN)
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=m.CONFIRM_LOOPS + 8)
        self.assertEqual(d.nav.state, m.FOLLOW)
        self.assertEqual(d.nav.turns_done, 1)

    def test_turn_has_a_time_limit(self):
        d = Drive()
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=10)
        d.step(ok(CENTRED), ok(20), ok(45), loops=10)
        self.assertEqual(d.nav.state, m.TURN)
        d.step(ok(CENTRED), ok(20), ok(45), loops=m.TURN_MAX_MS // m.LOOP_MS + 2)
        self.assertNotEqual(d.nav.state, m.TURN)

    def test_end_needs_front_close_and_side_with_no_echo(self):
        d = Drive()
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=5)
        d.step(BUSY, ok(m.STOP_CM - 2), ok(CENTRED), loops=10)    # busy left is NOT open
        self.assertNotEqual(d.nav.state, m.END)
        d = Drive()
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=5)
        d.step(NONE, ok(16), ok(CENTRED), loops=m.CONFIRM_LOOPS)  # left opens before the Decider
        d.step(NONE, ok(m.STOP_CM - 2), ok(CENTRED), loops=m.CONFIRM_LOOPS + 1)
        self.assertEqual(d.nav.state, m.END)
        self.assertTrue(d.nav.brake)

    def test_single_short_front_ping_does_nothing(self):
        d = Drive()
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=5)
        d.step(ok(CENTRED), ok(5), ok(CENTRED))                   # cross-talk spike
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=3)
        self.assertEqual(d.nav.state, m.FOLLOW)

    def test_wall_close_ahead_gives_sharp_turn_to_open_side(self):
        d = Drive()
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=5)
        d.step(ok(CENTRED), ok(m.FRONT_TURN_CM - 2), ok(20), loops=m.CONFIRM_LOOPS + 1)
        self.assertEqual(d.nav.state, m.TURN)
        self.assertTrue(d.nav.sharp)
        self.assertEqual(d.nav.turn_dir, m.RIGHT)

    def test_stuck_backs_up_then_gives_up(self):
        d = Drive(find_end=False)
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=5)
        d.step(ok(CENTRED), ok(13), ok(CENTRED), loops=m.STUCK_MS // m.LOOP_MS + 3)
        self.assertEqual(d.nav.state, m.RECOVER)
        left, right = d.step(ok(CENTRED), ok(13), ok(CENTRED))
        self.assertLess(left, 0)
        self.assertLess(right, 0)
        d.step(ok(CENTRED), ok(13), ok(CENTRED), loops=m.BACKUP_MS // m.LOOP_MS + 2)
        self.assertEqual(d.nav.state, m.FOLLOW)
        for _ in range(m.MAX_RECOVERIES + 1):
            d.step(ok(CENTRED), ok(13), ok(CENTRED), loops=(m.STUCK_MS + m.BACKUP_MS) // m.LOOP_MS + 5)
        self.assertEqual(d.nav.state, m.FAILED)

    def test_run_time_limit(self):
        d = Drive()
        d.step(ok(CENTRED), NONE, ok(CENTRED), loops=m.NAV_TIMEOUT_S * 1000 // m.LOOP_MS + 2)
        self.assertEqual(d.nav.state, m.FAILED)


class TestTasks(unittest.TestCase):
    def test_choose_task(self):
        self.assertEqual(m.choose_task(3.0), "buzzer")
        self.assertEqual(m.choose_task(5.0), "light")
        self.assertEqual(m.choose_task(10.0), "spin")
        self.assertEqual(set(m.TASKS), {"buzzer", "light", "spin"})

    def flag(self, on_ms, off_ms, flicker_ms=None):
        """IR pin reads 0 (flag) between on_ms and off_ms, with an optional 20 ms flicker."""
        def level(now):
            if flicker_ms is not None and flicker_ms <= now < flicker_ms + 20:
                return 1
            return 0 if on_ms <= now < off_ms else 1
        FakePin.levels[m.IR_PIN] = level

    def test_hold_time_and_flicker(self):
        Clock.ms = 0
        self.flag(1000, 11000, flicker_ms=4000)      # 10 s hold with a flicker at 3 s
        held = m.flag_hold_time()
        self.assertAlmostEqual(held, 10.0, delta=0.1)
        self.assertEqual(m.choose_task(held), "spin")

    def test_short_hold_ignored(self):
        Clock.ms = 0
        self.flag(1000, 2000)                        # 1 s: a hand passing, ignored...
        FakePin.levels[m.IR_PIN] = lambda now: 0 if (1000 <= now < 2000 or 5000 <= now < 8000) else 1
        self.assertAlmostEqual(m.flag_hold_time(), 3.0, delta=0.1)   # ...then a 3 s flag

    def test_no_flag_times_out(self):
        Clock.ms = 0
        FakePin.levels[m.IR_PIN] = 1
        self.assertIsNone(m.flag_hold_time())
        self.assertGreaterEqual(Clock.ms, m.FLAG_WAIT_S * 1000)


if __name__ == "__main__":
    unittest.main()
