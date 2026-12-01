"""
main_v22.py   GE1501 AE1 robot (Raspberry Pi Pico, MicroPython)

Drives the walled corridor with three ultrasonic sensors, stops at the Task Decider,
times how long the Decider's flag is held in front of the IR sensor, then does that task:
about 3 s = buzzer, about 5 s = light, about 10 s = one 360 degree spin.

Rewrite of main_v21 for reliability (docs/AUDIT.md lists the problems, docs/DESIGN.md the plan):
  - fixed 25 Hz loop; every sensor read and every wait has a time limit
  - a sensor that is busy or hears nothing is never used as a distance
  - median filter; a missed reading is held for a few loops only, not forever
  - wall / opening / end decisions must be seen several loops in a row
  - damped PD steering (smooth deadband, clamped) instead of proportional only
  - bends are a gentle arc with the direction locked, not a full-power correction
  - wheel commands ramp; each motor has its own minimum power; motors always stop on any error

Copy this file to the Pico as main.py. MODE (section 1) picks the run or a test.

Wiring (unchanged from v21; see docs/HARDWARE.md)
  L298N motor driver   ENA GP10, IN1 GP11, IN2 GP12, IN3 GP13, IN4 GP14, ENB GP15
                       forward: left = IN2, right = IN3 (right motor is mounted reversed)
  Ultrasonic sensors   TRIG/ECHO: left GP16/GP17, front GP18/GP19, right GP20/GP21
                       left and right sensors point 45 degrees outwards
  IR sensor            OUT GP22 (reads 0 while the flag is in front of it)
  Buzzer               GP26 to GND (plain on/off pin: GP26 shares a PWM channel with ENA)
  LED strip            WS2812, 5 LEDs, data in GP27
"""

from machine import Pin, PWM, time_pulse_us
import time
import neopixel


# =====================================================================
# 1. SETTINGS: every number you might want to tune is here
# =====================================================================
# ---- What to run
MODE = "FULL_RUN"    # "FULL_RUN", "MOTOR_TEST", "SENSOR_TEST", "STRAIGHT_TEST" or "TURN_TEST"
DEBUG = False        # True: print one CSV line every DEBUG_EVERY loops over USB
DEBUG_EVERY = 5      # loops between printed lines (5 = 5 lines/s). Lower = more detail, more USB time
LOG_TO_FILE = False  # True: also keep the log and save it as run_N.csv on the Pico after stopping
LOG_MAX_LINES = 750  # lines kept in memory (750 = 30 s at 25 Hz). Higher risks running out of memory
STATE_LIGHTS = True  # True: LED strip shows the driving state (green follow, blue turn, orange recover)

# ---- Loop timing
LOOP_MS = 40         # ms per control loop (25 Hz). Three pings plus their gaps take up to ~40 ms,
                     # so lower values just make loops overrun
START_WAIT_MS = 1000 # ms after the start-up lights before moving (lights take ~2 s)

# ---- Pins (GP numbers). Motor tuples are (enable, forward, reverse)
LEFT_MOTOR_PINS = (10, 12, 11)    # ENA, IN2, IN1
RIGHT_MOTOR_PINS = (15, 13, 14)   # ENB, IN3, IN4 (right motor mounted reversed)
SONAR_PINS = {"L": (16, 17), "F": (18, 19), "R": (20, 21)}   # (TRIG, ECHO)
IR_PIN = 22
BUZZER_PIN = 26
STRIP_PIN = 27
STRIP_LEDS = 5
LED_PIN = 25
PWM_FREQ = 1000      # Hz motor PWM (unchanged since v1)

# ---- Motors (all in % of full power)
BASE_SPEED = 40      # straight-line speed. Higher = faster but larger swings; lower = calmer
MAX_SPEED = 55       # ceiling for any wheel command
LEFT_TRIM = 1.0      # multiplier for the left wheel. Lower it if the robot drifts right
RIGHT_TRIM = 0.92    # multiplier for the right wheel (stronger motor). Lower it if it drifts left
MIN_PWM_LEFT = 25    # lowest power that keeps the left wheel turning (find it in MOTOR_TEST).
MIN_PWM_RIGHT = 25   #   Too low: the wheel stalls in tight corrections. Too high: twitchy at low speed
ZERO_BELOW = 3       # commands smaller than this switch the wheel off instead of creeping
RAMP_PER_LOOP = 6    # largest change of a wheel command per loop (6 % per 40 ms = 0 to 40 % in 0.27 s).
                     # Higher = snappier but jerkier; lower = smoother but slower to react

# ---- Ultrasonic sensors
ECHO_TIMEOUT_US = 4000   # us to wait for an echo (4000 us = about 69 cm). A read can block at most twice
                         # this. Keep it above MAX_VALID_CM x 58 if you raise MAX_VALID_CM
MIN_VALID_CM = 2         # shorter readings are nonsense for an HC-SR04 and are ignored
MAX_VALID_CM = 65        # longer readings count as "no echo" (nothing near on that side)
GAP_LR_MS = 10           # pause after the left ping so the right sensor can't hear its echo
GAP_RF_MS = 5            # pause after the right ping (stray echoes faked a wall ahead in v20)
HOLD_LOOPS = 3           # loops a missed reading keeps its last good value before it is "unknown"
CONFIRM_LOOPS = 3        # loops in a row before a wall / opening / turn / end decision changes.
                         # Higher = ignores more glitches but reacts later (each loop = 40 ms)
COS45 = 0.7071           # side beams are at 45 degrees: beam length x 0.7071 = distance to the wall

# ---- Side walls (beam lengths along the 45 degree side sensors, cm)
SIDE_WALL_CM = 24        # reading below this = a wall beside the robot
SIDE_GAP_CM = 30         # good reading above this = an opening with a far wall behind it (a bend).
                         # At a bend the open side must read a NUMBER (30-65 cm) in SENSOR_TEST:
                         # "none" there looks like the Task Decider (see TUNING.md step 2)
CENTRE_SIDE_CM = 6.2     # distance to one wall (beam x 0.7071) when centred: measure in SENSOR_TEST.
                         # Used only when one wall is visible: too high pulls the robot towards it

# ---- Steering (PD on the distance from the corridor centre)
KP = 2.0             # % per cm off centre. Raise until it holds the centre; too high = weaving
KD = 0.6             # % per cm/s of sideways drift. Raise to calm a weave; too high = twitchy
DEADBAND_CM = 0.5    # cm off centre that is ignored (smoothly, with no jump at the edge)
D_FILTER = 0.3       # 0..1 smoothing of the drift rate. Lower = smoother but slower D term
MAX_CORR = 0.30      # largest steering correction, as a fraction of the base speed
SLOW_PER_CORR = 0.3  # base speed drops by this many % per % of correction (slower in big corrections)

# ---- Front wall and bends
SLOW_FROM_CM = 30    # front wall closer than this: ease the speed down towards TURN_SPEED
TURN_SPEED = 34      # % speed near a front wall. Keep close to BASE_SPEED: the rubric penalises slowing
TURN_OUTER = 46      # % outer wheel in a bend arc (bend = an opening seen on one side)
TURN_INNER = 28      # % inner wheel in a bend arc. Closer to TURN_OUTER = wider, gentler arc
ARC_START_CM = 22    # after an opening is confirmed, the arc starts once the front wall is this close.
                     # The 45 degree beam sees an opening ~14 cm before the wheels reach the corner,
                     # so turning at once cuts the inside corner. Higher = turns earlier (cuts the
                     # inside corner); lower = turns later (swings into the outer wall)
GAP_WAIT_MS = 700    # ...or after this long if the front can't be read
TURN_EXIT_CM = 25    # a bend arc ends once the front reads more than this (or no echo) and steering
                     # finishes the bend. Higher = longer arc, overshoots and swings back (v21's
                     # "overcorrecting on bends"); lower = hands over too early and turns twice
FRONT_TURN_CM = 10   # wall this close ahead: sharp turn towards the side with more room
FRONT_CLEAR_CM = 18  # a sharp turn ends once the front reads more than this (hysteresis)
SHARP_OUTER = 50     # % outer wheel in a sharp turn
SHARP_INNER = 0      # % inner wheel in a sharp turn (0 = pivot on the inner wheel)
TURN_MIN_MS = 300    # ms a turn lasts at least (stops turn / straight flip-flopping)
TURN_MAX_MS = 2500   # ms a turn may last at most, then it hands back to steering
FOLLOW_MIN_MS = 300  # ms of normal steering before another bend turn may start

# ---- End of course (same rule as v21): front wall close AND a side with no echo
STOP_CM = 12         # cm. Must be above FRONT_TURN_CM so the end is found before a sharp turn

# ---- Safety
NAV_TIMEOUT_S = 90       # s: give up driving after this (normal run is about 20 s)
STUCK_NEAR_CM = 15       # stuck check only when the front wall is closer than this...
STUCK_CHANGE_CM = 1.0    # ...and the front reading changes by less than this...
STUCK_MS = 1500          # ...for this long: back up (RECOVER)
BACKUP_SPEED = 35        # % reverse speed in RECOVER
BACKUP_MS = 600          # ms of reversing in RECOVER (includes ramping)
MAX_RECOVERIES = 3       # more recoveries than this: stop for good (FAILED, red lights)
FRONT_BLIND_MS = 400     # front sensor unreadable this long: drive at TURN_SPEED until it reads again

# ---- Task detection
FLAG_WAIT_S = 120    # s to wait for the flag after stopping
IR_DEBOUNCE_MS = 60  # ms the IR reading must stay changed before it counts (ignores flicker)
MIN_HOLD = 2.0       # s: flag held for less than this is ignored (a hand passing)
LIGHT_FROM = 4.0     # s: held less than this = buzzer (3 s signal)
SPIN_FROM = 7.5      # s: held at least this = spin (10 s signal); in between = light (5 s)
MAX_HOLD = 15.0      # s: flag still there after this = spin

# ---- Tasks
SONG = [(2000, 1.0)]     # buzzer notes: (frequency Hz, length s); 0 Hz = rest
LIGHT_TIME = 2.0         # s the strip stays on for the light task
GREEN = (0, 120, 0)      # light task colour (red, green, blue), each 0-255
SPIN_BACKUP_MS = 500     # ms reversing away from the Decider before the spin
SPIN_SPEED = 55          # % wheel power in the spin
SPIN_MS = 1400           # ms of spinning (plus ramps): tune on the robot until it turns exactly 360 degrees

# ---- Test modes
SENSOR_TEST_S = 120      # s SENSOR_TEST runs for
STRAIGHT_TEST_S = 8      # s STRAIGHT_TEST drives for (it also stops at a front wall)
TURN_TEST_TURNS = 1      # TURN_TEST stops after this many turns...
TURN_TEST_AFTER_MS = 1500  # ...plus this long, to watch the hand-over back to steering


# =====================================================================
# 2. HARDWARE SETUP (the only place pin objects are made)
# =====================================================================
def make_motor(pins):
    enable, forward, reverse = pins
    pwm = PWM(Pin(enable))
    pwm.freq(PWM_FREQ)
    pwm.duty_u16(0)
    return (pwm, Pin(forward, Pin.OUT, value=0), Pin(reverse, Pin.OUT, value=0))


LEFT_MOTOR = make_motor(LEFT_MOTOR_PINS)
RIGHT_MOTOR = make_motor(RIGHT_MOTOR_PINS)
SONAR = {}
for _name, (_trig, _echo) in SONAR_PINS.items():
    SONAR[_name] = (Pin(_trig, Pin.OUT, value=0), Pin(_echo, Pin.IN))
IR = Pin(IR_PIN, Pin.IN)
BUZZER = Pin(BUZZER_PIN, Pin.OUT, value=0)
STRIP = neopixel.NeoPixel(Pin(STRIP_PIN), STRIP_LEDS)
LED = Pin(LED_PIN, Pin.OUT, value=0)
OFF = (0, 0, 0)


def clamp(x, low, high):
    return max(low, min(high, x))


# =====================================================================
# 3. MOTORS
# =====================================================================
_command = [0.0, 0.0]    # last wheel commands after ramping (left, right), in %


def ramp(old, new, step):
    """Move from old towards new by at most step, so wheel power never jumps."""
    return clamp(new, old - step, old + step)


def duty_percent(power, trim, min_pwm):
    """Wheel command in % -> PWM duty in % for one motor. The trim is applied first and the
    minimum after, so the trim still works near the bottom of the range."""
    p = abs(power) * trim
    if p < ZERO_BELOW:
        return 0.0
    return clamp(p, min_pwm, 100.0)


def drive(motor, power, trim, min_pwm):
    """Set one motor: power in % (negative = reverse). Direction pins first, then the duty."""
    pwm, forward, reverse = motor
    duty = duty_percent(power, trim, min_pwm)
    forward.value(1 if (power > 0 and duty > 0) else 0)
    reverse.value(1 if (power < 0 and duty > 0) else 0)
    pwm.duty_u16(int(duty * 655))            # 655 = 1 % of the 0-65535 range


def set_motors(left, right):
    """Ask for wheel powers in % (-MAX_SPEED..MAX_SPEED, negative = reverse). Each call moves
    the actual command at most RAMP_PER_LOOP towards the request."""
    _command[0] = ramp(_command[0], clamp(left, -MAX_SPEED, MAX_SPEED), RAMP_PER_LOOP)
    _command[1] = ramp(_command[1], clamp(right, -MAX_SPEED, MAX_SPEED), RAMP_PER_LOOP)
    drive(LEFT_MOTOR, _command[0], LEFT_TRIM, MIN_PWM_LEFT)
    drive(RIGHT_MOTOR, _command[1], RIGHT_TRIM, MIN_PWM_RIGHT)


def stop_motors():
    """Both wheels off at once (no ramp)."""
    _command[0] = _command[1] = 0.0
    for pwm, forward, reverse in (LEFT_MOTOR, RIGHT_MOTOR):
        pwm.duty_u16(0)
        forward.value(0)
        reverse.value(0)


def run_for(left, right, ms):
    """Hold a wheel request for ms (ramping as usual). Used by tests and the spin task."""
    end = time.ticks_add(time.ticks_ms(), ms)
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        set_motors(left, right)
        time.sleep_ms(LOOP_MS)


# =====================================================================
# 4. SENSORS
# =====================================================================
OK, NO_ECHO, UNKNOWN = "ok", "none", "?"     # result of one ping
WALL, GAP, OPEN = "wall", "gap", "open"      # what one side looks like


def ping(name):
    """One ping from sensor "L", "F" or "R". Returns (status, cm):
       OK       a good echo, cm along the beam
       NO_ECHO  nothing heard within MAX_VALID_CM (open space)
       UNKNOWN  sensor still busy from its last ping, or a nonsense reading: can't tell
    Blocks for at most about 2 x ECHO_TIMEOUT_US."""
    trig, echo = SONAR[name]
    if echo.value() == 1:                    # still busy: pinging now would give garbage
        return UNKNOWN, 0.0
    trig.value(1)                            # 10 us trigger pulse
    time.sleep_us(10)
    trig.value(0)
    us = time_pulse_us(echo, 1, ECHO_TIMEOUT_US)
    if us < 0:                               # -1 or -2: timed out, nothing came back
        return NO_ECHO, 0.0
    cm = us / 58                             # sound: 58 us per cm, there and back
    if cm > MAX_VALID_CM:
        return NO_ECHO, 0.0
    if cm < MIN_VALID_CM:
        return UNKNOWN, 0.0
    return OK, cm


def read_all():
    """Ping left, right, then front, with gaps so no sensor hears another's echo."""
    left = ping("L")
    time.sleep_ms(GAP_LR_MS)
    right = ping("R")
    time.sleep_ms(GAP_RF_MS)
    front = ping("F")
    return left, front, right


def median(values):
    s = sorted(values)
    if len(s) == 2:
        return (s[0] + s[1]) / 2
    return s[len(s) // 2]


class Sonar:
    """One sensor's filtered reading: the median of its last 3 good readings. A missed reading
    keeps the old value for HOLD_LOOPS loops; after that the value is None (unknown)."""

    def __init__(self):
        self.history = []
        self.misses = 0
        self.status = UNKNOWN    # result of the latest ping
        self.raw = 0.0           # cm of the latest ping (0 unless OK)
        self.value = None        # filtered cm, or None = unknown

    def update(self, status, cm):
        self.status, self.raw = status, cm
        if status == OK:
            self.history.append(cm)
            if len(self.history) > 3:
                self.history.pop(0)
            self.misses = 0
        else:
            self.misses += 1
            if self.misses > HOLD_LOOPS:
                self.history = []
        self.value = median(self.history) if self.history else None
        return self.value


class Confirm:
    """A decision that only changes after the same new answer is seen `loops` times in a row.
    update(None) means "no evidence this loop" and leaves everything as it is."""

    def __init__(self, start, loops=CONFIRM_LOOPS):
        self.state = start
        self.loops = loops
        self.candidate = start
        self.count = 0

    def update(self, answer):
        if answer is None:
            return self.state
        if answer == self.state:
            self.count = 0
        elif answer == self.candidate:
            self.count += 1
        else:
            self.candidate, self.count = answer, 1
        if self.count >= self.loops:
            self.state, self.count = answer, 0
        return self.state


def below(sonar, cm):
    """Fresh evidence from this loop's ping that the sensor reads under cm: True or False, or
    None (sensor busy: no evidence). Held values never count, so one stray ping can't be held
    for several loops and pass a CONFIRM_LOOPS check on its own."""
    if sonar.status == NO_ECHO:
        return False
    if sonar.status != OK or sonar.value is None:
        return None
    return sonar.value < cm


def side_evidence(sonar):
    """What this loop's ping says about one side: WALL, GAP (an opening with a far wall
    behind it: a bend), OPEN (nothing heard), or None (can't tell: keep the last decision)."""
    if sonar.status == NO_ECHO:
        return OPEN
    if sonar.status != OK or sonar.value is None:
        return None
    if sonar.value < SIDE_WALL_CM:
        return WALL
    if sonar.value > SIDE_GAP_CM:
        return GAP
    return None                              # between the two thresholds: no change


# =====================================================================
# 5. STEERING (PD)
# =====================================================================
def deadband(error):
    """Ignore errors within DEADBAND_CM, without a jump at the edge."""
    if abs(error) <= DEADBAND_CM:
        return 0.0
    return error - DEADBAND_CM if error > 0 else error + DEADBAND_CM


def centre_error(left_cm, right_cm):
    """Distance from the corridor centre in cm (+ = robot is right of centre), from the side
    beams that see a wall (None = no wall on that side). Returns (error, which walls)."""
    if left_cm is not None and right_cm is not None:
        return (left_cm - right_cm) * COS45 / 2, "both"
    if left_cm is not None:
        return left_cm * COS45 - CENTRE_SIDE_CM, "left"
    if right_cm is not None:
        return CENTRE_SIDE_CM - right_cm * COS45, "right"
    return None, "none"


class Steering:
    """PD controller. update() takes the centre error in cm and returns a steering correction
    in % (+ = steer left). The D term uses how fast the error changes, smoothed."""

    def __init__(self):
        self.reset()

    def reset(self):
        """Forget the history, e.g. when the walls used for the error change, so the
        D term never sees a jump that is not real movement."""
        self.last_error = None
        self.rate = 0.0

    def update(self, error, dt, limit):
        if error is None:                    # no walls: drive straight, don't chase anything
            self.reset()
            return 0.0
        if self.last_error is not None and dt > 0:
            self.rate += D_FILTER * ((error - self.last_error) / dt - self.rate)
        self.last_error = error
        return clamp(KP * deadband(error) + KD * self.rate, -limit, limit)


# =====================================================================
# 6. NAVIGATION (state machine)
# =====================================================================
FOLLOW, TURN, RECOVER, END, FAILED = "follow", "turn", "recover", "end", "failed"
DRIVING = (FOLLOW, TURN, RECOVER)
LEFT, RIGHT = 1, -1


class Navigator:
    """Decides the wheel commands each loop from the three pings.

    FOLLOW   steer to the corridor centre (or along the one wall that is visible)
    TURN     an opening seen on one side (bend): once the front wall is ARC_START_CM away, a
             gentle arc towards it;
             or a wall close ahead: sharp turn towards the side with more room. The direction
             is locked; the turn ends when the front looks clear down the next leg.
    RECOVER  front wall close and not changing (pushing a wall): back up, then FOLLOW
    END      while following: front wall close and a side with no echo (the Task Decider).
             At a bend the open side gives a long echo (GAP), at the Decider none (OPEN).
    FAILED   run time limit or too many recoveries: stopped

    No state can last forever: TURN has TURN_MAX_MS, RECOVER has BACKUP_MS, and the whole
    run has NAV_TIMEOUT_S."""

    def __init__(self, now, find_end=True, bends=True):
        self.find_end = find_end         # False in the straight and turn tests
        self.bends = bends               # False in the straight test
        self.left, self.front, self.right = Sonar(), Sonar(), Sonar()
        self.left_side, self.right_side = Confirm(WALL), Confirm(WALL)
        self.at_end = Confirm(False)
        self.front_near = Confirm(False)
        self.front_clear = Confirm(False)
        self.steer = Steering()
        self.start = self.last_now = self.front_known = now
        self.turns_done = 0
        self.turn_done_at = now
        self.recoveries = 0
        self.brake = False               # True = main loop should cut the motors at once
        self.turn_dir, self.sharp = 0, False
        self.error, self.corr, self.base, self.cmd = None, 0.0, 0.0, (0.0, 0.0)
        self.enter(FOLLOW, now)

    def enter(self, state, now):
        self.state, self.since = state, now
        self.source = None
        self.steer.reset()
        self.stuck_front, self.stuck_since = None, now
        self.gap_since = None
        self.front_near = Confirm(False)     # each state collects its own evidence
        self.front_clear = Confirm(False)
        if state in (RECOVER, END, FAILED):
            self.brake = True

    # ---- sensing: filters and decisions, no driving
    def sense(self, raw, now):
        (ls, lcm), (fs, fcm), (rs, rcm) = raw
        self.left.update(ls, lcm)
        self.front.update(fs, fcm)
        self.right.update(rs, rcm)
        self.left_side.update(side_evidence(self.left))
        self.right_side.update(side_evidence(self.right))
        if fs != UNKNOWN:
            self.front_known = now

    def wall_reading(self, sonar, side):
        """The side's filtered reading if that side is a wall and the reading is in the wall
        range, else None. (While an opening is still being confirmed, its long reading must not
        steer the robot: that is what made v21 power towards openings.)"""
        if side.state == WALL and sonar.value is not None and sonar.value < SIDE_WALL_CM:
            return sonar.value
        return None

    def roomier_side(self):
        """LEFT or RIGHT: the side with more space. No echo counts as the most space."""
        def room(sonar, side):
            if side.state == OPEN or sonar.value is None:
                return 999.0
            return sonar.value
        left, right = room(self.left, self.left_side), room(self.right, self.right_side)
        if left == right:                    # no information: turn away from the nearer wall
            return LEFT if (self.steer.last_error or 0.0) >= 0 else RIGHT
        return LEFT if left > right else RIGHT

    # ---- one loop
    def step(self, raw, now):
        """Update with this loop's pings; return (left, right) wheel requests in %."""
        dt = max(0.001, time.ticks_diff(now, self.last_now) / 1000)
        self.last_now = now
        self.sense(raw, now)
        front = self.front.value

        if self.state not in DRIVING:
            return self.command(0, 0)
        if time.ticks_diff(now, self.start) > NAV_TIMEOUT_S * 1000:
            self.enter(FAILED, now)
            return self.command(0, 0)
        if self.find_end and self.state == FOLLOW:     # never mid-turn: grazing pings mislead
            side_open = self.left_side.state == OPEN or self.right_side.state == OPEN
            near = below(self.front, STOP_CM)
            if self.at_end.update(near and side_open if near is not None else None):
                self.enter(END, now)
                return self.command(0, 0)
        if self.state != RECOVER and self.stuck(front, now):
            self.recoveries += 1
            self.enter(FAILED if self.recoveries > MAX_RECOVERIES else RECOVER, now)
            if self.state == FAILED:
                return self.command(0, 0)

        if self.state == FOLLOW:
            return self.follow(front, now, dt)
        if self.state == TURN:
            return self.turn(front, now, dt)
        return self.recover(front, now, dt)

    def follow(self, front, now, dt):
        if self.front_near.update(below(self.front, FRONT_TURN_CM)):
            if not self.bends:               # straight test: a wall ahead ends the test
                self.enter(END, now)
                return self.command(0, 0)
            return self.start_turn(self.roomier_side(), True, now)
        if self.bends:
            gap_left = self.left_side.state == GAP
            gap_right = self.right_side.state == GAP
            if not (gap_left or gap_right):
                self.gap_since = None
            else:
                if self.gap_since is None:
                    self.gap_since = now     # opening confirmed: wait for the wheels to reach it
                wheels_there = (front is not None and front < ARC_START_CM) or \
                    time.ticks_diff(now, self.gap_since) >= GAP_WAIT_MS
                if wheels_there and time.ticks_diff(now, self.since) >= FOLLOW_MIN_MS:
                    if gap_left != gap_right:
                        return self.start_turn(LEFT if gap_left else RIGHT, False, now)
                    return self.start_turn(self.roomier_side(), False, now)

        error, source = centre_error(self.wall_reading(self.left, self.left_side),
                                     self.wall_reading(self.right, self.right_side))
        if source != self.source:            # walls used changed: restart the D term
            self.steer.reset()
            self.source = source
        base = self.base_speed(front, now)
        corr = self.steer.update(error, dt, MAX_CORR * base)
        base -= SLOW_PER_CORR * abs(corr)
        self.error, self.corr, self.base = error, corr, base
        return self.command(base - corr, base + corr)

    def base_speed(self, front, now):
        """BASE_SPEED, eased down towards TURN_SPEED as the front wall gets close, and
        TURN_SPEED while the front sensor can't be read."""
        base = BASE_SPEED
        if front is not None and front < SLOW_FROM_CM:
            share = (front - FRONT_TURN_CM) / (SLOW_FROM_CM - FRONT_TURN_CM)
            base = TURN_SPEED + (BASE_SPEED - TURN_SPEED) * clamp(share, 0.0, 1.0)
        if time.ticks_diff(now, self.front_known) > FRONT_BLIND_MS:
            base = min(base, TURN_SPEED)
        return base

    def start_turn(self, direction, sharp, now):
        self.turn_dir, self.sharp = direction, sharp
        self.enter(TURN, now)
        return self.turn_command()

    def turn(self, front, now, dt):
        if self.front_near.update(below(self.front, FRONT_TURN_CM)):
            self.sharp = True                # wall close ahead mid-bend: tighten, same direction
        in_turn = time.ticks_diff(now, self.since)
        if in_turn >= TURN_MIN_MS:           # done once the front looks clear down the next leg
            exit_cm = FRONT_CLEAR_CM if self.sharp else TURN_EXIT_CM
            near = below(self.front, exit_cm)
            if self.front_clear.update(None if near is None else not near):
                return self.end_turn(front, now, dt)
        if in_turn > TURN_MAX_MS:
            if front is not None and front < FRONT_TURN_CM:
                self.recoveries += 1
                self.enter(FAILED if self.recoveries > MAX_RECOVERIES else RECOVER, now)
                return self.command(0, 0)
            return self.end_turn(front, now, dt)
        return self.turn_command()

    def end_turn(self, front, now, dt):
        self.turns_done += 1
        self.turn_done_at = now
        self.enter(FOLLOW, now)
        return self.follow(front, now, dt)

    def turn_command(self):
        outer, inner = (SHARP_OUTER, SHARP_INNER) if self.sharp else (TURN_OUTER, TURN_INNER)
        self.error, self.corr, self.base = None, 0.0, (outer + inner) / 2
        if self.turn_dir == LEFT:
            return self.command(inner, outer)
        return self.command(outer, inner)

    def recover(self, front, now, dt):
        if time.ticks_diff(now, self.since) < BACKUP_MS:
            return self.command(-BACKUP_SPEED, -BACKUP_SPEED)
        self.enter(FOLLOW, now)
        return self.follow(front, now, dt)

    def stuck(self, front, now):
        """True when the front wall is close and has not moved for STUCK_MS (pushing a wall)."""
        if front is None or front > STUCK_NEAR_CM:
            self.stuck_front = None
            return False
        if self.stuck_front is None or abs(front - self.stuck_front) > STUCK_CHANGE_CM:
            self.stuck_front, self.stuck_since = front, now
            return False
        return time.ticks_diff(now, self.stuck_since) > STUCK_MS

    def command(self, left, right):
        self.cmd = (left, right)
        return left, right


# =====================================================================
# 7. TASK DETECTION
# =====================================================================
def flag_seen():
    return IR.value() == 0                   # the IR module reads 0 while the flag is there


def flag_hold_time():
    """Wait for the Task Decider's flag and time how long it stays. Returns seconds once the
    flag has gone (MAX_HOLD if it never goes), or None if no flag comes within FLAG_WAIT_S.
    A change only counts after IR_DEBOUNCE_MS, so one flicker can't cut the timing short."""
    start = time.ticks_ms()
    shown = False            # debounced flag state
    shown_at = start         # when the flag appeared
    changed_at = None        # when the raw reading started to differ from `shown`
    while True:
        now = time.ticks_ms()
        if flag_seen() == shown:
            changed_at = None
        elif changed_at is None:
            changed_at = now
        elif time.ticks_diff(now, changed_at) >= IR_DEBOUNCE_MS:
            shown = not shown
            if shown:
                shown_at = changed_at
            else:
                held = time.ticks_diff(changed_at, shown_at) / 1000
                if held >= MIN_HOLD:
                    return held
            changed_at = None
        if shown and time.ticks_diff(now, shown_at) > MAX_HOLD * 1000:
            return MAX_HOLD
        if not shown and time.ticks_diff(now, start) > FLAG_WAIT_S * 1000:
            return None
        time.sleep_ms(10)


def choose_task(held):
    """Hold time in s -> task name: about 3 s buzzer, 5 s light, 10 s spin."""
    if held < LIGHT_FROM:
        return "buzzer"
    if held < SPIN_FROM:
        return "light"
    return "spin"


# =====================================================================
# 8. TASKS
# =====================================================================
def task_buzzer():
    """Task 1: play SONG. Each note is the buzzer pin switched on and off at the note's
    frequency (GP26 can't be a PWM pin while ENA uses its channel)."""
    for freq, seconds in SONG:
        if freq <= 0:
            time.sleep_ms(int(seconds * 1000))
            continue
        half = 500000 // freq                # half a wave in microseconds
        for _ in range(int(freq * seconds)):
            BUZZER.value(1)
            time.sleep_us(half)
            BUZZER.value(0)
            time.sleep_us(half)
    BUZZER.value(0)


def task_light():
    """Task 2: LED strip on for LIGHT_TIME seconds."""
    show(GREEN)
    time.sleep_ms(int(LIGHT_TIME * 1000))
    show(OFF)


def task_spin():
    """Task 3: back away from the Decider, then one smooth turn on the spot (ramped up and
    down). Timed: there is no gyro, so SPIN_MS is calibrated by hand for 360 degrees."""
    run_for(-BACKUP_SPEED, -BACKUP_SPEED, SPIN_BACKUP_MS)
    run_for(0, 0, 300)                       # ramp down and settle
    run_for(SPIN_SPEED, -SPIN_SPEED, SPIN_MS)    # left forward, right back = clockwise
    run_for(0, 0, 400)                       # ramp down
    stop_motors()


TASKS = {"buzzer": task_buzzer, "light": task_light, "spin": task_spin}


# =====================================================================
# 9. LIGHTS AND LOG
# =====================================================================
STATE_COLOURS = {FOLLOW: (0, 20, 0), TURN: (0, 0, 30), RECOVER: (30, 12, 0),
                 END: OFF, FAILED: (40, 0, 0)}
_shown_state = [None]


def show(colour):
    STRIP.fill(colour)
    STRIP.write()


def show_state(state):
    """Strip colour for the driving state; written only when the state changes."""
    if STATE_LIGHTS and state != _shown_state[0]:
        _shown_state[0] = state
        show(STATE_COLOURS.get(state, OFF))


def startup_lights():
    """Green start-up sequence, about 2 s: sweep along the strip, two flashes, fade out."""
    show(OFF)
    for i in range(STRIP_LEDS):
        STRIP[i] = GREEN
        if i > 0:
            STRIP[i - 1] = (0, 25, 0)
        STRIP.write()
        time.sleep_ms(180)
    for colour in (OFF, GREEN, OFF, GREEN):
        show(colour)
        time.sleep_ms(150)
    for level in range(120, -1, -8):
        show((0, level, 0))
        time.sleep_ms(25)


def blink(colour, times):
    for _ in range(times):
        show(colour)
        time.sleep_ms(200)
        show(OFF)
        time.sleep_ms(200)


def fmt_ping(status, cm):
    return "%.1f" % cm if status == OK else status


def fmt_cm(value):
    return "" if value is None else "%.1f" % value


class Log:
    """One CSV line per loop: printed every DEBUG_EVERY loops if DEBUG, and kept in memory
    if LOG_TO_FILE (saved after the robot stops, so flash writes never slow the loop)."""
    HEADER = "t_ms,state,L,F,R,Lf,Ff,Rf,Lside,Rside,err,corr,base,cmdL,cmdR,overruns"

    def __init__(self):
        self.lines = []
        self.count = 0
        self.overruns = 0
        self.t0 = time.ticks_ms()
        if DEBUG:
            print(self.HEADER)

    def add(self, nav, raw, now):
        if not (DEBUG or LOG_TO_FILE):
            return
        self.count += 1
        keep = LOG_TO_FILE and len(self.lines) < LOG_MAX_LINES
        printing = DEBUG and self.count % DEBUG_EVERY == 0
        if not (keep or printing):
            return
        (ls, lcm), (fs, fcm), (rs, rcm) = raw
        line = "%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%.1f,%.0f,%.0f,%.0f,%d" % (
            time.ticks_diff(now, self.t0), nav.state,
            fmt_ping(ls, lcm), fmt_ping(fs, fcm), fmt_ping(rs, rcm),
            fmt_cm(nav.left.value), fmt_cm(nav.front.value), fmt_cm(nav.right.value),
            nav.left_side.state, nav.right_side.state, fmt_cm(nav.error),
            nav.corr, nav.base, nav.cmd[0], nav.cmd[1], self.overruns)
        if keep:
            self.lines.append(line)
        if printing:
            print(line)

    def save(self):
        if not (LOG_TO_FILE and self.lines):
            return
        try:
            import os
            number = 1 + len([f for f in os.listdir() if f.startswith("run_") and f.endswith(".csv")])
            with open("run_%d.csv" % number, "w") as f:
                f.write(self.HEADER + "\n")
                for line in self.lines:
                    f.write(line + "\n")
        except OSError:
            pass                             # a failed log must never stop the robot


# =====================================================================
# 10. RUNNING: the fixed-rate loop, the modes, and main
# =====================================================================
def drive_loop(nav, log, max_ms=0, stop_after_turns=0):
    """Run the navigator at LOOP_MS until it stops (END or FAILED), or max_ms passes, or
    (turn test) stop_after_turns turns have finished plus TURN_TEST_AFTER_MS."""
    start = next_loop = time.ticks_ms()
    while nav.state in DRIVING:
        now = time.ticks_ms()
        raw = read_all()
        left, right = nav.step(raw, now)
        if nav.brake:                        # new state wants the wheels stopped at once
            stop_motors()
            nav.brake = False
        if nav.state in DRIVING:
            set_motors(left, right)
        show_state(nav.state)
        log.add(nav, raw, now)
        if max_ms and time.ticks_diff(now, start) > max_ms:
            break
        if (stop_after_turns and nav.turns_done >= stop_after_turns
                and time.ticks_diff(now, nav.turn_done_at) > TURN_TEST_AFTER_MS):
            break
        next_loop = time.ticks_add(next_loop, LOOP_MS)
        wait = time.ticks_diff(next_loop, time.ticks_ms())
        if wait > 0:
            time.sleep_ms(wait)
        else:                                # loop ran late: count it and restart the timing
            log.overruns += 1
            next_loop = time.ticks_ms()
    stop_motors()
    show_state(nav.state)


def full_run():
    """Navigation, then task detection, then the chosen task."""
    log = Log()
    nav = Navigator(time.ticks_ms())
    drive_loop(nav, log)
    log.save()
    if nav.state != END:                     # gave up: red lights stay on
        return
    held = flag_hold_time()
    if held is None:
        blink((40, 0, 0), 5)                 # no flag came
        return
    TASKS[choose_task(held)]()


def motor_test():
    """Robot on a stand: each wheel both ways, then a slow power sweep per wheel (note the %
    at which each wheel starts turning: that is MIN_PWM_*), then both wheels at BASE_SPEED
    with the trims (on the floor, it should drive straight)."""
    for name, motor in (("left", LEFT_MOTOR), ("right", RIGHT_MOTOR)):
        for label, power in (("forward", 40), ("reverse", -40)):
            print("%s wheel %s" % (name, label))
            drive(motor, power, 1.0, 0)
            time.sleep_ms(1500)
            stop_motors()
            time.sleep_ms(500)
    for name, motor in (("left", LEFT_MOTOR), ("right", RIGHT_MOTOR)):
        for power in range(10, 52, 2):
            print("%s wheel at %d %%" % (name, power))
            drive(motor, power, 1.0, 0)
            time.sleep_ms(700)
        stop_motors()
        time.sleep_ms(1000)
    print("both wheels at BASE_SPEED with trims")
    run_for(BASE_SPEED, BASE_SPEED, 3000)
    stop_motors()


def sensor_test():
    """No driving: five times a second print each sensor's latest ping, filtered value and
    side decision, and the centre error. Put the robot at known distances to check them."""
    nav = Navigator(time.ticks_ms(), find_end=False)
    end = time.ticks_add(time.ticks_ms(), SENSOR_TEST_S * 1000)
    count = 0
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        raw = read_all()
        nav.sense(raw, time.ticks_ms())
        count += 1
        if count % 5 == 0:
            error, source = centre_error(nav.wall_reading(nav.left, nav.left_side),
                                         nav.wall_reading(nav.right, nav.right_side))
            (ls, lcm), (fs, fcm), (rs, rcm) = raw
            print("L %5s (%5s %-4s)  F %5s (%5s)  R %5s (%5s %-4s)  perp L %s R %s  error %s [%s]" % (
                fmt_ping(ls, lcm), fmt_cm(nav.left.value), nav.left_side.state,
                fmt_ping(fs, fcm), fmt_cm(nav.front.value),
                fmt_ping(rs, rcm), fmt_cm(nav.right.value), nav.right_side.state,
                fmt_cm(None if nav.left.value is None else nav.left.value * COS45),
                fmt_cm(None if nav.right.value is None else nav.right.value * COS45),
                fmt_cm(error), source))
        time.sleep_ms(LOOP_MS)


def straight_test():
    """Steering only (no bend turns, no end check) for STRAIGHT_TEST_S, stopping at a front
    wall. For tuning KP and KD on a straight leg."""
    log = Log()
    drive_loop(Navigator(time.ticks_ms(), find_end=False, bends=False), log,
               max_ms=STRAIGHT_TEST_S * 1000)
    log.save()


def turn_test():
    """Normal driving without the end check; stops TURN_TEST_AFTER_MS after TURN_TEST_TURNS
    turns. Start it a little before a bend to tune the arc and the hand-over."""
    log = Log()
    drive_loop(Navigator(time.ticks_ms(), find_end=False), log,
               max_ms=NAV_TIMEOUT_S * 1000, stop_after_turns=TURN_TEST_TURNS)
    log.save()


MODES = {"FULL_RUN": full_run, "MOTOR_TEST": motor_test, "SENSOR_TEST": sensor_test,
         "STRAIGHT_TEST": straight_test, "TURN_TEST": turn_test}


def main():
    try:
        stop_motors()
        startup_lights()                     # about 2 s...
        time.sleep_ms(START_WAIT_MS)         # ...plus this: time to put the robot down
        LED.value(1)
        MODES[MODE]()
    finally:                                 # however the program ends, nothing keeps running
        stop_motors()
        BUZZER.value(0)
        LED.value(0)


if __name__ == "__main__":
    main()
