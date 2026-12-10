"""
main_v24LOOPS.py   GE1501 AE1 robot (Raspberry Pi Pico, MicroPython)

Runs laps forever:
  1. Drive to the Task Decider, read the flag, do the task, turn 180.
  2. Drive back to the start (no task here), spin 360, turn 180.
  3. Repeat.

Wiring
  L298N motor driver   ENA GP10, IN1 GP11, IN2 GP12, IN3 GP13, IN4 GP14, ENB GP15
                       (right motor is mounted reversed)
  Ultrasonic sensors   TRIG/ECHO: left GP16/GP17, front GP18/GP19, right GP20/GP21
                       (left and right sensors point 45 degrees outwards)
  IR sensor            OUT GP22 (reads 0 while the flag is in front of it)
  Buzzer               GP26 to GND
  LED strip            WS2812, 5 LEDs, data in GP27
"""

from machine import Pin, PWM, time_pulse_us
import time
import neopixel

# SETTINGS: DRIVING (speeds in % motor power, distances in cm)
BASE_SPEED = 30
MIN_SPEED = 25       # below this the motors stall
MAX_SPEED = 50
LEFT_TRIM = 1.0      # power multipliers to balance the motors
RIGHT_TRIM = 1.25
KP = 1.5             # steering: % power change per cm off centre
DEADBAND = 1.5       # centring error ignored below this
FRONT_TURN_CM = 8    # wall closer than this ahead -> pivot
MAX_CM = 65          # readings are capped here; a miss reads MAX_CM
SIDE_MAX_CM = 65     # side readings longer than this are ignored
STOP_CM = 10         # end of course = front closer than this AND a side open...
END_CONFIRM = 3      # ...for this many loops in a row
RUN_TIMEOUT_MS = 60000  # safety: stop if one leg isn't finished within 60 s

# SETTINGS: TASKS (times in seconds)
# Flag signals: 2 s = buzzer, 5 s = light, 10 s = spin
MIN_HOLD = 1.0       # shorter flag sightings are ignored
LIGHT_FROM = 3.5     # held less than this = buzzer
SPIN_FROM = 7.5      # held at least this = spin; in between = light
SONG = [(2000, 1.0)]     # (frequency Hz, length s) per note, 0 Hz = rest
LIGHT_TIME = 2.0
GREEN = (0, 120, 0)  # (red, green, blue), each 0-255
BACKUP_TIME = 0.3
BACKUP_SPEED = 50
BACKUP_RIGHT_TRIM = 1.55  # right motor is weaker in reverse
SPIN_SPEED = 55      # capped at MAX_SPEED
SPIN_TIME = 1.118    # one full 360 degrees
HALF_TURN_TIME = SPIN_TIME / 2   # 180 degrees


# HARDWARE SETUP
# Motors: (speed pin, forward pin, reverse pin)
LEFT_MOTOR = (PWM(Pin(10)), Pin(12, Pin.OUT), Pin(11, Pin.OUT))     # ENA, IN2, IN1
RIGHT_MOTOR = (PWM(Pin(15)), Pin(13, Pin.OUT), Pin(14, Pin.OUT))    # ENB, IN3, IN4
LEFT_MOTOR[0].freq(1000)
RIGHT_MOTOR[0].freq(1000)

# Ultrasonic sensors: (TRIG pin, ECHO pin)
SONAR = {"L": (Pin(16, Pin.OUT, value=0), Pin(17, Pin.IN)),
         "F": (Pin(18, Pin.OUT, value=0), Pin(19, Pin.IN)),
         "R": (Pin(20, Pin.OUT, value=0), Pin(21, Pin.IN))}

IR = Pin(22, Pin.IN)                     # 0 = flag in front, 1 = clear
BUZZER = Pin(26, Pin.OUT, value=0)
STRIP = neopixel.NeoPixel(Pin(27), 5)
OFF = (0, 0, 0)


# MOTOR CONTROL
def limit(power):
    """Clamp power to MIN_SPEED..MAX_SPEED, keeping its sign (0 stays 0)."""
    if power == 0:
        return 0
    size = max(MIN_SPEED, min(MAX_SPEED, abs(power)))
    return size if power > 0 else -size


def drive(motor, power):
    """Run one motor at power % (negative = reverse, 0 = stop)."""
    speed_pin, forward_pin, reverse_pin = motor
    forward_pin.value(power > 0)
    reverse_pin.value(power < 0)
    speed_pin.duty_u16(int(min(abs(power), 100) * 655))   # 655 = 1 % of 65535


def set_motors(left, right):
    """Set both wheels in %. Limits apply first, then trims."""
    drive(LEFT_MOTOR, limit(left) * LEFT_TRIM)
    drive(RIGHT_MOTOR, limit(right) * RIGHT_TRIM)


def back_up():
    """Reverse straight for BACKUP_TIME, then pause, to get clear of whatever is ahead."""
    drive(LEFT_MOTOR, -limit(BACKUP_SPEED) * LEFT_TRIM)
    drive(RIGHT_MOTOR, -limit(BACKUP_SPEED) * BACKUP_RIGHT_TRIM)
    time.sleep(BACKUP_TIME)
    set_motors(0, 0)
    time.sleep(0.2)


def spin(seconds):
    """Spin clockwise on the spot for the given time (SPIN_TIME = 360 degrees)."""
    set_motors(SPIN_SPEED, -SPIN_SPEED)
    time.sleep(seconds)
    set_motors(0, 0)


# SENSORS
def read_cm(side):
    """Distance in cm from sensor "L", "F" or "R", or MAX_CM on no echo / busy."""
    trig, echo = SONAR[side]
    if echo.value() == 1:                    # still busy from the last ping
        return MAX_CM
    trig.on()
    time.sleep_us(10)
    trig.off()
    pulse = time_pulse_us(echo, 1, 6000)     # 6 ms timeout = about 1 m
    if pulse < 0:
        return MAX_CM
    return min(pulse / 58, MAX_CM)           # 58 us per cm, there and back


# LIGHTS
def show(colour):
    """Set the whole LED strip to one colour."""
    STRIP.fill(colour)
    STRIP.write()


def startup_lights():
    """About 2 s: green sweep along the strip, two flashes, fade out."""
    show(OFF)
    for i in range(5):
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


# NAVIGATION
def navigate():
    """Drive the corridor, staying centred and pivoting at walls, until the far end.
    Returns True at the end, False if RUN_TIMEOUT_MS ran out first."""
    left = right = 10.0      # last good distance to each wall
    end_count = 0
    turn = 0                 # pivot direction, held until the front is clear: 1 left, -1 right
    start = time.ticks_ms()

    while True:
        # Safety timeout: give up and stop if the end isn't found in time
        if time.ticks_diff(time.ticks_ms(), start) > RUN_TIMEOUT_MS:
            set_motors(0, 0)
            return False

        # Pause stops the right sensor hearing the left's echo
        raw_l = read_cm("L")
        time.sleep_ms(10)
        raw_r = read_cm("R")
        front = read_cm("F")

        if front < STOP_CM and max(raw_l, raw_r) >= MAX_CM:
            end_count += 1
            if end_count >= END_CONFIRM:
                set_motors(0, 0)
                return True
        else:
            end_count = 0

        # Only plausible wall readings update the distances.
        # 0.7071 = cos 45 deg, converts the angled beam to distance from the wall.
        if raw_l < SIDE_MAX_CM:
            left = raw_l * 0.7071
        if raw_r < SIDE_MAX_CM:
            right = raw_r * 0.7071

        if front < FRONT_TURN_CM:
            # Pivot towards whichever side has more room
            if turn == 0:
                if raw_l != raw_r:
                    turn = 1 if raw_l > raw_r else -1
                else:
                    turn = 1 if left > right else -1
            if turn == 1:
                set_motors(0, MAX_SPEED)
            else:
                set_motors(MAX_SPEED, 0)
        else:
            turn = 0
            # Positive error = closer to the right wall, so steer left
            error = left - right
            if abs(error) <= DEADBAND:
                error = 0
            error = max(-8, min(8, error))
            set_motors(BASE_SPEED - KP * error, BASE_SPEED + KP * error)


# TASK DETECTION
def detect_task():
    """Time how long the flag blocks the IR sensor and return the matching task."""
    while True:
        while IR.value() == 1:
            time.sleep_ms(20)
        start = time.ticks_ms()
        while IR.value() == 0:
            time.sleep_ms(20)
        held = time.ticks_diff(time.ticks_ms(), start) / 1000
        if held >= MIN_HOLD:
            if held < LIGHT_FROM:
                return task_buzzer
            if held < SPIN_FROM:
                return task_light
            return task_spin


# TASKS
def task_buzzer():
    """Task 1: play SONG by toggling the buzzer pin at each note's frequency."""
    for freq, seconds in SONG:
        if freq == 0:
            time.sleep(seconds)
        else:
            half = 500000 // freq            # half a wave in microseconds
            for _ in range(int(freq * seconds)):
                BUZZER.on()
                time.sleep_us(half)
                BUZZER.off()
                time.sleep_us(half)


def task_light():
    """Task 2: LED strip on for LIGHT_TIME seconds."""
    show(GREEN)
    time.sleep(LIGHT_TIME)
    show(OFF)


def task_spin():
    """Task 3: reverse away from the Task Decider, then spin 360 degrees."""
    back_up()
    spin(SPIN_TIME)


def turn_around():
    """Back away from what's ahead, then turn 180 degrees to face back down the course."""
    back_up()
    spin(HALF_TURN_TIME)


# MAIN PROGRAM
# Stops alternate: odd stops are the Task Decider (do the task),
# even stops are the start (no task, just spin).
try:
    startup_lights()
    time.sleep(1)            # 3 s total to put the robot down before it moves
    while True:
        if not navigate():   # timed out: stop for good
            break
        task = detect_task()
        task()
        turn_around()

        if not navigate():
            break
        back_up()
        spin(SPIN_TIME)      # 360 at the start
        spin(HALF_TURN_TIME) # then 180 to face the course again
finally:
    # Safe stop: runs on a timeout, on any error, or when stopped from Thonny
    set_motors(0, 0)
    BUZZER.off()
    STRIP.fill(OFF)
    STRIP.write()


# =====================================================================
# AI USE DECLARATION
# =====================================================================
# Format: AI Tool Used | Task or Section | Extent of Use
#
# 1. AI Tool Used:    Claude Code (Anthropic)
#    Task or Section: Robot code (all versions, v1 to v24)
#    Extent of Use:   Wrote and revised the code from our pseudocode and
#                     our driving logs, including the v21 clean-up from
#                     325 to 258 lines. We directed each change, tested
#                     every version on the robot and chose which to keep
#                     or revert.
#
# 2. AI Tool Used:    Claude (Anthropic)
#    Task or Section: Run-log analysis (run_N.csv)
#    Extent of Use:   Analysed our per-loop logs to suggest causes, e.g.
#                     far-wall readings and a stale pivot distance. We
#                     applied and tested the fixes on the robot.
#
# =====================================================================
