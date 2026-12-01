# Design: main_v22

Proposal for Checkpoint 2. **No code has been written yet.** Numbers marked *start value*
are first guesses for the twin. They get tuned in the twin first and then on the robot
(TUNING.md, Phase 4).

## 1. Goals, in priority order

1. Never freeze, never trap itself in a state, never send the motors a command it can't take back.
2. No wall contact and no sudden swings: smooth, damped steering on straights *and* bends.
3. One continuous run with no stops before the Decider. The rubric marks "slowing before a
   turn" down, so slow-downs stay small and gradual.
4. Stop at the Decider, read the flag, and do the right task cleanly.
5. Code a student can read in a few minutes per section, with all three tasks clearly
   separated (the brief marks this).

## 2. Where things live (only inside `rewrite/`)

Nothing outside `rewrite/` is created, edited, moved or merged. The twin is used as it is:
`--repo` points it at this folder.

```
rewrite/
  main_v22.py          the whole robot program; copy to the Pico as main.py
  README.md            what it does, how to upload, MODE, file overview, state diagram
  docs/
    HARDWARE.md        Phase 1
    AUDIT.md           Phase 1
    DESIGN.md          this file
    TUNING.md          Phase 4: bring-up and tuning procedure
  tests/
    test_logic.py      off-robot unit tests of the pure logic (plain python3, no installs)
    twin_check.py      runs main_v22.py through the existing twin, many varied attempts
```

Twin check without touching `Simulation/`:
`python3 Simulation/run.py --check --repo rewrite`

### Sections inside `main_v22.py` (one file, as you chose)

| # | Section | What's in it |
|---|---|---|
| 1 | CONFIG | **Every** tunable number: pins, speeds, gains, thresholds, timeouts, loop rate, MODE, DEBUG. Each has its unit and "raise it → …, lower it → …". |
| 2 | HARDWARE SETUP | Pin / PWM / NeoPixel objects. Nothing else touches pin numbers. |
| 3 | MOTORS | `set_motors(left, right)`, `stop_motors()` |
| 4 | SENSORS | `ping(sensor)`, `Sonar` filter (median + validity + hold), `read_all()` |
| 5 | STEERING (PD) | `Steering.update(left, right, dt)` returns a correction in % |
| 6 | NAVIGATION | The state machine `Navigator.step(readings, now)` returns wheel commands |
| 7 | TASK DETECTION | `wait_for_flag()` returns the chosen task |
| 8 | TASKS | `task_buzzer()`, `task_light()`, `task_spin()`, plus one `TASKS = {...}` table |
| 9 | TEST MODES | `motor_test()`, `sensor_test()`, `straight_test()`, `turn_test()`, `task_test()` |
| 10 | TELEMETRY | One CSV line per loop, throttled; kept in RAM and saved to flash after the run |
| 11 | MAIN | Fixed-rate loop and `try/finally` that always stops everything |

Sections 4–7 are plain logic with no pin access. The tests load the file with the twin's fake
`machine` module and drive those classes with made-up readings. The program only starts under
`if __name__ == "__main__":`, which is true on the Pico and in the twin, so the tests can import
it without the robot "running".

A few small classes (`Sonar`, `Steering`, `Navigator`) are used only where something has to
remember state between loops. Everything else is plain functions.

## 3. The loop

```
every LOOP_MS (40 ms = 25 Hz, timed with ticks_ms, never a bare sleep):
    readings = read_all()                 # 3 pings, each with a short timeout
    left_cmd, right_cmd = nav.step(readings, now)
    set_motors(left_cmd, right_cmd)       # clamps, deadzone, ramp, trims
    log(...)                              # throttled, RAM only
    sleep only for whatever is left of the 40 ms
```

**Why 25 Hz and not 50 Hz.** An HC-SR04 that hears nothing holds ECHO high for about 38 ms,
and the three sensors have to be pinged one after another with gaps so they don't hear each
other (that's what caused the false "wall ahead" in v20f). Three pings plus gaps take about
20–30 ms in the worst case, so 40 ms per loop is the fastest rate that is *fixed*. At about
19 cm/s that's 0.8 cm of travel per loop.

Worst-case blocking per loop: each `time_pulse_us` uses `ECHO_TIMEOUT_US` = 4000 µs (about
69 cm, more than the 65 cm cap). It can wait that long for the echo to start and again for it
to end, so at most 8 ms per sensor, 24 ms per loop plus the 15 ms of gaps. If a loop overruns,
the next one starts at once and the overrun is counted in the log. Nothing waits on a sensor
without a limit.

## 4. Sensors

`ping()` returns one of three results. They are never mixed up:

| Result | Meaning | Used as |
|---|---|---|
| `cm` | Valid echo between `MIN_VALID_CM` (2) and `MAX_VALID_CM` (65) | A distance |
| `NO_ECHO` | Timed out: nothing within range | "Far / open", only where that's safe (§6) |
| `BUSY` | ECHO still high from the previous ping, so no ping was sent | Unknown, never "open" |

Per-sensor filter (`Sonar` class):

1. **Median of the last 3 valid readings** (one ping per loop, so about 80 ms of history). A
   single cross-talk spike can't steer the robot.
2. **Hold the last good value for up to `HOLD_LOOPS` (3) loops**, then mark the sensor *invalid*.
   This replaces v21's "hold forever" (AUDIT C4).
3. A validity flag goes with every filtered value, and the steering only uses valid ones.

Side walls are classified with **hysteresis and confirmation**:

- `wall`: valid and beam reading < `SIDE_WALL_CM` (*start* 22 cm along the beam, about 15 cm perpendicular).
- `open`: `NO_ECHO`, or valid and > `SIDE_OPEN_CM` (*start* 28 cm).
- Between the two thresholds, or `BUSY`: keep the previous state.
- A state change needs `CONFIRM_LOOPS` (3) loops in a row.

This is the fix for "powering fast to the right". A long right reading at an opening now means
*right wall gone*. It is not a 40 cm distance to centre on (AUDIT C5).

Perpendicular distance = beam × cos 45° (as before). `CENTRE_SIDE_CM`, the perpendicular reading
when centred, is measured in SENSOR_TEST, not assumed.

## 5. Steering (PD)

```
error (cm, + = robot is right of centre, so steer left):
    both walls:     e = (L − R) / 2                      ← real sideways offset in cm
    left only:      e = L − CENTRE_SIDE_CM
    right only:     e = CENTRE_SIDE_CM − R
    neither:        e = 0, and the D term is reset       ← drive straight, don't chase
smooth deadband:    |e| <= DEADBAND_CM → 0; else e − sign(e)·DEADBAND_CM   (no 0 → 6 % step)
D term:             rate of change of the *measured offset*, low-pass filtered
                    (DERIV_FILTER 0..1), reset whenever the wall source changes (both/left/right/none),
                    so switching modes can't kick the robot.
correction:         c = KP·e + KD·rate, clamped to ±MAX_CORR_FRAC × base (start 0.30)
wheels:             left = base − c, right = base + c
base speed:         BASE_SPEED, reduced a little when |c| is large (SLOW_PER_CORR)
                    and when the front wall is near (§6). Never below TURN_SPEED.
```

- Integral term: **off** (no `KI` at all). Trims handle motor mismatch.
- Dividing by 2 makes `e` the true sideways offset, so the gain means the same with one wall or two.
  For comparison, v21's KP 1.5 on `L − R` equals KP 3.0 here.
- *Start values* for the twin: KP 2.0 %/cm, KD 0.6 %·s/cm, DEADBAND 0.5 cm, MAX_CORR_FRAC 0.30.
  TUNING.md gives the on-robot procedure: start low, raise KP until it tracks, then add KD to stop
  the weave.

## 6. Navigation: a state machine for this corridor

The strategy is **centre between both walls; follow the remaining wall when one side opens;
turn towards the open side when the front wall arrives.** There is one path, no junctions, no
mapping and no turn-around state (agreed).

```mermaid
stateDiagram-v2
    [*] --> START
    START --> FOLLOW : start delay over
    FOLLOW --> TURN : front < TURN_START_CM for CONFIRM_LOOPS, and bends_done < BENDS_BEFORE_END
    TURN --> FOLLOW : front clear for CONFIRM_LOOPS and time in TURN ≥ TURN_MIN_MS
    TURN --> FOLLOW : TURN_MAX_MS reached and front clear
    TURN --> RECOVER : TURN_MAX_MS reached and front still close
    FOLLOW --> RECOVER : stuck: front close and not changing for STUCK_MS
    RECOVER --> FOLLOW : back-up done
    RECOVER --> FAILED : more than MAX_RECOVERIES
    FOLLOW --> AT_DECIDER : bends_done ≥ BENDS_BEFORE_END and front < STOP_CM for CONFIRM_LOOPS
    FOLLOW --> FAILED : NAV_TIMEOUT_S
    TURN --> FAILED : NAV_TIMEOUT_S
    AT_DECIDER --> WAIT_FLAG
    WAIT_FLAG --> TASK : flag removed after a hold ≥ MIN_HOLD_S
    WAIT_FLAG --> DONE : FLAG_WAIT_S with no flag
    TASK --> DONE
    FAILED --> [*]
    DONE --> [*]
```

| State | On entry | Every loop | Exits | Min dwell | Max time |
|---|---|---|---|---|---|
| START | Motors off, start-up lights | — | Delay over → FOLLOW | `START_DELAY_S` (3 s, as now) | Same |
| FOLLOW | Reset the D term | PD steering on the walls it can see. Base speed eases from `BASE_SPEED` to `TURN_SPEED` as the front goes from `SLOW_FROM_CM` to `TURN_START_CM` | → TURN, → AT_DECIDER, → RECOVER (stuck), → FAILED (run timeout) | `FOLLOW_MIN_MS` (300 ms) before another TURN, so it can't flip-flop | `NAV_TIMEOUT_S` (90 s) for the whole run |
| TURN | Lock the direction (below); `bends_done += 1` unless this is a re-entry within `SAME_BEND_MS` | Fixed arc: outer wheel `TURN_OUTER`, inner wheel `TURN_INNER`. Both forward by default, so it's a smooth arc, not a pivot | Front clear (valid > `TURN_EXIT_CM` or `NO_ECHO`) for `CONFIRM_LOOPS` after `TURN_MIN_MS` → FOLLOW; time-out → FOLLOW or RECOVER | `TURN_MIN_MS` | `TURN_MAX_MS` |
| RECOVER | `stop_motors()`; `recoveries += 1` | Reverse straight at `BACKUP_SPEED` | After `BACKUP_MS` → FOLLOW; over `MAX_RECOVERIES` → FAILED | `BACKUP_MS` | `BACKUP_MS` |
| AT_DECIDER | `stop_motors()`, LED shows "arrived" | — | → WAIT_FLAG | — | — |
| WAIT_FLAG | — | Debounced IR (`IR_DEBOUNCE_MS`), times the hold, decides once the flag is removed | → TASK, or → DONE after `FLAG_WAIT_S` (120 s) | — | `FLAG_WAIT_S`; a hold is capped at `MAX_HOLD_S` (15 s, counts as spin) |
| TASK | Run `TASKS[choice]()`: each task has a fixed, bounded duration | — | → DONE | — | Task's own duration |
| FAILED / DONE | `stop_motors()`, buzzer off; LED pattern says which | Idle | End | — | — |

**Turn direction.** At entry: the side classified `open` (§4). If both or neither look open,
use the course's known bend order `BEND_ORDER = "RRLL"` (from the brief), indexed by
`bends_done`. The direction is locked for the whole TURN, which removes the flip-flop and the
tie-goes-right bias (AUDIT C6).

**End of course.** The Decider is the first front wall *after* the four bends:
`bends_done ≥ BENDS_BEFORE_END (4)` and front < `STOP_CM` for `CONFIRM_LOOPS`. Why the count is
needed: in this design the robot no longer chases openings, so it meets a front wall with one
side open at **every** bend *and* at the Decider (the left wall ends 13 cm before it). The sensors
alone can't tell bend 3/4 from the end, so counting bends is the cleanest test. Before bend 4,
front < `STOP_CM` can't stop the robot; at worst it causes another TURN or a RECOVER, never a freeze.
- **Risk:** a missed or doubled bend. Guards: `SAME_BEND_MS` (a re-entry soon after a TURN is the
  same bend), the LED strip shows `bends_done` (one LED per bend, useful when testing and nice in
  the demo), and the CSV log records every TURN. The twin check (§9) must show exactly 4 TURNs in
  every varied run before this goes on the robot.
- **Fallback if it doesn't hold up in the twin:** v21's rule (front < STOP_CM and a side open, now
  using the confirmed side classification), which you report works.

**Gentle slowing.** Only when the front wall is within `SLOW_FROM_CM` (start 40 cm), easing from
`BASE_SPEED` (40) down to `TURN_SPEED` (start 34). It's continuous, with no stop and no pause.
There's no pause or settle after a turn either. Instead the D term restarts cleanly and the motor
ramp smooths the hand-over, so the robot keeps moving.

**Stuck detection without encoders.** While driving forward: front valid, < `STUCK_NEAR_CM`, and
changing by less than `STUCK_CHANGE_CM` over `STUCK_MS` (1.5 s) → RECOVER. That catches "pushing a
wall" (AUDIT B3/B4). If the front is blind (BUSY or invalid) for more than `FRONT_BLIND_MS` while
moving, the robot drops to `TURN_SPEED` until it reads again.

## 7. Motors

`set_motors(left, right)`, inputs −100…100 %:

1. Clamp to ±`MAX_SPEED`.
2. **Ramp**: change by at most `RAMP_PCT_PER_LOOP` (start 6 % per 40 ms, so 0 → 40 % in about 0.27 s).
3. Apply the trim (`LEFT_TRIM`, `RIGHT_TRIM`), then **per-motor deadzone**: anything under
   `ZERO_BELOW` (3 %) is off. Anything else is raised to at least `MIN_PWM_LEFT` / `MIN_PWM_RIGHT`,
   measured in MOTOR_TEST. Trim comes *before* the minimum, so it keeps working near the limits
   (AUDIT B5). Each motor gets its own minimum because the right motor is stronger.
4. Direction pins first, then duty, using the IN pin mapping from HARDWARE.md (left forward IN2,
   right forward IN3).

`stop_motors()` sets both duties to 0 immediately (no ramp) and resets the ramp memory. It's called
on every terminal state and in the `finally` block, so an error or a Thonny stop never leaves the
wheels turning (AUDIT B6).

## 8. Tasks (kept close to v21, which works)

- Detection: wait for the flag; time the hold with a **debounced** IR input so one flicker can't
  end the timing; decide only after the flag goes. Under 2 s is ignored. Below 4 s → buzzer,
  4–7.5 s → light, 7.5 s or more → spin. A hold capped at 15 s counts as spin.
- `task_buzzer()`: software tone on GP26 for `BUZZ_S`. It stays a plain on/off pin because of the
  PWM-slice clash with ENA.
- `task_light()`: whole strip `LIGHT_COLOUR` for `LIGHT_S`.
- `task_spin()`: back up `SPIN_BACKUP_MS`, then spin with a ramp up and a ramp down (fewer jerks,
  less overshoot) for `SPIN_MS`. With no gyro this stays a timed spin, calibrated in TASK_TEST.
- `TASKS = {"buzzer": task_buzzer, "light": task_light, "spin": task_spin}`: one table and one
  call, which is the "clean decision structure" the rubric asks for.

These run after navigation, with the motors stopped. They block, but each has a fixed, bounded
duration.

## 9. Testing before the robot sees it

- `tests/test_logic.py` (plain `python3 -m unittest`): median and hold-then-invalid; BUSY is never
  "open"; side hysteresis and confirmation; smooth deadband; PD sign and clamp; no derivative kick
  on a source switch; ramp limit; per-motor minimum; state machine (every state leaves by its
  timeout; one-loop spikes don't trigger TURN or END; the turn direction stays locked; END only
  after 4 bends).
- `tests/twin_check.py`: runs `main_v22.py` through the twin (`--repo rewrite`), 100 varied attempts
  per task. It reports completion, wall contacts, bends counted (must be exactly 4), time, and the
  largest steering swing. Results are compared with v21 on the same seeds.

## 10. Bring-up modes (`MODE` in CONFIG)

| MODE | What it does |
|---|---|
| `MOTOR_TEST` | Each wheel forward and reverse in turn, then a slow power sweep to find `MIN_PWM_*`, then both at `BASE_SPEED` to check the trims |
| `SENSOR_TEST` | No driving. Prints L/F/R raw, status (cm, NO_ECHO, BUSY), filtered values and side classification at 5 Hz |
| `STRAIGHT_TEST` | FOLLOW only, for `STRAIGHT_TEST_S`. Stops if the front gets close. For tuning KP and KD |
| `TURN_TEST` | FOLLOW and TURN with no end check. Stops after `TURN_TEST_BENDS` bends, for tuning the arc and exit |
| `TASK_TEST` | Skips driving: waits for the flag, then runs the task (calibrate the IR timing and `SPIN_MS`). *Added beyond your list* |
| `FULL_RUN` | The real thing |

`DEBUG = True` prints one CSV line every `DEBUG_EVERY` loops:
`t_ms,state,bends,L,F,R,Lst,Rst,err,rate,corr,base,cmdL,cmdR,loop_ms`.
`LOG_TO_FILE = True` also keeps up to `LOG_MAX_LINES` lines in RAM and writes `run_N.csv` to the
Pico only **after** the robot has stopped, so flash writes never slow the loop. That gives you a
log from untethered runs, which v21 can't do.

## 11. Audit items not fixed in code

- **No ECHO dividers (E2).** This is a hardware fix: a 1 kΩ / 2 kΩ divider per ECHO line. The code
  can't make 5 V on a 3.3 V pin safe. I recommend fitting them before the demo, but it's your call.
- **Shared battery / brownout (E1).** The motor ramp reduces current spikes, but that's all code can do.
