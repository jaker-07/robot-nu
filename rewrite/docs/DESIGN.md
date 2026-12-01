# Design of main_v22 (as built)

The Checkpoint 2 proposal is in git history (commit `dadca28`). This file describes what was
built, including the decisions made at Checkpoint 2:

| Decision (1 Dec) | Result |
|---|---|
| No course-specific logic ("use logic like before") | No bend counting, no bend-order table. Bends and the end are told apart by the sensors alone (§4) |
| 25 Hz loop | `LOOP_MS = 40` |
| No TASK_TEST mode | Modes: FULL_RUN, MOTOR_TEST, SENSOR_TEST, STRAIGHT_TEST, TURN_TEST |
| No hardware changes (ECHO dividers) | Flagged in AUDIT §E only |
| One file, `main_v22.py`, own folder | Everything is in `rewrite/`; nothing else in the repo was touched |
| Twin is imperfect: don't overfit, keep it simple | Twin values are start values only; robustness was checked by moving each key number well off its value (§7) |

## 1. Goals, in priority order

1. Never freeze or trap itself; never leave the motors running.
2. No wall contact and no sudden swings on straights *or* bends.
3. One continuous run, with no stops before the Decider and only gentle slowing.
4. Stop at the Decider, read the flag, do the right task.
5. Readable by a student, section by section.

## 2. File layout

```
rewrite/
  main_v22.py        the robot program (copy to the Pico as main.py)
  README.md
  docs/HARDWARE.md  AUDIT.md  DESIGN.md  TUNING.md
  tests/test_logic.py   unit tests of the logic (python3 -m unittest discover -s rewrite/tests)
  tests/twin_check.py   many varied runs through ../Simulation, compared with main_v21.py
```

`main_v22.py` sections: 1 Settings · 2 Hardware setup · 3 Motors · 4 Sensors · 5 Steering (PD)
· 6 Navigation (state machine) · 7 Task detection · 8 Tasks · 9 Lights and log · 10 Running
(loop, modes, main).

## 3. Loop, sensors, steering, motors

- **Loop:** fixed 25 Hz, timed with `ticks_ms`. Each loop runs: ping left, 10 ms, right, 5 ms,
  front; then the navigator, the motors and the log; then sleep for whatever is left of the 40 ms.
  A late loop is counted (`overruns` in the log). Each ping blocks for at most about 2 × 4 ms.
- **Ping results:** `OK` (2–65 cm), `NO_ECHO` (nothing within 65 cm) or `UNKNOWN` (sensor busy, or
  a reading under 2 cm). These are never mixed: an unknown is never "open", and an open side is
  never a distance.
- **Filter:** median of the last 3 good readings. A miss holds the value for 3 loops, then it's unknown.
- **Decisions use fresh pings only.** "Wall / gap / open", "front near", "front clear" and "end"
  only change after the same answer from this loop's ping, `CONFIRM_LOOPS` (3) times in a row.
  A held value never counts as evidence. A busy sensor is "no evidence" and doesn't reset the count.
- **Side classes:** `WALL` < 24 cm < (no change) < 30 cm < `GAP` (a long echo: an opening at a
  bend, with the far wall behind it). `OPEN` means no echo.
- **Steering:** PD on the sideways offset in cm. With both walls: `(L − R)·0.707/2`. With one wall:
  distance to it minus `CENTRE_SIDE_CM`. With no walls: zero, so it drives straight and doesn't
  chase anything. A side only counts if it is classed `WALL` *and* its reading is in the wall range,
  so the long reading from a half-confirmed opening can never steer the robot. The deadband is
  smooth (no step), the D term is filtered and reset whenever the walls used change, and the
  output is capped at 30 % of the base speed. The base speed drops a little in big corrections.
- **Motors:** requests are clamped to ±55 % and ramped by at most 6 % per loop. The trim comes
  before each motor's own minimum power. `stop_motors()` is immediate and is called on every stop,
  on recovery, and in `finally`.

## 4. Navigation

```mermaid
stateDiagram-v2
    [*] --> FOLLOW : start-up lights + 1 s
    FOLLOW --> TURN : side GAP confirmed and front < ARC_START_CM (bend arc)
    FOLLOW --> TURN : front < FRONT_TURN_CM confirmed (sharp turn, the safety net)
    TURN --> FOLLOW : front clear (> TURN_EXIT_CM or no echo) confirmed, after TURN_MIN_MS
    TURN --> FOLLOW : TURN_MAX_MS and front not close
    TURN --> RECOVER : TURN_MAX_MS and front still close
    FOLLOW --> RECOVER : front close and unchanged for STUCK_MS
    RECOVER --> FOLLOW : after BACKUP_MS of reversing
    FOLLOW --> END : front < STOP_CM and a side OPEN, confirmed
    FOLLOW --> FAILED : NAV_TIMEOUT_S, or more than MAX_RECOVERIES
    TURN --> FAILED : NAV_TIMEOUT_S
    END --> [*] : wait for flag, do task
    FAILED --> [*] : red lights
```

**How a bend differs from the end, with no course knowledge.** At a bend, the 45° sensor on the
inside looks down the next leg and gets a *long echo* from its far wall (`GAP`). At the Task
Decider, the left wall stops 13 cm short of it and that sensor hears *nothing* (`OPEN`). This is the
distinction v21 relied on. v21 handled it badly: it steered at full correction into any long reading
(the "power to the right") and treated a busy sensor as open. In v22:

- **Bend:** once a `GAP` is confirmed, the robot keeps following the other wall until the front wall
  is `ARC_START_CM` away, which is about when the wheels reach the corner. The 45° beam sees the
  opening about 14 cm early. It then drives a fixed, gentle arc (46 % / 28 %, both wheels forward)
  with the direction locked. The arc ends as soon as the front sees down the next leg, and PD
  steering finishes the bend. Ending the arc early is what removed the swing after bends: in the
  twin, a long arc overshoots and steering swings back.
- **End:** front < 12 cm and a side `OPEN`, confirmed over 3 fresh pings, checked only while
  following (never mid-turn, where grazing pings can mislead).
- **Sharp turn:** if a wall is ever within 10 cm ahead, the robot pivots towards the side with more
  room until the front is clear. In the twin this never happens in a normal run; it's only a safety net.

| State | Every loop | Leaves by | Max time |
|---|---|---|---|
| FOLLOW | PD steering; speed eases 40 → 34 % from 30 cm to 10 cm of front wall | → TURN, END, RECOVER, FAILED | `NAV_TIMEOUT_S` 90 s for the run |
| TURN | Fixed arc (bend) or pivot (sharp), direction locked | Front clear → FOLLOW | `TURN_MAX_MS` 2.5 s |
| RECOVER | Reverse straight at 35 % | → FOLLOW | `BACKUP_MS` 0.6 s; more than 3 recoveries → FAILED |
| END / FAILED | Motors off | — | — |
| Flag wait | Debounced IR (60 ms), timed until the flag goes | Task, or nothing after `FLAG_WAIT_S` | 120 s; a hold capped at 15 s counts as spin |

The tasks are v21's with small changes: the spin is ramped up and down, and there's one `TASKS`
table with a single call.

## 5. Modes and logging

| MODE | What it does |
|---|---|
| `FULL_RUN` | Drive, stop at the Decider, read the flag, do the task |
| `MOTOR_TEST` | Each wheel both ways; a slow power sweep per wheel (find `MIN_PWM_*`); both wheels at `BASE_SPEED` with trims |
| `SENSOR_TEST` | No driving; prints raw, filtered, side class, perpendicular distances and centre error, 5 times a second |
| `STRAIGHT_TEST` | Steering only (no bends, no end) for 8 s or until a front wall |
| `TURN_TEST` | Normal driving without the end check; stops 1.5 s after the first turn |

`DEBUG = True` prints `t_ms,state,L,F,R,Lf,Ff,Rf,Lside,Rside,err,corr,base,cmdL,cmdR,overruns`
every 5th loop. `LOG_TO_FILE = True` keeps every loop in memory (up to 750) and writes
`run_N.csv` after the robot stops. The strip shows the state: green follow, blue turn, orange
recover, off at the Decider, red failed.

## 6. Testing

- `tests/test_logic.py`: 27 unit tests (filters, hold/unknown, busy ≠ open, confirmation, smooth
  deadband, PD sign/clamp/damping, ramp, per-motor minimum, the state machine's transitions and
  time limits, the one-spike cases, flag timing with flicker).
- `tests/twin_check.py`: varied runs through the twin, compared with v21 on the same seeds.

## 7. Twin results (a model: use as a regression check, not as truth)

100 varied runs, buzzer task:

| | main_v21 | main_v22 |
|---|---|---|
| Completed, right task | 100 | 100 |
| No wall contact | 93 | **100** |
| Worst use of side clearance (1.00 = touching) | 1.00 | 0.80 |
| Swing reversals per run | 1.9 | 1.6 |
| Peak turn rate | 84 °/s | 77 °/s |
| Drive time | 17.5 s | 19.2 s |
| Bend arcs per run | — | always 4 (none sharp, no recoveries) |

Robustness, 30 runs each with one number changed: `BASE_SPEED` 34/46, `ARC_START_CM` 18/26,
`TURN_EXIT_CM` 20/32, `KP` 1/3, `KD` 0/1.2, `CENTRE_SIDE_CM` 5/8 and `SIDE_GAP_CM` 27/34 all
completed 30/30, with at most 2 light contacts. The design doesn't depend on one exact value. The
twin's spin angle is an unmeasured guess (±45° between runs), so `SPIN_MS` must be set on the robot.
