# AE1 robot: main_v22

A rewrite of `main_v21.py` aimed at reliability. The robot drives the GE1501 corridor with three
ultrasonic sensors, stops at the Task Decider, times how long the flag is held in front of the IR
sensor, and then does the task: about 3 s = buzzer, 5 s = light, 10 s = one 360° spin.

Compared with v21 it keeps the same hardware, pins, task signals and end-of-course rule. What
changed is *how* it drives:
- Damped PD steering instead of proportional only.
- Filtered readings that are never mistaken for "open".
- Bends driven as a gentle arc instead of a full-power correction.
- Ramped motors.
- A time limit on every state.

Everything for v22 is in this folder. Nothing else in the repository was changed.

## Put it on the robot

1. Open `main_v22.py` in Thonny.
2. Set `MODE` at the top of section 1 (`"FULL_RUN"` for the real thing).
3. **File → Save as… → Raspberry Pi Pico**, file name `main.py`. It now runs at power-on.
4. Switch on. The green start-up lights take about 2 s, then 1 s later it moves.

`main_v21.py` (repository root) is untouched. Keep a copy as `main_v21.py` on the Pico too, so you
can go back by saving it as `main.py`.

## MODE

| MODE | Use it to |
|---|---|
| `FULL_RUN` | Run the course and do the task |
| `MOTOR_TEST` | Check wheel directions, find each wheel's minimum power, check the trims |
| `SENSOR_TEST` | See every reading, filtered value and wall/gap/open decision live (USB) |
| `STRAIGHT_TEST` | Tune the steering (`KP`, `KD`) on a straight |
| `TURN_TEST` | Tune the bend arc (`ARC_START_CM`, `TURN_EXIT_CM`, `TURN_INNER`) one bend at a time |

Follow `docs/TUNING.md` in that order on the real robot.

`DEBUG = True` prints a CSV line every 5th loop over USB. `LOG_TO_FILE = True` saves the whole
run as `run_N.csv` on the Pico after it stops. Download it from Thonny's Files pane. The LED strip
shows the state while driving: green follow, blue turn, orange recover, red gave up.

## Files

| File | What's in it |
|---|---|
| `main_v22.py` | The program. Sections: 1 Settings (every tunable number, with units and what changing it does) · 2 Hardware setup · 3 Motors · 4 Sensors · 5 Steering · 6 Navigation · 7 Task detection · 8 Tasks · 9 Lights and log · 10 Running |
| `docs/HARDWARE.md` | Board, pins, sensors, power, course and rubric, with sources |
| `docs/AUDIT.md` | Why v21 overcorrected and could freeze, with line references |
| `docs/DESIGN.md` | How v22 works, and its twin results |
| `docs/TUNING.md` | Step-by-step bring-up on the robot, and the audit → fix table |
| `tests/test_logic.py` | 27 off-robot tests of the logic |
| `tests/twin_check.py` | Runs v22 (and v21 for comparison) many times through the digital twin |

## How it drives

```mermaid
stateDiagram-v2
    [*] --> FOLLOW
    FOLLOW --> TURN : opening (long side echo) + front wall near → gentle arc
    FOLLOW --> TURN : wall < 10 cm ahead → sharp turn (safety net)
    TURN --> FOLLOW : front clear down the next leg
    FOLLOW --> RECOVER : pushing a wall (front close, not changing)
    TURN --> RECOVER : turn too long, front still close
    RECOVER --> FOLLOW : backed up
    FOLLOW --> END : front < 12 cm + a side with no echo (the Task Decider)
    FOLLOW --> FAILED : 90 s, or too many recoveries
    END --> [*] : read flag → buzzer / light / spin
    FAILED --> [*]
```

- **FOLLOW** centres between the walls with PD steering, or follows the one wall it can see. It
  never steers towards an opening.
- **A bend** shows up as a *long* echo on the inside: the far wall of the next leg. The robot waits
  until the front wall is 22 cm away (so the wheels have reached the corner), drives a gentle arc,
  and hands back to steering as soon as it is looking down the next leg.
- **The end** is where a side hears *nothing* (the left wall stops 13 cm before the Decider) and the
  front is under 12 cm, the same rule as v21.

## Tests (on a computer, Python 3, nothing to install)

```bash
python3 -m unittest discover -s rewrite/tests
```

```bash
python3 rewrite/tests/twin_check.py --runs 100
```

```bash
python3 Simulation/run.py --check --repo rewrite
```

The twin is a model, not the robot. Use it to check that a change hasn't broken anything, not to
fine-tune numbers.

## Known limits

- No ECHO voltage dividers are fitted (5 V into 3.3 V pins). Code can't fix that (AUDIT §E2).
- The 360° spin is timed (no gyro), so `SPIN_MS` needs setting on the robot and changes a little
  with battery charge.
- The bend logic expects the open side of every bend to read a distance (a long echo), not "none".
  Check this in SENSOR_TEST (TUNING step 2) before the first full run.
