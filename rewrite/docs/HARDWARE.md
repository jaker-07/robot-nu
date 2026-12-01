# Hardware and task reference

Facts collected from the repository for the rewrite. Every line gives its source. Items
marked **UNCONFIRMED** are open questions (see the end of `AUDIT.md`), so don't rely on them yet.

Sources: `main_v21.py` docstring and code (current program), `main_v20.py` docstring,
`py code archive/CHANGELOG.txt`, `py code archive/tests/robot_testing_log.xlsx`,
`robot_wiring_as_built.png` (11 Nov), `diagrams archive/dwg02_sensor_geometry.png`,
`diagrams archive/dwg04_wiring.png` (10 Nov), `Simulation/twin/config.py`,
`Simulation/calibration.json` (values you entered), and the assessment brief
`simulation/references/GE1501-Cornerstone of Engineering I-AE1 FS AUT 26.pdf`.

---

## 1. Platform and tooling

| Item | Value | Source |
|---|---|---|
| Board | Raspberry Pi Pico (RP2040), 3.3 V logic | wiring diagrams, v21 docstring |
| Language | MicroPython (`machine`, `time`, `neopixel`) | all programs |
| Upload / run | Thonny; the program is saved as `main.py` on the Pico to run from battery | testing log trials 1–3 |
| On the robot now | `main_v21a` (you, 1 Dec). **Not in git**: the newest file in the repo is `main_v21.py` | — |
| Build step | None. MicroPython is interpreted, so a syntax error only shows up when the file runs | — |
| Off-robot testing | `Simulation/` digital twin: runs a `main_vNN.py` unmodified against fake `machine`/`time`/`neopixel` modules and a model of the course (Python 3.8+, no installs) | `Simulation/README.md` |
| Twin limitation | It runs **one file**: importing a local module (e.g. `import motors`) raises `ImportError` in the twin | `Simulation/twin/shim.py:563-574` |
| Onboard LED | GP25 | v20/v21, diagrams |

## 2. Power

| Item | Value | Source |
|---|---|---|
| Battery | 6 × AA, 9 V | both wiring diagrams; you confirmed "9 V, power is right" |
| Switch | In series with battery + | diagrams |
| Motor supply | Battery → L298N "12V" terminal directly | diagrams |
| Logic supply | Battery → 5 V regulator ("buck" in dwg04) → Pico VSYS (pin 39) and the sensors' 5 V rail | diagrams. **UNCONFIRMED:** regulator model and its minimum input voltage |
| L298N 5 V terminal | Not connected | diagrams |
| Reverse diode on VSYS | dwg04 recommends a 1N5817 (D1); the as-built diagram doesn't show one | diagrams |
| Shared ground | Battery −, L298N GND, regulator GND, Pico GND, sensors | diagrams |

The motors and the Pico share one battery. See AUDIT.md §E for why that matters.

## 3. Motor driver and motors

| Item | Value | Source |
|---|---|---|
| Driver | L298N dual H-bridge, ENA/ENB jumper caps **off** (enables driven by the Pico) | diagrams, log trial 2–3 |
| Left motor | Channel A (OUT1/2): ENA **GP10** (PWM), IN1 **GP11**, IN2 **GP12** | v21 lines 9, 57 |
| Right motor | Channel B (OUT3/4): ENB **GP15** (PWM), IN3 **GP13**, IN4 **GP14** | v21 lines 9, 58 |
| Forward direction | Left forward = IN2 high, IN1 low. Right forward = **IN3** high, IN4 low | v21 line 10. The right motor was turned round on 11 Nov. `robot_wiring_as_built.png` still says IN4 and is out of date on this point |
| PWM | 1 kHz; duty set as `duty_u16(percent * 655)` (0–100 % ≈ 0–65500) | v21 lines 59–60, 84 |
| Power window used | 25 % minimum (motor stalls below this), 55 % maximum | v21 lines 27–28 |
| Trims | Left 1.0, right 0.92 (right is the stronger motor) | v21 lines 29–30, trim tests |
| Stall point | About 23 % from rest on the floor (twin's estimate from the log); 18 % keeps a turning wheel turning (assumed) | `Simulation/twin/config.py` |
| Speed | About 19 cm/s at 40 % and 32 cm/s at 55 % (**twin estimate, not measured**) | Simulation QUESTIONNAIRE 24–25 |
| Motors / wheels | **UNCONFIRMED:** the twin assumes TT gear motors with 6.5 cm wheels | config.py "datasheet" |
| Encoders | **None** in any wiring or code | — |
| Gyro / IMU | **None** in any wiring or code | — |

PWM slice clash: GP26 (buzzer) shares PWM slice 5A with GP10 (ENA), so the buzzer can't
be a PWM pin while the motors run. It is driven as a plain on/off pin with the tone made
in software (CHANGELOG v20d).

## 4. Sensors

### Ultrasonic distance sensors: 3 × HC-SR04

| Sensor | TRIG | ECHO | Placement | Source |
|---|---|---|---|---|
| Left | **GP16** | **GP17** | Front-left chamfer, pointing 45° outward (CAD chamfer 46.6°) | v21 line 11, 63; diagrams; config.py |
| Front | **GP18** | **GP19** | Front centre, straight ahead | v21 line 64 |
| Right | **GP20** | **GP21** | Front-right chamfer, 45° outward | v21 line 65 |

- Supply: 5 V rail from the regulator.
- **No ECHO voltage dividers are fitted** (confirmed by you, 1 Dec). ECHO (5 V) goes straight
  into the Pico pins, which is outside the RP2040's 3.3 V rating (see AUDIT §E2). dwg04's dividers
  were planned, not built.
- Units: echo pulse width in µs; distance cm = µs / 58 (there and back).
- Datasheet range is 2–400 cm. The code times out after 6 ms (about 100 cm) and caps readings at
  `MAX_CM` = 65 cm.
- When nothing echoes, ECHO stays high for about 38 ms ("busy"). A new ping can't start until it drops
  (`Simulation/twin/config.py`, HC-SR04 datasheet).
- The pings are spaced (left, 10 ms, right, 5 ms, front) so one sensor doesn't hear another's echo
  (CHANGELOG v13c, v20f).
- Readings expected in a 30 cm corridor with the robot centred and parallel: about 8.8 cm along each
  45° beam (twin's model; **not measured**, QUESTIONNAIRE 32).

### IR module (task detection)

| Item | Value | Source |
|---|---|---|
| Pins | VCC 3V3 (pin 36), GND, OUT **GP22** | as-built diagram, v21 line 13 |
| Logic | Active low: reads 0 while the flag is in front of it | v21 line 13, v20 `IR_ACTIVE_LOW` |
| Type | Not specified. You confirmed it triggers only on the flag | you, 1 Dec |
| Placement | On the mast, about 1.5 cm behind the plate front (assumed by the twin) | config.py |

### Outputs used by the tasks

| Item | Pin | Notes | Source |
|---|---|---|---|
| Buzzer | **GP26** to GND | Passive buzzer; tone made in software by toggling the pin | v21 lines 14, 68; v20 `BUZZER_ACTIVE = False` |
| LED strip | **GP27** data | WS2812, 5 LEDs. **UNCONFIRMED:** which rail powers it | v21 lines 15, 69 |

## 5. Robot geometry

From your CAD sketch and the values you entered in the twin (`Simulation/calibration.json`).

| Item | Value |
|---|---|
| Plate | 15.0 cm wide × 17.2 cm long; front edge 6.5 cm with chamfers carrying the side sensors |
| Width across the side sensors | 19.0 cm (`sensor_span_cm`, your value) |
| Wheel track (centre to centre) | 12.6 cm (your value) |
| Axle to front / rear extreme | 8.5 cm / 12.0 cm (your values) |
| Drive | Two driven wheels (differential), plus a caster or skid (dwg02 shows a rear circle). **UNCONFIRMED** |

So the robot is 19 cm wide in a 30 cm corridor, leaving about **5.5 cm a side** when centred.

## 6. The course (not a general maze)

From the assessment brief, page 2. All cm.

- A **single fixed corridor**, nominally 30 cm wide, with walls on both sides. No junctions,
  no dead ends and no choices to make. One path from start to finish.
- Outer (left-hand) wall: 80 → 90° corner → 93 → 120° → 84 → 120° → 63 → 120° → 70, then a
  13 cm gap to the **Task Decider**.
- Inner (right-hand) wall: 50 → 90° → 51 → 120° → 76 → 120° → 107 → 120° → 81.
- Start: the 30 cm open end at the bottom of the first leg.
- Bends in order of travel: **right 90°, right 60°, left 60°, left 60°**.
- The brief's inner and outer lengths don't give a constant 30 cm width, so the real course may
  narrow or widen slightly (Simulation README "The course").
- Finish: the robot reaches the Task Decider at the end of the last leg. A random signal there selects
  one of three tasks.

### Task signal

- The Task Decider shows a flag in front of the IR sensor. The **length of time** it is held picks the
  task: about 3 s = buzzer, 5 s = light, 10 s = 360° rotation. The program decides only after the flag
  is removed. Holds under 2 s are ignored. Thresholds: under 4 s buzzer, 4–7.5 s light, 7.5 s or more spin.
  Source: v20g/v21 and CHANGELOG. Confirmed exact by you (1 Dec). The IR module triggers only on the
  flag, not on the Decider's body.

### Rules and marking (brief, rubric p.5)

| Component | Points | What "Excellent" requires |
|---|---|---|
| Course navigation | 40 | **No wall contact, one continuous run with no pauses to reorient, stays centred throughout.** "Good" (30–35) is "a pause or hesitation at one or more points, *for example slowing before a turn*". |
| Task detection and execution | 20 | Immediate, correct detection; clean task: prompt clear buzzer, light that activates properly, complete smooth rotation. Overshooting the rotation counts as a minor flaw. |
| Code quality | 30 | All three task functions correct, efficient, well organised, "a clean decision structure selecting between tasks, no redundancy". One file or a clearly organised folder, with navigation, task detection and each task clearly sectioned. |
| Build quality | 10 | Neat, secure wiring, no loose connections. |

- "Complete" means it navigates autonomously with no intervention, stops at the Decider, detects
  the signal and performs the right task.
- No time limit is stated for the run. The presentation slot is 10 minutes including the demo.
- Demo dates: **8, 9 or 11 December 2026** (your section). Code and video are due the same day at 23:00.
  A recorded video of a successful run can stand in if the live demo fails.
