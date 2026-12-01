# Audit: why the robot overcorrects and stops

## Update after your answers (1 Dec)

- **Stopping at the end works.** The robot stops at the Decider on the front sensor and does
  the task. So B1/B2 are *latent* risks (they haven't bitten on the real course) rather than the
  reported fault. They're still fixed in the design, because they're one bad reading away from
  a frozen robot.
- **The real faults are overcorrecting on bends, twitching on straights, and suddenly
  "powering fast to the right".** That moves C1–C6 to the top. Two paths in v21 produce
  exactly "power hard to the right":
  1. The right reading jumps long (the opening at a bend, or a stray long echo under 65 cm),
     so the error saturates at −8 cm and the wheels get about 52 % / 26 % (C1, C3, C5).
  2. A front reading under 8 cm (real, or a one-loop cross-talk spike) with `left <= right`
     picks a right pivot: left wheel at 55 %, right wheel stopped (C6). Ties go right
     (line 177, `1 if left > right else -1`).
- **No ECHO dividers are fitted**: E2 is confirmed, not hypothetical.
- **The robot runs `main_v21a`, which isn't in git.** This audit is of `main_v21.py`. If v21a
  changed any driving numbers, the line references still hold but the exact values may differ.

---

Read-only audit of `main_v21.py`, the current program and the newest firmware in git.
Line numbers refer to `main_v21.py` unless another file is named. Each item has a
likelihood: **High** means it fits the reported symptom and is likely on this course;
**Medium** means it can contribute; **Low** means it's worth fixing but probably not the cause.

---

## A. What the git history shows

1. **No firmware has changed since v21 (14 Nov).** Every commit after `67038d4`
   (Create main_v21.py) touches only `Simulation/`, `simulation/references/` or the changelog.
   The CHANGELOG records v21 on 14 Nov as "completes the course and stops at the end in
   about 20 s". If the robot is now unreliable on the same code, something physical changed
   (batteries, wiring, sensor mounting, the course) or v21 was only marginal and passed on a
   good run. Questions Q1–Q2 below ask about this.

2. **The big behaviour change was v13a (11 Nov), when the left sensor started working.**
   `diff "py code archive/working10_11_2026.py" "py code archive/navigation/navigation_v13c.py"`
   shows that the last version recorded as completing the corridor (v12 / working10_11_2026)
   read the left sensor on GP28/GP27, where nothing was connected. So:
   - The left reading was always "no echo", and `left` stayed at its starting 10.0 forever.
     The "centring" law `error = left − right` was really **right-wall following at a fixed
     target** (`error = 10 − right`).
   - The end check `front < STOP_CM and (left open or right open)` reduced to
     `front < STOP_CM`, because the left always read open.

   v13a moved the left pins to GP16/GP17. From then on:
   - Both walls feed the error, so a sideways shift of *x* changes the error by 2*x*, not *x*,
     and a heading change moves both readings in opposite directions. **The loop gain roughly
     doubled.** The gains had been tuned on the one-sided version (v8: KP 3).
   - The end check started depending on real side readings, so a **bend can now look like the
     end** (exactly the v11a failure in the testing log, trial 14).

   v13c–v18 then retuned something on almost every run (KP 3 → 2 → 1.5, base speed 50 → 40,
   trims 0.90 → 1.1 → 1.05 → 0.95 → 0.92 after the right motor was turned round, FRONT_TURN 15
   → 5 → 10 → 4 → 8, STOP 5 → 8 → 14 → 8 → 12). v19 → v21 left the driving unchanged apart from
   a 5 ms ping gap and the pivot-direction lock (v20f). The current numbers come from short
   trial-and-error sessions on a controller whose structure changed under them.

3. **The digital twin doesn't reproduce the stopping.** With `vary` on, v21 reaches the Decider
   in 100 of 100 twin runs (buzzer task); 7 have one light wall touch. Whatever stops the real
   robot isn't in the twin's model. The likely candidates are the sensor dropouts, power and
   wiring issues below, which the twin models only lightly or not at all.

---

## B. Causes of random stopping / freezing

### B1. A false "end of course" freezes the robot for good. High
- End check: lines 157–163. If it fires anywhere except the Decider, `navigate()` returns,
  then `detect_task()` waits for the flag in `while IR.value() == 1` (lines 201–202), which
  has **no timeout**. Driving never resumes. v20 had a 60 s run timeout and a 60 s flag
  timeout; v21 removed both (CHANGELOG).
- From the outside this looks like "it just stopped". There's no LED, sound or log line to
  show the end check fired.

### B2. "Side open" includes readings that are invalid, not open. High
- `read_cm` returns `MAX_CM` for three different things: the sensor is still busy from its
  last ping (line 100–101), no echo came back (106–107), or a real distance of 65 cm or more (108).
- The end check uses `max(raw_l, raw_r) >= MAX_CM` (line 157), so a missed or busy ping counts
  as "the side is open".
- `front < STOP_CM` (12 cm) is true **at every bend**. The robot only pivots when front < 8 cm
  (line 173), so it passes through 12 → 8 cm on the way into each corner. At a bend the outside
  sensor is looking down the next leg. On a straight, a 45° beam on a smooth wall can miss.
- Only `END_CONFIRM = 3` loops (about 60–120 ms, 1–2 cm of travel) separate a corner from a false stop.

### B3. A missing front echo counts as "clear ahead". Medium
- Front busy or no echo → `MAX_CM` (lines 100, 106) → no pivot (line 173). Facing a wall at an
  angle, an HC-SR04 often gets no echo (the sound reflects away). The robot then drives into
  the wall and sits there with the motors on. **There is no stuck detection.**

### B4. A pivot has no time limit. Medium
- While front < 8 cm the robot pivots with one wheel stopped and the other at full power
  (lines 178–181) for as long as it takes. If the nose or chamfer catches the wall, the front
  reading never clears and it pushes forever. With 5.5 cm clearance each side (HARDWARE §5),
  a pivot about one wheel can swing the outer front corner into the wall.

### B5. Commands near the stall limit. Medium
- Any non-zero command is clamped to 25–55 % (line 83). The twin estimates a start-from-rest
  stall at about 23 %, measured with fresh batteries. With a tired battery and the L298N's
  roughly 2 V internal drop, a wheel commanded at 25 % (the inside wheel in a hard correction,
  e.g. `40 − 1.5×8 = 28` → right `28 × 0.92 = 25.8`) can stop turning. The robot then pivots
  on that wheel or stalls.
- The trim is applied **before** the clamp (lines 89–90, 83), so at the limits both wheels get
  the same 25 % or 55 % and the trim stops working, exactly when the robot is correcting hardest.

### B6. Uncaught error leaves the motors running. Low
- v21 has no `try/finally` (lines 254–258; v20 had one, lines 339–356). Any exception, or
  stopping the program from Thonny, leaves the last PWM duty on the pins and the robot drives on.

### B7. Task detection can hang or pick the wrong task. Medium (task marks, not driving)
- `while IR.value() == 0` (lines 204–205) has no timeout. If the IR module sees the Decider's
  body continuously, the robot never chooses a task. v20 capped this with `MAX_HOLD = 15 s`;
  v21 removed it.
- No debounce: one 20 ms flicker during a 10 s hold ends the timing early (e.g. at 4.5 s →
  light instead of spin). Holds over 2 s are acted on at once.

---

## C. Causes of overcorrecting / zig-zag / swinging into walls

### C1. Proportional-only control with a high effective gain. High
- Lines 185–189: `left/right = BASE ± KP × error`, KP 1.5 %/cm, error capped at ±8 cm. At the cap
  the wheels get 28 % and 52 %. By the twin's motor model that turns at roughly 100°/s.
- There's no derivative term, no rate limit and nothing to slow the correction as the robot
  comes back to centre. It reaches centre still turning, overshoots, and corrects the other way.
- The side readings are short (about 9 cm along the beam when centred), so heading changes them a
  lot. With the twin's geometry, a **10° heading error alone gives about 2.3 cm of error**, and
  about 25° saturates the ±8 cm cap. (Seeing heading does help damp the loop, but it also makes
  the gain effectively higher than KP suggests.)

### C2. The deadband creates a step. High
- Lines 186–187: `if abs(error) <= 2: error = 0`. At 2.0 cm the correction is 0. At 2.01 cm it
  jumps straight to 3 % per wheel (a 6-point difference). On a straight the robot alternates
  between "no correction" and a sudden kick. The testing log calls v8 "jittery on straights"
  (trial 9).

### C3. Raw single readings steer directly; no filtering. High
- Lines 167–170 use each ping as it arrives. One outlier (cross-talk, a reflection off the
  next wall at a bend) gives a full-size correction for that loop.

### C4. "Hold last good value" has no age limit. High
- Lines 167–170: a missed ping keeps the previous value **forever**. When one side keeps
  missing (smooth wall at 45°, or a bend), the error mixes a stale number with a fresh one. As
  the robot turns, only the fresh side changes, so the controller sees a wrong error and can
  steer towards the wall. "Hold for N loops, then treat the side as unknown" is missing.

### C5. Bend behaviour depends on whether a long reading is under or over 65 cm. High
- At a bend the outside sensor looks down the next leg. If it reads under 65 cm, it's valid:
  `right` becomes large, the error hits −8 cm and the robot turns hard towards the opening. That
  is how it "steers round" bends, and it can cut the inside corner. If it reads 65 cm or more, the
  value is held and the robot drives straight until front < 8 cm and then pivots.
- So the same bend is taken two different ways depending on a few cm of range, the battery and
  the exact entry angle. The result is inconsistent corners and occasional swings into the inside wall.

### C6. Pivot/centring flip-flop at the front threshold. Medium
- Line 173 `front < FRONT_TURN_CM` has no hysteresis. Readings around 8 cm alternate between a
  full pivot (0 % / 55 %) and centring (about 40 % / 40 %) **loop by loop**. `turn` is reset as
  soon as the front reads over 8 cm once (line 183), so the direction lock only covers an
  unbroken run of short readings.

### C7. No transition out of a pivot. Medium
- As soon as front ≥ 8 cm, full-gain centring starts again (line 183 onward) while the robot is
  still angled in the bend, where the side readings are dominated by the corner's geometry. That
  produces a large correction straight after the turn: the swing after a bend.

### C8. Motor commands jump instantly. Medium
- No ramp: commands go from 0/55 to 40/40 to 28/52 between loops. That causes wheel slip, jerks
  and current spikes, which also feed the power problem in §E.

### C9. Irregular loop timing. Low
- Each loop is 20 ms of fixed sleeps (lines 151, 153, 191) plus three `time_pulse_us` calls,
  each blocking up to 6 ms for the echo to start and up to 6 ms for it to end. The loop runs
  anywhere from about 20 to 55 ms. That doesn't matter much for P-only control, but any D term
  or timer needs the real elapsed time.

---

## D. Items checked that are fine

- No `pulseIn`-style 1 s timeouts: `time_pulse_us(..., 6000)` (line 105) is short.
- No divide-by-zero: the only divisions are by constants (58, 1000) and `500000 // freq`, which
  is guarded by `if freq == 0` (lines 222–225).
- No integral term, so there's no windup.
- No serial printing in the loop (v21 has none). The flip side is that there's **no
  telemetry**, so a failed run leaves no evidence.
- No NaN sources.

---

## E. Possible power and wiring problems (flagged, not fixed in code)

1. **Shared battery, possible brownout.** Motors and the 5 V regulator run from the same 6 × AA
   pack (HARDWARE §2). Motor start and stall current sags the pack. If the regulator's input
   falls below its minimum, the Pico resets. A reset looks like this: the robot stops, **the
   green start-up light sequence plays again**, and about 3 s later it drives off again. That
   would also look like "randomly stops". Q3 asks whether you've seen it.
2. **ECHO pins may be getting 5 V.** The v20 docstring says no dividers are fitted; dwg04 shows
   1k/2k dividers. A 5 V ECHO into an RP2040 pin is outside its rating and can give erratic
   readings or damage the pin.
3. **Sensor noise from the motors.** HC-SR04s sharing the 5 V rail with a supply loaded by the
   motors can produce false short readings.
4. **Breadboard connections.** Vibration on a breadboard can make a sensor intermittent. That
   shows up as a run of "no echo" on one side, which feeds B2 and C4.
5. **Reverse-feed diode.** dwg04 recommends a 1N5817 on VSYS when the Pico is also on USB; the
   as-built diagram doesn't show one. This affects bench testing with USB and battery both connected.

---

## F. Questions asked at Checkpoint 1 (answered 1 Dec; see the update at the top)

**About the symptoms (these decide what to fix first)**

- **Q1.** What exactly happens when it "stops"? Where (which bend, or a straight)? Does it stay
  stopped for good (points to B1/B2), stop and then carry on by itself (power or pivot), or push
  against a wall with the wheels turning or buzzing (B3/B4/B5)? Does the **green start-up light
  sequence replay** when it stops (a reset, see E1)?
- **Q2.** Which file is on the Pico as `main.py` right now? v21 was reported completing on 14 Nov
  and no firmware has changed in git since. When did it get worse, and what changed physically in
  between (new batteries, rewiring, sensors remounted, a different corridor)?
- **Q3.** Where does it overcorrect: on the straights, just after bends, or both? Gentle weaving
  or ±45° swings?

**About the hardware**

- **Q4.** Are the 1k/2k voltage dividers fitted on the three ECHO lines, or not?
- **Q5.** Alkaline or NiMH AAs? Which 5 V regulator module? Which rail powers the LED strip?
- **Q6.** TT gear motors with 6.5 cm wheels? I've assumed **no encoders and no gyro/IMU**: is that right?
- **Q7.** What model is the IR module, and does it ever trigger on the Decider's body when no flag
  is shown?

**About the task and your preferences**

- **Q8.** Are the flag times (3 / 5 / 10 s) from the course staff, and exact? The brief only says
  "a random signal".
- **Q9.** Your prompt says "maze". The course is a single fixed corridor (HARDWARE §6) with no
  junctions or choices, so I plan **no mapping, no turn-around state and no junction logic**.
  Agreed?
- **Q10.** Your prompt asks to slow down before turns and pause/settle after them, and to back up
  in RECOVER. The rubric marks "a pause or hesitation, for example slowing before a turn" as
  *Good* (30–35) rather than *Excellent* (36–40). I'd propose steering continuously through bends
  with at most a modest, smooth speed reduction, no full stop, and keeping RECOVER as an emergency
  path only. Do you want that, or the full slow/pause/settle?
- **Q11.** Timeline: which demo day is yours (8, 9 or 11 Dec)? That leaves roughly a week for a
  rewrite **plus** on-robot tuning. I suggest keeping `main_v21.py` untouched as a fallback for the
  video. OK?
- **Q12.** File layout: the brief accepts one file or a clearly organised folder, but the twin can
  only run a single file. Options: (a) one well-sectioned `main_v22.py` (runs in the twin as it is,
  and matches the brief's "one coherent programme"), or (b) several modules, which needs a small
  change to the twin to support imports. I lean to (a). Which do you prefer?
- **Q13.** Git: this session has to develop on the branch `claude/stoic-fermi-0g4uzv` rather than a
  new `rewrite` branch. Is that acceptable? The old code is already archived in `py code archive/`
  and git history. Should `main_v19/v20/v21.py` stay at the root? The twin's program picker only
  looks for `main_v*.py` at the root.
