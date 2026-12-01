#!/usr/bin/env python3
"""Run main_v22.py through the digital twin in ../../Simulation (used read-only, never edited).

    python3 rewrite/tests/twin_check.py                  40 varied runs of v22, plus v21 on the same seeds
    python3 rewrite/tests/twin_check.py --runs 100       more runs
    python3 rewrite/tests/twin_check.py --set KP=2.5 --set KD=0.8   try other values (file untouched)
    python3 rewrite/tests/twin_check.py --tasks          also check all three tasks end to end
    python3 rewrite/tests/twin_check.py -v               one line per run

For v22 the program is loaded without starting it, Navigator.enter is wrapped to record every
state change (so bends, sharp turns and recoveries can be counted), then main() is called.
The twin itself, its course and its sensor model are exactly what Simulation/run.py uses.

Exit code 0 only if every v22 run completes with the right task.
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REWRITE = os.path.dirname(HERE)
REPO = os.path.dirname(REWRITE)
sys.path.insert(0, os.path.join(REPO, "Simulation"))

from twin import config, params, sim          # noqa: E402
from twin.shim import SimStop, World, make_env  # noqa: E402


def calibration():
    return config.with_uncertainty(*config.load(os.path.join(REPO, "Simulation", "calibration.json")))


def run_once(source, name, seed, task, vary, cal, hook=True):
    """One attempt. Returns the twin's summary plus 'states' (v22 only) and steering metrics."""
    world = World(cal, seed=seed, task=task, vary=vary, t_max=70.0, want_trace=True, hardware="auto")
    env = make_env(world)
    states = []
    error = None
    try:
        if hook:
            env["__name__"] = "twin_check"            # define everything, don't start
            exec(compile(source, name, "exec"), env)
            original = env["Navigator"].enter

            def enter(self, state, now):
                states.append((now, state, getattr(self, "sharp", False)))
                return original(self, state, now)

            env["Navigator"].enter = enter
            env["main"]()
        else:
            exec(compile(source, name, "exec"), env)
        world.end("program_end")
    except SimStop:
        pass
    except SystemExit:
        world.end("program_end")
    except Exception as exc:                          # report, don't crash the batch
        error = "%s: %s" % (type(exc).__name__, exc)
        world.end("firmware_error")
    for _ in range(150):                              # let the wheels run down, as sim.simulate does
        try:
            world._step()
        except SimStop:
            pass
    result = sim.summarise(world, error, seed, True)
    result["states"] = states
    result.update(steering_metrics(result["trace"], world))
    del result["trace"]
    return result


def steering_metrics(tr, world):
    """Yaw-rate reversals (weaving) and peak yaw rate while driving, from the twin's trace."""
    t0 = world.t_first_motion
    t1 = world.t_stop if world.t_stop is not None else (tr["t"][-1] if tr["t"] else 0)
    if t0 is None or len(tr["t"]) < 3:
        return {"reversals": 0, "peak_yaw": 0.0}
    rates, last_t, last_th = [], None, None
    smooth = 0.0
    for t, th in zip(tr["t"], tr["th"]):
        if t < t0 or t > t1:
            continue
        if last_t is not None and t - last_t >= 0.04:  # sample at the control rate
            raw = math.degrees(th - last_th) / (t - last_t)
            smooth += 0.5 * (raw - smooth)
            rates.append(smooth)
            last_t, last_th = t, th
        elif last_t is None:
            last_t, last_th = t, th
    reversals, sign = 0, 0
    for r in rates:                                   # count left/right swings over 15 deg/s
        if r > 15 and sign <= 0:
            reversals += sign < 0
            sign = 1
        elif r < -15 and sign >= 0:
            reversals += sign > 0
            sign = -1
    return {"reversals": reversals, "peak_yaw": max((abs(r) for r in rates), default=0.0)}


def summary(label, runs, v22):
    n = len(runs)
    ok = sum(r["outcome"] == "success" for r in runs)
    clean = sum(r["contacts"] == 0 for r in runs)
    legs = {}
    for r in runs:
        for leg in r["contact_legs"]:
            legs[leg] = legs.get(leg, 0) + 1
    times = [r["nav_time"] for r in runs if r["nav_time"]]
    print("%s  (%d runs)" % (label, n))
    print("  completed + right task   %3d / %d" % (ok, n))
    print("  no wall contact          %3d / %d   contacts by leg: %s" % (
        clean, n, ", ".join("leg %d: %d" % kv for kv in sorted(legs.items())) or "none"))
    print("  drive time               %.1f s mean, %.1f s max" % (
        sum(times) / max(1, len(times)), max(times or [0])))
    print("  centring (0 = centre)    %.2f mean, %.2f worst" % (
        sum(r["off_mean"] for r in runs) / n, max(r["off_max"] for r in runs)))
    print("  weave reversals          %.1f per run;  peak turn rate %.0f deg/s mean" % (
        sum(r["reversals"] for r in runs) / n, sum(r["peak_yaw"] for r in runs) / n))
    print("  hesitations              %d runs" % sum(r["hesitations"] > 0 for r in runs))
    if v22:
        def count(r, state, sharp=None):
            return sum(1 for _, s, sh in r["states"] if s == state and (sharp is None or sh == sharp))
        bends = [count(r, "turn", False) for r in runs]
        sharps = [count(r, "turn", True) for r in runs]
        recov = [count(r, "recover") for r in runs]
        print("  bend arcs per run        min %d, max %d, mean %.1f" % (min(bends), max(bends), sum(bends) / n))
        print("  sharp turns per run      min %d, max %d, mean %.1f" % (min(sharps), max(sharps), sum(sharps) / n))
        print("  recoveries               %d in total;  failed (gave up) %d" % (
            sum(recov), sum(1 for r in runs if any(s == "failed" for _, s, _ in r["states"]))))
    bad = [r for r in runs if r["outcome"] != "success"]
    for r in bad[:8]:
        print("    seed %d: %s%s" % (r["seed"], r["outcome"], ("  " + r["error"]) if r["error"] else ""))
    return ok == n


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--runs", type=int, default=40)
    ap.add_argument("--seed", type=int, default=1, help="first seed")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                    help="override a number in CONFIG for this check only")
    ap.add_argument("--tasks", action="store_true", help="cycle buzzer/light/spin instead of buzzer only")
    ap.add_argument("--no-compare", action="store_true", help="skip main_v21.py")
    ap.add_argument("--fixed", action="store_true", help="no run-to-run variation")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    cal = calibration()
    with open(os.path.join(REWRITE, "main_v22.py")) as f:
        v22 = f.read()
    overrides = {}
    for item in args.set:
        name, value = item.split("=", 1)
        overrides[name.strip()] = float(value)
    if overrides:
        v22 = params.apply_overrides(v22, overrides)
        print("overrides:", overrides)

    tasks = ["buzzer", "light", "spin"] if args.tasks else ["buzzer"]
    seeds = range(args.seed, args.seed + args.runs)
    runs = []
    for i, seed in enumerate(seeds):
        r = run_once(v22, "main_v22.py", seed, tasks[i % len(tasks)], not args.fixed, cal)
        runs.append(r)
        if args.verbose:
            turns = "".join("B" if not sh else "S" for _, s, sh in r["states"] if s == "turn")
            print("  seed %3d %-6s %-14s %5.1f s  contacts %d %-10s turns %-8s rev %2d peak %3.0f%s" % (
                seed, r["task"], r["outcome"], r["nav_time"] or 0, r["contacts"],
                str(r["contact_legs"]), turns, r["reversals"], r["peak_yaw"],
                ("  spin %.0f deg" % r["spin_deg"]) if r["task"] == "spin" and r["spin_deg"] else ""))
    all_ok = summary("main_v22.py", runs, True)

    if not args.no_compare:
        path = os.path.join(REPO, "main_v21.py")
        with open(path) as f:
            v21 = f.read()
        old = [run_once(v21, "main_v21.py", seed, tasks[i % len(tasks)], not args.fixed, cal, hook=False)
               for i, seed in enumerate(seeds)]
        print()
        summary("main_v21.py (same seeds)", old, False)
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
