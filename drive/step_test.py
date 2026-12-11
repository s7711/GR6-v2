"""Wheel speed-loop step test: drive a fixed set of speed steps and
measure how each wheel follows them.

Why (2026-12-10): path following weaves at ~0.2 Hz, and the wheels lag
their commands by ~0.9 s and run ~18% slow in steady state. The Pico's
speed loop has no feedforward (Kf 0), so every PWM count comes from a
leaky integrator. This script measures the loop before and after a
gain change, on the ground (the robot's weight and the rolling
resistance are part of the plant, so free wheels would mislead).

What it does:
  1. refuses to start if navigate, jobs or missions is running;
  2. applies any --set gains live (drive's /tuning, both wheels);
  3. sends the steps through drive's /command/auto at 10 Hz:
     straight 0 -> 0.1 -> 0.2 -> 0.1 -> 0 m/s, then the same backwards
     (so the robot ends near where it started, ~1.2 m each way), then a
     turn in place each way;
  4. always stops and puts the original gains back, even on Ctrl-C;
  5. pulls its time window out of drive's own 10 Hz log, prints per-step
     figures per wheel and saves a JSON + PNG in drive/data/step_tests/.

A manual jog from the web page takes over at once (drive's arbiter);
the script sees its commands refused and stops. A stall cutoff (SF)
stops it too.

Usage (drive running, robot on a clear, flat patch):
  venv/bin/python drive/step_test.py --label baseline
  venv/bin/python drive/step_test.py --label kf2 --set Kf=2.0
  venv/bin/python drive/step_test.py --set Kf=2.0 --set Kb=0.4 --no-turns
  venv/bin/python drive/step_test.py --analyse drive/data/step_tests/<file>.json

Figures per step and wheel (speeds from encoder positions, centred
differences, so no added lag):
  ramp50/90  when the Pico's own ramped setpoint (Am) reached 50/90% of
             the step - the part that's deliberate smoothing
  t50/t90    when the wheel's speed reached 50/90% of the way from the
             speed it actually had to the speed it actually settled at
  over       overshoot past the settled speed, % of that change
  ss / err   mean speed over the last 1 s of the step, and its error
             against the command (% of the command)
  sd         the speed's standard deviation over that last 1 s - hunting
             or ground roughness

Use a smooth surface (swept concrete). On gravel the speed scatters by
~0.04 m/s (sd, 2026-12-10 leg starts), which swamps the overshoot and
steady-state figures of any one 3 s step.
"""

import argparse
import json
import math
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import requests

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(REPO))
from shared.config import load_config  # noqa: E402

LOGS_DIR = HERE / "data" / "logs"
OUT_DIR = HERE / "data" / "step_tests"
COMMAND_HZ = 10
SS_WINDOW_S = 1.0       # steady state = the mean over this much at the end of each step
SPEED_HALF_WIDTH = 2    # centred difference over +-2 log records (~0.4 s span)
PEAK_HALF_WIDTH = 2     # overshoot from a further +-2-record mean: on gravel the speed
                        # swings +-15 counts/s record to record (2026-12-10 logs)

STRAIGHT = [(0.1, 0.1, 3.0), (0.2, 0.2, 3.0), (0.1, 0.1, 3.0), (0.0, 0.0, 2.0)]
TURNS = [(0.1, -0.1, 3.0), (0.0, 0.0, 2.0), (-0.1, 0.1, 3.0), (0.0, 0.0, 2.0)]


def build_sequence(back=True, turns=True, dwell_scale=1.0):
    """[(left_mps, right_mps, seconds)], starting from a 1 s stop."""
    seq = [(0.0, 0.0, 1.0)] + list(STRAIGHT)
    if back:
        seq += [(-l, -r, s) for l, r, s in STRAIGHT]
    if turns:
        seq += TURNS
    return [(l, r, s * dwell_scale if (l or r) else s) for l, r, s in seq]


def parse_set(items):
    """["Kf=2.0", "Kb=0.5,0.6"] -> {"Kf": (2.0, 2.0), "Kb": (0.5, 0.6)}."""
    out = {}
    for item in items or []:
        name, _, val = item.partition("=")
        parts = [float(v) for v in val.split(",")]
        if not name or len(parts) not in (1, 2):
            raise ValueError(f"--set wants NAME=VALUE or NAME=LEFT,RIGHT, got {item!r}")
        out[name] = (parts[0], parts[-1])
    return out


# ---------------------------------------------------------------- analysis

def wheel_speeds(rows, side, counts_per_metre):
    """Centred-difference speed (m/s) at each log row, from positions."""
    t = [r["t"] for r in rows]
    p = [r[f"{side}M_position"] for r in rows]
    h = SPEED_HALF_WIDTH
    v = [None] * len(rows)
    for i in range(h, len(rows) - h):
        dt = t[i + h] - t[i - h]
        if dt > 0:
            v[i] = (p[i + h] - p[i - h]) / dt / counts_per_metre
    return v


def _crossing(ts, vs, t0, v0, v1, frac):
    """Seconds after t0 when (v - v0)/(v1 - v0) first reaches frac."""
    for t, v in zip(ts, vs):
        if v is not None and (v - v0) / (v1 - v0) >= frac:
            return t - t0
    return None


def _tail(ts, speeds):
    return [v for t, v in zip(ts, speeds) if v is not None and t >= ts[-1] - SS_WINDOW_S]


def _smoothed(speeds):
    h = PEAK_HALF_WIDTH
    out = []
    for i in range(len(speeds)):
        w = [v for v in speeds[max(0, i - h):i + h + 1] if v is not None]
        out.append(sum(w) / len(w) if len(w) == 2 * h + 1 else None)
    return out


def analyse_step(ts, speeds, setvels, t0, v0, v1, v0_actual):
    """Figures for one wheel over one step (ts, speeds and setvels
    already cut to the step's window; speeds/setvels in m/s). v0/v1 are
    the commands before and after; v0_actual is the speed the wheel had
    actually settled at before the step. The timings and overshoot run
    from the actual speed before to the actual speed after, so a
    steady-state shortfall doesn't pose as overshoot or lag; err_pct
    reports the shortfall on its own."""
    res = {"from": v0, "to": v1}
    tail = _tail(ts, speeds)
    ss = sum(tail) / len(tail) if tail else None
    if ss is not None:
        res["ss"] = ss
        res["sd"] = math.sqrt(sum((v - ss) ** 2 for v in tail) / len(tail))
        if v1:
            res["err_pct"] = (ss - v1) / v1 * 100   # negative = slower than commanded, either direction
    if v1 != v0:
        res["ramp50"] = _crossing(ts, setvels, t0, v0, v1, 0.5)
        res["ramp90"] = _crossing(ts, setvels, t0, v0, v1, 0.9)
        a0 = v0 if v0_actual is None else v0_actual
        if ss is not None and abs(ss - a0) > 0.02:
            res["t50"] = _crossing(ts, speeds, t0, a0, ss, 0.5)
            res["t90"] = _crossing(ts, speeds, t0, a0, ss, 0.9)
            beyond = [(v - ss) / (ss - a0) for v in _smoothed(speeds) if v is not None]
            res["over_pct"] = max(0.0, max(beyond, default=0.0)) * 100
    return res


def analyse(record):
    """Per-step, per-wheel figures from a saved run record."""
    rows = record["rows"]
    cpm = record["counts_per_metre"]
    steps = record["steps"]  # [{"t": start, "left": , "right": }]
    out = []
    for side, key in (("L", "left"), ("R", "right")):
        speeds = wheel_speeds(rows, side, cpm)
        setvels = [r[f"{side}M_setvel"] / cpm for r in rows]
        before = None
        for k in range(1, len(steps)):
            t0, t1 = steps[k]["t"], steps[k + 1]["t"] if k + 1 < len(steps) else record["t_end"]
            idx = [i for i, r in enumerate(rows) if t0 <= r["t"] < t1]
            if not idx:
                before = None
                continue
            ts = [rows[i]["t"] for i in idx]
            sp = [speeds[i] for i in idx]
            fig = analyse_step(ts, sp, [setvels[i] for i in idx], t0, steps[k - 1][key], steps[k][key],
                               0.0 if steps[k - 1][key] == 0 and before is None else before)
            fig.update(step=k, wheel=side)
            out.append(fig)
            before = fig.get("ss")
    return out


def _fmt(v, spec):
    return "   -  " if v is None else format(v, spec)


def print_table(figs):
    print(f"{'step':>4} {'wheel':>5} {'from':>6} {'to':>6} {'ramp50':>6} {'ramp90':>6} "
          f"{'t50':>6} {'t90':>6} {'over%':>6} {'ss':>6} {'err%':>6} {'sd':>6}")
    for f in sorted(figs, key=lambda f: (f["step"], f["wheel"])):
        print(f"{f['step']:>4} {f['wheel']:>5} {f['from']:>6.2f} {f['to']:>6.2f} "
              f"{_fmt(f.get('ramp50'), '6.2f')} {_fmt(f.get('ramp90'), '6.2f')} "
              f"{_fmt(f.get('t50'), '6.2f')} {_fmt(f.get('t90'), '6.2f')} "
              f"{_fmt(f.get('over_pct'), '6.0f')} {_fmt(f.get('ss'), '6.3f')} {_fmt(f.get('err_pct'), '6.0f')} {_fmt(f.get('sd'), '6.3f')}")
    moving = [f for f in figs if f["to"] and f.get("t90") is not None]
    if moving:
        lag = sum(f["t90"] - (f.get("ramp90") or 0) for f in moving) / len(moving)
        err = [f["err_pct"] for f in moving if f.get("err_pct") is not None]
        print(f"\nmean t90 beyond the ramp: {lag:.2f} s; "
              f"mean steady-state error: {sum(err) / len(err):+.0f}%" if err else "")


def plot(record, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows, cpm = record["rows"], record["counts_per_metre"]
    t0 = record["steps"][0]["t"]
    t = [r["t"] - t0 for r in rows]
    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    for ax, side, key in ((axes[0], "L", "left"), (axes[1], "R", "right")):
        st = [s["t"] - t0 for s in record["steps"]] + [record["t_end"] - t0]
        cmd = [s[key] for s in record["steps"]]
        ax.step(st, cmd + [cmd[-1]], where="post", color="k", lw=1, label="command")
        ax.plot(t, [r[f"{side}M_setvel"] / cpm for r in rows], "--", color="grey", label="ramped setpoint (Am)")
        ax.plot(t, [r[f"{side}M_vel_filt"] / cpm for r in rows], color="tab:orange", lw=1, label="filtered speed (Kb)")
        ax.plot(t, wheel_speeds(rows, side, cpm), color="tab:blue", label="speed from encoder")
        ax2 = ax.twinx()
        ax2.plot(t, [r[f"{side}M_out"] for r in rows], color="tab:green", lw=0.8, alpha=0.6)
        ax2.set_ylabel("PWM out", color="tab:green")
        ax2.set_ylim(-260, 260)
        ax.set_ylabel(f"{key} wheel m/s")
        ax.set_ylim(-0.3, 0.3)
        ax.grid(alpha=0.3)
    axes[0].legend(loc="upper right", fontsize=8)
    axes[0].set_title(f"{record['label']}  {record['gains_text']}")
    axes[1].set_xlabel("s")
    fig.tight_layout()
    fig.savefig(png, dpi=90)


# ------------------------------------------------------------ robot side

class Drive:
    def __init__(self, cfg):
        svc = cfg["services"]
        self.url = f"http://127.0.0.1:{svc['drive']['port']}"
        self.ws_url = f"ws://127.0.0.1:{svc['drive']['port']}/ws/drive"
        self.busy_checks = [
            ("navigate", f"ws://127.0.0.1:{svc['navigate']['port']}/ws/navigate"),
            ("jobs", f"http://127.0.0.1:{svc['jobs']['port']}/control/status"),
            ("missions", f"http://127.0.0.1:{svc['missions']['port']}/control/status"),
        ]
        self.latest = None
        self._stop = threading.Event()

    def _ws_one(self, url):
        import simple_websocket
        c = simple_websocket.Client.connect(url)
        try:
            return json.loads(c.receive(timeout=5))
        finally:
            c.close()

    def check_idle(self):
        for name, url in self.busy_checks:
            try:
                st = self._ws_one(url) if url.startswith("ws") else requests.get(url, timeout=3).json()
            except Exception as e:  # a service that's down can't be driving
                print(f"({name} not reachable: {e.__class__.__name__}; carrying on)")
                continue
            if st.get("state") == "running":
                sys.exit(f"{name} is running - not starting the step test")

    def watch(self):
        """Keep self.latest fresh from drive's 5 Hz feed (for SF)."""
        import simple_websocket

        def loop():
            c = simple_websocket.Client.connect(self.ws_url)
            while not self._stop.is_set():
                try:
                    self.latest = json.loads(c.receive(timeout=1) or "null") or self.latest
                except Exception:
                    pass
            c.close()
        threading.Thread(target=loop, daemon=True).start()
        deadline = time.time() + 5
        while self.latest is None and time.time() < deadline:
            time.sleep(0.1)
        if self.latest is None:
            sys.exit("no data from drive's feed")

    def tuning(self, name):
        return self.latest[f"tuning_{name}_L"], self.latest[f"tuning_{name}_R"]

    def set_tuning(self, name, left, right):
        r = requests.post(f"{self.url}/tuning", json={"name": name, "left": left, "right": right}, timeout=3)
        r.raise_for_status()

    def command(self, left, right):
        r = requests.post(f"{self.url}/command/auto", json={"left_mps": left, "right_mps": right}, timeout=1)
        return r.ok and r.json().get("accepted", False)

    def close(self):
        self._stop.set()


def read_log_window(t0, t1):
    rows = []
    for f in sorted(LOGS_DIR.glob("*.jsonl"))[-3:]:
        with open(f) as fh:
            for line in fh:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if t0 <= r.get("t", 0) <= t1 and "LM_position" in r:
                    rows.append(r)
    return rows


def run(args):
    cfg = load_config()
    gains = parse_set(args.set)
    seq = build_sequence(back=not args.no_back, turns=not args.no_turns, dwell_scale=args.dwell_scale)
    drive = Drive(cfg)
    drive.check_idle()
    drive.watch()
    original = {name: drive.tuning(name) for name in gains}
    gains_text = " ".join(f"{n}={l:g}" + (f",{r:g}" if r != l else "") for n, (l, r) in gains.items()) or "(current gains)"
    total = sum(s for _, _, s in seq)
    print(f"step test '{args.label}': {gains_text}, {len(seq)} steps, {total:.0f} s")

    steps, reason = [], "done"
    try:
        for name, (l, r) in gains.items():
            drive.set_tuning(name, l, r)
        time.sleep(0.5)
        period = 1.0 / COMMAND_HZ
        for left, right, secs in seq:
            steps.append({"t": time.time(), "left": left, "right": right})
            print(f"  {left:+.2f} {right:+.2f} m/s for {secs:g} s")
            end = time.time() + secs
            while time.time() < end:
                if not drive.command(left, right):
                    raise RuntimeError("command refused - manual control took over")
                if drive.latest.get("LM_stall_fault") or drive.latest.get("RM_stall_fault"):
                    raise RuntimeError("stall cutoff tripped")
                time.sleep(period)
    except (RuntimeError, KeyboardInterrupt, requests.RequestException) as e:
        reason = f"stopped: {e.__class__.__name__} {e}"
        print(reason)
    finally:
        for _ in range(3):
            try:
                drive.command(0.0, 0.0)
            except requests.RequestException:
                pass
        for name, (l, r) in original.items():
            drive.set_tuning(name, l, r)
        if original:
            print("gains restored: " + " ".join(f"{n}={l:g},{r:g}" for n, (l, r) in original.items()))
        drive.close()
    t_end = time.time()
    time.sleep(1.5)  # let drive's log catch up

    record = {
        "label": args.label, "gains": gains, "gains_text": gains_text, "reason": reason,
        "counts_per_metre": cfg["services"]["drive"]["counts_per_metre"],
        "steps": steps, "t_end": t_end, "rows": read_log_window(steps[0]["t"] - 1, t_end + 1),
    }
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    stem = OUT_DIR / f"{datetime.now():%y%m%d_%H%M%S}_{args.label}"
    stem.with_name(stem.name + ".json").write_text(json.dumps(record))
    report(record, stem)


def report(record, stem):
    if len(record["rows"]) < 20:
        print(f"only {len(record['rows'])} log rows in the window - nothing to analyse")
        return
    print(f"\n{record['label']}  {record['gains_text']}  ({record['reason']})")
    print_table(analyse(record))
    plot(record, stem.with_name(stem.name + ".png"))
    print(f"\nsaved {stem}.json and .png")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--label", default="test")
    ap.add_argument("--set", action="append", metavar="NAME=VALUE[,RIGHT]",
                    help="a gain to use for this run only (drive Tuning names: Kp Ki Kd Kf Ka Kb Db Mi Mj Id Am)")
    ap.add_argument("--no-back", action="store_true", help="skip the backwards straight")
    ap.add_argument("--no-turns", action="store_true", help="skip the turns in place")
    ap.add_argument("--dwell-scale", type=float, default=1.0, help="stretch each moving step's time")
    ap.add_argument("--analyse", type=Path, help="re-analyse a saved run's JSON instead of driving")
    args = ap.parse_args()
    if args.analyse:
        record = json.loads(args.analyse.read_text())
        report(record, args.analyse.with_suffix(""))
    else:
        run(args)


if __name__ == "__main__":
    main()
