#!/usr/bin/env python3
"""GripSense: grip on the forearm EMG -> nothing / loose / tight, one record per grasp.

    python grip_demo.py --sim                         # no board. Keys z / x / v = simulate none / loose / tight
    python grip_demo.py                               # the board in capture mode on USB (port auto-detected)
    python grip_demo.py --port /dev/cu.usbmodem1101
    python grip_demo.py --replay grip_data/recordings/session_XXXX.bin
    python grip_demo.py --headless ...                # console only (debugging); calibrates at start

Keys (plot window):  c calibrate   1-9 pick the object label   q quit

Writes to grip_data/:  calibration.json · grasps.jsonl (one line per grasp) · recordings/*.bin (raw stream,
live sessions only, so any session can be replayed exactly with --replay).
SAFETY: laptop on battery, charger unplugged, while the electrodes are on and USB is connected.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import os
import queue
import sys
import threading
import time
from collections import deque

import numpy as np

import grip_core as gc
from frames import EmgDecoder

OUT_DIR = "grip_data"
CAL_READY_S, CAL_COLLECT_S, CAL_SETTLE_S = 5.0, 5.0, 1.0
CAL_PHASES = [  # (name, big instruction, small hint)
    ("rest", "HOLD NOTHING", "relax your hand completely"),
    ("loose", "HOLD LOOSELY", "just enough not to drop it"),
    ("tight", "GRIP TIGHTLY", "firm, like opening a jar (not your max)"),
]
STATE_COLORS = {"none": "#8a8a8a", "loose": "#d98b1f", "tight": "#2b6cd4", "?": "#8a8a8a"}


# =========================================================================== sources
# Every source puts (first_sample_index, samples_mv, clipped) chunks on a queue from a thread.

class Source:
    def __init__(self) -> None:
        self.q: queue.Queue = queue.Queue()
        self.fs = gc.FS_DEFAULT
        self.error = ""
        self.stop_evt = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.health = {"clipped": 0, "adc_overflows": 0, "frames_dropped": 0, "crc_errors": 0}

    def start(self) -> "Source":
        self.thread.start()
        return self

    def stop(self) -> None:
        self.stop_evt.set()
        self.thread.join(timeout=1.0)

    def drain(self) -> list:
        out = []
        while True:
            try:
                out.append(self.q.get_nowait())
            except queue.Empty:
                return out

    def _run(self) -> None:
        raise NotImplementedError


def find_port() -> str:
    import serial.tools.list_ports
    ports = list(serial.tools.list_ports.comports())
    likely = [p for p in ports if p.vid in (0x303A, 0x10C4, 0x1A86, 0x0403)]
    if len(likely) == 1:
        return likely[0].device
    names = "\n  ".join(f"{p.device}  {p.description}" for p in ports) or "(none)"
    sys.exit(f"Couldn't pick a serial port; pass --port. Ports:\n  {names}")


class SerialSource(Source):
    def __init__(self, port: str, baud: int, save_path: str) -> None:
        super().__init__()
        self.port, self.baud, self.save_path = port, baud, save_path
        self.dec = EmgDecoder()
        self.bytes_in = 0

    def _run(self) -> None:
        import serial
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.05)
        except Exception as e:  # noqa: BLE001
            self.error = f"can't open {self.port}: {e}"
            return
        with ser, open(self.save_path, "wb") as out:
            ser.reset_input_buffer()
            while not self.stop_evt.is_set():
                try:
                    data = ser.read(4096)
                except Exception as e:  # noqa: BLE001
                    self.error = f"serial read failed: {e} (unplugged?)"
                    return
                if not data:
                    continue
                self.bytes_in += len(data)
                out.write(data)
                for first, vals, clipped in self.dec.feed(data):
                    self.q.put((first, vals, clipped))
                self.fs = self.dec.emg_hz
                self.health.update(adc_overflows=self.dec.adc_overflows,
                                   frames_dropped=self.dec.frames_dropped, crc_errors=self.dec.reader.crc_errors)


class ReplaySource(Source):
    """Plays a saved .bin session back in real time (speed x)."""

    def __init__(self, path: str, speed: float = 1.0) -> None:
        super().__init__()
        dec = EmgDecoder()
        with open(path, "rb") as f:
            self.chunks = dec.feed(f.read())
        if not self.chunks:
            sys.exit(f"No EMG frames in {path}")
        self.fs, self.speed = dec.emg_hz, speed

    def _run(self) -> None:
        t0, i0 = time.time(), self.chunks[0][0]
        for first, vals, clipped in self.chunks:
            if self.stop_evt.is_set():
                return
            due = t0 + (first - i0) / self.fs / self.speed
            delay = due - time.time()
            if delay > 0:
                time.sleep(delay)
            self.q.put((first, vals, clipped))
        self.error = "replay finished"


class SimSource(Source):
    """Fake forearm EMG: band-limited noise whose loudness follows the grip level.

    Levels (RMS at the ADC pin, roughly what the capstone recordings showed):
    rest 1.5 mV, loose 12 mV, tight 35 mV. Set the level with set_level() (keys z/x/v)
    or a script like "rest:7,loose:7,tight:7,rest:3,loose:3".
    """

    LEVELS = {"none": 1.5, "rest": 1.5, "loose": 12.0, "tight": 35.0}

    def __init__(self, script: str | None = None, seed: int = 0) -> None:
        super().__init__()
        self.rng = np.random.default_rng(seed)
        self.level = "none"
        self.amp = self.LEVELS["none"]
        self.index = 0
        self.script = []
        if script:
            for part in script.split(","):
                name, secs = part.split(":")
                self.script.append((name.strip(), float(secs)))

    def set_level(self, name: str) -> None:
        self.level = name

    def level_at(self, t: float) -> str:
        if not self.script:
            return self.level
        for name, secs in self.script:
            if t < secs:
                return name
            t -= secs
        return "none"

    def generate(self, n: int) -> np.ndarray:
        """n samples at 2 kHz, advancing the sim clock (also used directly by tests)."""
        from scipy.signal import lfilter
        steps = np.arange(n)
        times = (self.index + steps) / self.fs
        if self.script:
            target = np.array([self.LEVELS[self.level_at(t)] for t in times[::32]]).repeat(32)[:n]
        else:
            target = np.full(n, self.LEVELS[self.level])
        # ~150 ms ramp toward the target loudness (one-pole smoother), plus a slow 0.5 Hz wobble
        a = np.exp(-1 / (0.15 * self.fs))
        amps, zf = lfilter([1 - a], [1, -a], target, zi=[a * self.amp])
        self.amp = float(amps[-1])
        wobble = 1 + 0.08 * np.sin(2 * np.pi * 0.5 * (self.index + steps) / self.fs)
        noise = self.rng.standard_normal(n)
        hum = 0.4 * np.sin(2 * np.pi * 60 * (self.index + steps) / self.fs)
        x = 1650.0 + amps * wobble * noise + hum
        self.index += n
        return x

    def _run(self) -> None:
        block = 32  # same as the firmware: 16 ms per frame
        next_t = time.time()
        while not self.stop_evt.is_set():
            first = self.index
            self.q.put((first, self.generate(block), 0))
            next_t += block / self.fs
            delay = next_t - time.time()
            if delay > 0:
                time.sleep(delay)


# =========================================================================== engine

class Engine:
    """Chunks in -> envelope, calibration wizard, grip state, grasp records."""

    def __init__(self, fs: float, out_dir: str, objects: list[str], user: str,
                 session: str, fresh: bool = False, log=print) -> None:
        self.fs, self.out_dir, self.objects, self.user, self.session = fs, out_dir, objects, user, session
        self.log = log
        os.makedirs(out_dir, exist_ok=True)
        self.cal_path = os.path.join(out_dir, "calibration.json")
        self.rec_path = os.path.join(out_dir, "grasps.jsonl")
        self.filt = gc.EnvelopeFilter(fs)
        self.cal: gc.Calibration | None = None
        self.tracker: gc.GripTracker | None = None
        self.cal_problems: list[str] = []
        if not fresh and os.path.exists(self.cal_path):
            with open(self.cal_path) as f:
                self.set_calibration(gc.Calibration(**json.load(f)), save=False)
            self.log(f"Loaded calibration from {self.cal_path} (press c to redo)")
        self.object = objects[0] if objects else "object"
        self.next_index: int | None = None
        self.first_index: int | None = None
        self.missing = 0
        self.clipped = 0
        self.t_now = 0.0
        self.last_chunk_wall = 0.0
        # histories for plotting
        self.env_hist = deque(maxlen=gc.ENV_HZ * 30)          # (t, env, pct, state)
        self.raw_hist = deque(maxlen=int(fs / 4) * 10)         # (t, filtered mV) decimated x4
        self.grasps: list[dict] = []
        # calibration wizard
        self.wizard: dict | None = None
        self.cal_finished_wall = 0.0

    # ---------------- calibration
    def set_calibration(self, cal: gc.Calibration, save: bool = True) -> None:
        self.cal = cal
        self.tracker = gc.GripTracker(cal)
        self.cal_problems = cal.problems()
        if save:
            with open(self.cal_path, "w") as f:
                json.dump(cal.to_dict(), f, indent=2)

    def start_calibration(self) -> None:
        self.wizard = {"t0": self.t_now, "frames": {k[0]: [] for k in CAL_PHASES}}
        self.cal_finished_wall = 0.0
        self.log(f"Calibration started: rest, loose, tight ({CAL_READY_S:.0f} s countdown + "
                 f"{CAL_COLLECT_S:.0f} s hold each)")

    def wizard_status(self) -> dict | None:
        """Where the calibration is: stage 'ready' (countdown) or 'hold', with seconds left."""
        if not self.wizard:
            return None
        el = self.t_now - self.wizard["t0"]
        step = CAL_READY_S + CAL_COLLECT_S
        k = int(el // step)
        if k >= len(CAL_PHASES):
            return None
        within = el - k * step
        name, big, hint = CAL_PHASES[k]
        ready = within < CAL_READY_S
        return {"phase": name, "n": k + 1, "big": big, "hint": hint,
                "stage": "ready" if ready else "hold",
                "left": (CAL_READY_S - within) if ready else (step - within),
                "since": within if ready else within - CAL_READY_S,
                "text": (f"Get ready ({k + 1}/3): {big}, {hint}" if ready else f"HOLD ({k + 1}/3): {big}, {hint}")}

    def _wizard_frame(self, t: float, env: float) -> None:
        el = t - self.wizard["t0"]
        step = CAL_READY_S + CAL_COLLECT_S
        k = int(el // step)
        if k >= len(CAL_PHASES):
            self._finish_wizard()
            return
        if el - k * step >= CAL_READY_S + CAL_SETTLE_S:
            self.wizard["frames"][CAL_PHASES[k][0]].append(env)

    def _finish_wizard(self) -> None:
        frames, self.wizard = self.wizard["frames"], None
        self.cal_finished_wall = time.time()
        try:
            cal = gc.calibration_from(frames, created=dt.datetime.now().isoformat(timespec="seconds"))
        except ValueError as e:
            self.log(f"Calibration failed: {e}")
            return
        self.set_calibration(cal)
        self.log(f"Calibrated: rest {cal.rest_mv:.2f} mV · loose {cal.loose_mv:.2f} mV "
                 f"({cal.loose_pct:.0f}% of tight) · tight {cal.tight_mv:.2f} mV "
                 f"(tight/rest {cal.tight_mv / max(cal.rest_mv, 1e-9):.1f}x)")
        for p in self.cal_problems:
            self.log(f"  WARNING: {p}")

    # ---------------- streaming
    def feed(self, chunks: list) -> list[dict]:
        events = []
        for first, vals, clipped in chunks:
            self.clipped += clipped
            if self.first_index is None:
                self.first_index = first
                self.filt.reset(0.0)
            if self.next_index is not None and first != self.next_index:
                gap = first - self.next_index
                if gap > 0:
                    self.missing += gap
                if gap < 0 or gap > 0.2 * self.fs:   # board reset or a long gap: restart the filter
                    self.filt.reset((first - self.first_index) / self.fs)
            self.next_index = first + len(vals)
            self.last_chunk_wall = time.time()
            y, frames = self.filt.process(vals)
            t_first = (first - self.first_index) / self.fs
            for i in range(0, len(y), 4):
                self.raw_hist.append((t_first + i / self.fs, y[i]))
            for t, env, warm in frames:
                self.t_now = t
                if not warm:
                    continue
                if self.wizard:
                    self._wizard_frame(t, env)
                    self.env_hist.append((t, env, self.cal.pct(env) if self.cal else np.nan, "?"))
                    continue
                if not self.tracker:
                    self.env_hist.append((t, env, np.nan, "?"))
                    continue
                g = self.tracker.update(t, env)
                self.env_hist.append((t, env, self.tracker.pct, self.tracker.state))
                if g:
                    events.append(self._record(g))
            self.t_now = max(self.t_now, (self.next_index - self.first_index) / self.fs)
        return events

    def _record(self, g: gc.Grasp) -> dict:
        rec = {
            "ts": dt.datetime.now().isoformat(timespec="seconds"),
            "session": self.session, "user": self.user, "object": self.object,
            **g.to_dict(),
            "cal": {"rest_mv": round(self.cal.rest_mv, 3), "loose_mv": round(self.cal.loose_mv, 3),
                    "tight_mv": round(self.cal.tight_mv, 3)},
            "quality": {"missing_samples": self.missing, "clipped": self.clipped},
        }
        with open(self.rec_path, "a") as f:
            f.write(json.dumps(rec) + "\n")
        self.grasps.append(rec)
        self.log(f"Grasp #{len(self.grasps)}: {rec['object']:<10} {rec['grip'].upper():<5} "
                 f"{rec['duration_s']:.1f} s  hold {rec['hold_pct']:.0f}%  peak {rec['peak_pct']:.0f}%")
        return rec

    @property
    def state(self) -> str:
        if self.wizard or not self.tracker:
            return "?"
        return self.tracker.state

    def summary(self) -> str:
        if not self.grasps:
            return "No grasps recorded."
        by = {}
        for g in self.grasps:
            key = (g["object"], g["grip"])
            by[key] = by.get(key, 0) + 1
        parts = ", ".join(f"{o} {grip} x{n}" for (o, grip), n in sorted(by.items()))
        return f"{len(self.grasps)} grasps ({parts}) -> {self.rec_path}"


# =========================================================================== headless

def run_headless(src: Source, eng: Engine, seconds: float | None) -> None:
    eng.log("Headless: printing status every 0.5 s. Ctrl-C to stop.")
    if not eng.cal:
        eng.start_calibration()
    t_end = time.time() + seconds if seconds else None
    last_print, last_prompt = 0.0, None
    try:
        while not t_end or time.time() < t_end:
            eng.feed(src.drain())
            ws = eng.wizard_status()
            if ws and ws["text"] != last_prompt:
                last_prompt = ws["text"]
                eng.log(f">>> {ws['text']}  ({ws['left']:.0f} s)")
            if time.time() - last_print > 0.5 and eng.env_hist:
                last_print = time.time()
                t, env, pct, st = eng.env_hist[-1]
                pct_s = "" if np.isnan(pct) else f"{pct:6.0f}% of tight"
                print(f"  t={t:6.1f}s  env={env:7.2f} mV {pct_s}  state={st}")
            if src.error:
                eng.log(src.error)
                break
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    eng.log(eng.summary())


# =========================================================================== live plot

def run_plot(src: Source, eng: Engine, window_s: float = 15.0) -> None:
    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    for k in list(matplotlib.rcParams):          # free up keys we use (c, v, z, x...)
        if k.startswith("keymap.") and k not in ("keymap.quit", "keymap.fullscreen", "keymap.save"):
            matplotlib.rcParams[k] = []

    fig = plt.figure(figsize=(13, 8.5))
    fig.canvas.manager.set_window_title("GripSense")
    gs = fig.add_gridspec(2, 1, height_ratios=[1, 3], hspace=0.38, left=0.08, right=0.97, top=0.76, bottom=0.13)
    ax_raw = fig.add_subplot(gs[0])
    ax = fig.add_subplot(gs[1])
    (raw_line,) = ax_raw.plot([], [], lw=0.6, color="#555555")
    ax_raw.set_title("Forearm EMG, cleaned (20-450 Hz)", loc="left", fontsize=13, color="#444444")
    ax_raw.set_ylabel("mV", fontsize=12)
    ax_raw.tick_params(labelsize=11)
    (env_line,) = ax.plot([], [], lw=2.8, color="#111111")
    ax.set_xlabel("time (s)", fontsize=13)
    ax.tick_params(labelsize=12)
    bands = []

    # ---- always-on text (big)
    state_txt = fig.text(0.08, 0.89, "", fontsize=58, weight="bold", va="center")
    last_txt = fig.text(0.97, 0.89, "", fontsize=17, ha="right", va="center")
    prompt_txt = fig.text(0.5, 0.80, "", fontsize=18, ha="center", va="center", weight="bold", color="#b3261e")
    health_txt = fig.text(0.97, 0.02, "", fontsize=11, ha="right", color="#666666")
    keys = "c calibrate   q quit" + ("   z / x / v = sim nothing / loose / tight" if isinstance(src, SimSource) else "")
    fig.text(0.08, 0.02, keys, fontsize=12, color="#666666")

    # ---- calibration overlay: full-window color + huge countdown, drawn on top of everything
    overlay = fig.add_axes([0, 0, 1, 1], zorder=50)
    overlay.set_axis_off()
    overlay_bg = overlay.add_patch(matplotlib.patches.Rectangle((0, 0), 1, 1, transform=overlay.transAxes,
                                                                color="white", alpha=0.0, lw=0))
    ov_step = overlay.text(0.5, 0.86, "", fontsize=24, ha="center", va="center", color="white", weight="bold")
    ov_big = overlay.text(0.5, 0.70, "", fontsize=64, ha="center", va="center", color="white", weight="bold")
    ov_hint = overlay.text(0.5, 0.58, "", fontsize=24, ha="center", va="center", color="white")
    ov_count = overlay.text(0.5, 0.30, "", fontsize=170, ha="center", va="center", color="white", weight="bold")
    overlay.set_visible(False)
    RED, GREEN = "#c62828", "#2e7d32"
    FLASH_S = 0.4      # bright flash at each switch, then a steady (slightly see-through) color

    def show_overlay(ws: dict | None) -> None:
        if ws:
            holding = ws["stage"] == "hold"
            flash = ws["since"] < FLASH_S
            overlay_bg.set_color(GREEN if holding else RED)
            overlay_bg.set_alpha(1.0 if flash else 0.88)
            ov_step.set_text(f"CALIBRATION  {ws['n']} / 3   ·   " + ("HOLD NOW" if holding else "GET READY"))
            ov_big.set_text(ws["big"])
            ov_hint.set_text(ws["hint"])
            ov_count.set_text(f"{max(1, math.ceil(ws['left'] - 1e-6))}")
            overlay.set_visible(True)
            return
        done_for = time.time() - eng.cal_finished_wall
        if eng.cal_finished_wall and done_for < 3.0:          # end-of-calibration result card
            ok = eng.cal is not None
            overlay_bg.set_color(GREEN if ok else RED)
            overlay_bg.set_alpha(0.92)
            ov_step.set_text("CALIBRATION DONE")
            ov_big.set_text("READY" if ok else "TRY AGAIN")
            ov_hint.set_text("" if ok else "calibration failed: press c")
            ov_count.set_text("")
            overlay.set_visible(True)
            return
        overlay.set_visible(False)

    def draw_bands():
        for b in bands:
            b.remove()
        bands.clear()
        if eng.cal:
            c = eng.cal
            bands.append(ax.axhspan(-50, c.grip_on, color="#eeeeee", lw=0))
            bands.append(ax.axhspan(c.grip_on, c.tight_on, color="#fbe7c9", lw=0))
            bands.append(ax.axhspan(c.tight_on, 1000, color="#d6e4fb", lw=0))
            ax.set_ylabel("grip, % of your tight grip", fontsize=13)
        else:
            ax.set_ylabel("envelope (mV), not calibrated", fontsize=13)

    draw_bands()
    cal_seen = [eng.cal]

    def on_key(event):
        k = event.key or ""
        if k == "c":
            eng.start_calibration()
        elif isinstance(src, SimSource) and k in ("z", "x", "v"):
            src.set_level({"z": "none", "x": "loose", "v": "tight"}[k])

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        events = eng.feed(src.drain())
        if eng.cal is not cal_seen[0]:
            cal_seen[0] = eng.cal
            draw_bands()
        for e in events:
            ax.axvspan(e["start_s"], e["end_s"], ymin=0, ymax=0.04, color=STATE_COLORS[e["grip"]], lw=0)
        now = eng.t_now
        x0 = now - window_s
        if eng.raw_hist:
            r = np.asarray(eng.raw_hist)
            m = r[:, 0] >= now - 5
            raw_line.set_data(r[m, 0], r[m, 1])
            ax_raw.set_xlim(now - 5, now + 0.05)
            lim = max(5.0, float(np.percentile(np.abs(r[m, 1]), 99.5)) * 1.2) if m.any() else 5.0
            ax_raw.set_ylim(-lim, lim)
        if eng.env_hist:
            h = np.asarray([(t, env, pct) for t, env, pct, _ in eng.env_hist], dtype=float)
            m = h[:, 0] >= x0
            calibrated = eng.cal is not None and not eng.wizard
            yv = h[m, 2] if calibrated else h[m, 1]
            env_line.set_data(h[m, 0], yv)
            ax.set_xlim(x0, now + 0.05)
            if calibrated:
                ax.set_ylim(-10, max(130.0, float(np.nanmax(yv)) + 10 if len(yv) else 130.0))
            elif len(yv):
                ax.set_ylim(0, max(5.0, float(np.nanmax(yv)) * 1.15))
        st = eng.state
        if eng.wizard:
            state_txt.set_text("CALIBRATING")
        elif not eng.cal:
            state_txt.set_text("NOT CALIBRATED")
        else:
            state_txt.set_text({"none": "NOTHING", "loose": "LOOSE", "tight": "TIGHT"}[st])
        state_txt.set_color(STATE_COLORS[st])
        if eng.grasps:
            g = eng.grasps[-1]
            last_txt.set_text(f"last grasp #{len(eng.grasps)}:  {g['grip'].upper()}  ·  {g['duration_s']:.1f} s\n"
                              f"hold {g['hold_pct']:.0f}%  ·  peak {g['peak_pct']:.0f}%")
        show_overlay(eng.wizard_status())
        if src.error:
            prompt_txt.set_text(src.error)
        elif eng.last_chunk_wall and time.time() - eng.last_chunk_wall > 2:
            prompt_txt.set_text("No EMG data for 2 s: is the board plugged in and flashed with CAPTURE_MODE 1?")
        elif not eng.last_chunk_wall and time.time() - started > 3:
            prompt_txt.set_text("No EMG frames yet: is the board flashed with CAPTURE_MODE 1? Right port?")
        elif not eng.cal and not eng.wizard:
            prompt_txt.set_text("Press c to calibrate (nothing, loose, tight)")
        else:
            prompt_txt.set_text("")
        env = eng.env_hist[-1][1] if eng.env_hist else float("nan")
        hh = src.health
        health_txt.set_text(f"envelope {env:5.2f} mV  ·  {eng.fs:.0f} Hz  ·  missing {eng.missing}  ·  "
                            f"clipped {eng.clipped}  ·  adc overflows {hh['adc_overflows']}  ·  "
                            f"dropped {hh['frames_dropped']}  ·  crc {hh['crc_errors']}")
        return []

    started = time.time()
    anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)  # noqa: F841 (keep a reference)
    plt.show()
    eng.log(eng.summary())


# =========================================================================== main

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src_g = ap.add_mutually_exclusive_group()
    src_g.add_argument("--sim", action="store_true", help="simulated EMG, no board")
    src_g.add_argument("--replay", metavar="BIN", help="replay a saved session .bin")
    ap.add_argument("--port", help="serial port (default: auto-detect)")
    ap.add_argument("--baud", type=int, default=921600, help="ignored on native USB")
    ap.add_argument("--objects", default="chips,bottle,sponge,phone", help="comma-separated labels for keys 1-9")
    ap.add_argument("--user", default="adi")
    ap.add_argument("--out", default=OUT_DIR)
    ap.add_argument("--fresh", action="store_true", help="ignore the saved calibration")
    ap.add_argument("--headless", action="store_true", help="console only; calibrates at start if needed")
    ap.add_argument("--seconds", type=float, help="headless: stop after this long")
    ap.add_argument("--sim-script", help='e.g. "rest:7,loose:7,tight:7,rest:3,loose:3,rest:3"')
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed")
    a = ap.parse_args()

    session = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    if a.sim and a.out == OUT_DIR:
        a.out = OUT_DIR + "_sim"          # keep fake calibrations away from the real one
    if a.sim:
        src = SimSource(a.sim_script)
    elif a.replay:
        src = ReplaySource(a.replay, a.speed)
    else:
        rec_dir = os.path.join(a.out, "recordings")
        os.makedirs(rec_dir, exist_ok=True)
        port = a.port or find_port()
        save = os.path.join(rec_dir, f"session_{session}.bin")
        print(f"Reading {port}; saving the raw stream to {save}")
        print("SAFETY: laptop on battery, charger unplugged.")
        src = SerialSource(port, a.baud, save)
    eng = Engine(src.fs, a.out, [o.strip() for o in a.objects.split(",") if o.strip()], a.user, session,
                 fresh=a.fresh)
    src.start()
    try:
        if a.headless:
            run_headless(src, eng, a.seconds)
        else:
            run_plot(src, eng)
    finally:
        src.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
