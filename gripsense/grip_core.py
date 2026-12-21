"""GripSense core: pure signal-to-meaning code, no I/O.

    raw EMG (mV, 2 kHz)
      -> band-pass 20-450 Hz + 60 Hz notch      (keep the muscle "fizz", drop drift and hum)
      -> RMS over 150 ms, 50 frames/s            (the envelope: how loud the fizz is)
      -> % of your tight grip                    (0% = rest, 100% = your calibrated tight grip)
      -> none / loose / tight                    (thresholds halfway between calibrated levels,
                                                  with hysteresis and a 150 ms debounce)
      -> one record per grasp                    (start, duration, hold %, peak %, loose/tight)
"""
from __future__ import annotations

import math
import statistics
from collections import deque
from dataclasses import asdict, dataclass

import numpy as np
from scipy import signal

FS_DEFAULT = 2000          # capture mode sends EMG at 2 kHz
ENV_HZ = 50                # envelope frames per second
RMS_WINDOW_S = 0.15        # envelope smoothing window
BAND_HZ = (20.0, 450.0)    # surface EMG lives here; below is motion drift, above is mostly noise
MAINS_HZ = 60.0            # US mains hum
WARMUP_S = 0.5             # filter settling after (re)start; frames flagged, not used

STATES = ("none", "loose", "tight")


# --------------------------------------------------------------------------- envelope

class EnvelopeFilter:
    """Streaming: raw mV samples in, (time, envelope mV) frames out at ENV_HZ."""

    def __init__(self, fs: float = FS_DEFAULT, env_hz: int = ENV_HZ,
                 window_s: float = RMS_WINDOW_S, mains_hz: float | None = MAINS_HZ):
        self.fs = float(fs)
        self.hop = max(1, int(round(fs / env_hz)))
        self.win = max(self.hop, int(round(fs * window_s)))
        hi = min(BAND_HZ[1], 0.45 * fs)
        sections = [signal.butter(4, [BAND_HZ[0], hi], btype="bandpass", fs=fs, output="sos")]
        if mains_hz and mains_hz < fs / 2:
            b, a = signal.iirnotch(mains_hz, 30.0, fs=fs)
            sections.append(signal.tf2sos(b, a))
        self.sos = np.vstack(sections)
        self.zi = None
        self.buf = np.zeros(0)   # last `win` squared filtered samples
        self.count = 0           # samples processed since (re)start
        self.t0 = 0.0            # board time (s) of the first sample after (re)start

    def reset(self, t0: float = 0.0) -> None:
        self.zi = None
        self.buf = np.zeros(0)
        self.count = 0
        self.t0 = t0

    @property
    def warm(self) -> bool:
        return self.count >= WARMUP_S * self.fs

    def process(self, x) -> tuple[np.ndarray, list[tuple[float, float, bool]]]:
        """Returns (filtered samples, [(t, env_mv, warm), ...])."""
        x = np.asarray(x, dtype=float)
        if x.size == 0:
            return x, []
        if self.zi is None:
            # start the filter as if the signal had always been at its first value,
            # so the MyoWare's ~1.65 V offset doesn't cause a big start-up ring
            self.zi = signal.sosfilt_zi(self.sos) * x[0]
        y, self.zi = signal.sosfilt(self.sos, x, zi=self.zi)
        sq = np.concatenate([self.buf, y * y])
        old = len(self.buf)
        start, total = self.count, self.count + len(y)
        frames = []
        end = (start // self.hop + 1) * self.hop
        while end <= total:
            i = old + (end - start)
            seg = sq[max(0, i - self.win):i]
            env = math.sqrt(float(seg.mean())) if len(seg) else 0.0
            frames.append((self.t0 + end / self.fs, env, end >= WARMUP_S * self.fs))
            end += self.hop
        self.count = total
        self.buf = sq[-self.win:]
        return y, frames


# --------------------------------------------------------------------------- calibration

@dataclass
class Calibration:
    rest_mv: float
    loose_mv: float
    tight_mv: float
    created: str = ""

    def pct(self, env_mv: float) -> float:
        """Envelope as % of the calibrated tight grip (rest = 0 %)."""
        span = self.tight_mv - self.rest_mv
        return 100.0 * (env_mv - self.rest_mv) / span if span > 0 else 0.0

    @property
    def loose_pct(self) -> float:
        return self.pct(self.loose_mv)

    # Thresholds sit halfway between the calibrated levels; going back down needs a
    # bit more (hysteresis) so a level right on a line doesn't flicker.
    @property
    def grip_on(self) -> float:          # none -> gripping
        return 0.5 * self.loose_pct

    @property
    def grip_off(self) -> float:         # gripping -> none
        return 0.35 * self.loose_pct

    @property
    def tight_on(self) -> float:         # loose -> tight
        return self.loose_pct + 0.5 * (100.0 - self.loose_pct)

    @property
    def tight_off(self) -> float:        # tight -> loose
        return self.loose_pct + 0.35 * (100.0 - self.loose_pct)

    def classify(self, pct: float) -> str:
        """Plain classification (no hysteresis), used for a grasp's hold level."""
        if pct < self.grip_on:
            return "none"
        return "tight" if pct >= self.tight_on else "loose"

    def problems(self) -> list[str]:
        """Things that make the demo unreliable; empty list = good to go."""
        out = []
        if not (self.rest_mv < self.loose_mv < self.tight_mv):
            out.append("levels not in order (rest < loose < tight): recalibrate, "
                       "and make the tight grip clearly firmer than the loose one")
            return out
        ratio = self.tight_mv / self.rest_mv if self.rest_mv > 0 else float("inf")
        if ratio < 4:
            out.append(f"weak signal: tight is only {ratio:.1f}x rest. Check the electrodes sit on the "
                       "flexor bulge and have good skin contact")
        if self.loose_pct < 12:
            out.append(f"loose is only {self.loose_pct:.0f}% of the way to tight, too close to rest. "
                       "Hold a little firmer for 'loose'")
        if self.loose_pct > 70:
            out.append(f"loose is {self.loose_pct:.0f}% of tight, too close. Relax the loose grip or "
                       "squeeze firmer for 'tight'")
        return out

    def to_dict(self) -> dict:
        return asdict(self)


def calibration_from(frames: dict[str, list[float]], created: str = "") -> Calibration:
    """Median envelope per phase ('rest', 'loose', 'tight')."""
    missing = [k for k in ("rest", "loose", "tight") if not frames.get(k)]
    if missing:
        raise ValueError(f"no envelope frames for: {', '.join(missing)}")
    med = {k: float(statistics.median(frames[k])) for k in ("rest", "loose", "tight")}
    return Calibration(med["rest"], med["loose"], med["tight"], created)


# --------------------------------------------------------------------------- grip state + grasps

@dataclass
class Grasp:
    """One grasp: from leaving 'none' to coming back to it."""
    start_s: float
    end_s: float
    duration_s: float
    hold_pct: float        # median % over the middle 60 % of the grasp
    peak_pct: float
    grip: str              # 'loose' or 'tight', from hold_pct
    tight_share: float     # fraction of the grasp spent in 'tight'

    def to_dict(self) -> dict:
        d = asdict(self)
        for k in ("start_s", "end_s", "duration_s", "hold_pct", "peak_pct", "tight_share"):
            d[k] = round(d[k], 3 if k.endswith("_s") else 1)
        return d


class GripTracker:
    """Envelope frames in -> committed state (none/loose/tight) and finished grasps out."""

    def __init__(self, cal: Calibration, frame_hz: int = ENV_HZ, debounce_s: float = 0.15,
                 smooth_frames: int = 5, min_grasp_s: float = 0.5):
        self.cal = cal
        self.debounce = max(1, int(round(debounce_s * frame_hz)))
        self.recent = deque(maxlen=smooth_frames)
        self.min_grasp_s = min_grasp_s
        self.state = "none"
        self.candidate = "none"
        self.cand_frames = 0
        self.cand_t = 0.0        # when the candidate state first appeared (transitions are backdated to it)
        self.pct = 0.0
        self._open: dict | None = None

    def _target(self, pct: float) -> str:
        c, s = self.cal, self.state
        if s == "none":
            if pct <= c.grip_on:
                return "none"
            return "tight" if pct >= c.tight_on else "loose"
        if s == "loose":
            if pct < c.grip_off:
                return "none"
            return "tight" if pct >= c.tight_on else "loose"
        # tight
        if pct < c.grip_off:
            return "none"
        return "loose" if pct < c.tight_off else "tight"

    def update(self, t: float, env_mv: float) -> Grasp | None:
        self.recent.append(self.cal.pct(env_mv))
        self.pct = float(np.median(self.recent))   # median of ~100 ms: kills single-frame spikes
        target = self._target(self.pct)
        if target == self.state:
            self.candidate, self.cand_frames = self.state, 0
        elif target == self.candidate:
            self.cand_frames += 1
        else:
            self.candidate, self.cand_frames, self.cand_t = target, 1, t
        done = None
        if self.candidate != self.state and self.cand_frames >= self.debounce:
            prev, self.state = self.state, self.candidate
            self.cand_frames = 0
            if prev == "none":
                self._open = {"start": self.cand_t, "pcts": [], "states": []}
            elif self.state == "none":
                done = self._close(self.cand_t)
        if self._open is not None and self.state != "none":
            self._open["pcts"].append(self.pct)
            self._open["states"].append(self.state)
        return done

    def _close(self, t_end: float) -> Grasp | None:
        g, self._open = self._open, None
        if not g or not g["pcts"]:
            return None
        dur = t_end - g["start"]
        if dur < self.min_grasp_s:
            return None
        p = np.asarray(g["pcts"])
        lo, hi = int(0.2 * len(p)), max(int(0.8 * len(p)), int(0.2 * len(p)) + 1)
        hold = float(np.median(p[lo:hi]))
        tight_share = sum(s == "tight" for s in g["states"]) / len(g["states"])
        grip = "tight" if hold >= self.cal.tight_on else "loose"
        return Grasp(g["start"], t_end, dur, hold, float(p.max()), grip, tight_share)

    @property
    def in_grasp(self) -> bool:
        return self._open is not None
