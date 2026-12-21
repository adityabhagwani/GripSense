"""python -m pytest -q   (the real-data test runs only if the capstone repo is next to this folder
or GRIP_REAL_DATA points at emg-sensor-testing/data)"""
import gzip
import json
import os
import struct

import numpy as np
import pytest
from scipy import signal

import grip_core as gc
from frames import EMG, STATUS, EmgDecoder, frame
from grip_demo import CAL_COLLECT_S, CAL_READY_S, Engine, SimSource

FS = 2000


def run_env(x, fs=FS):
    f = gc.EnvelopeFilter(fs)
    out = []
    for i in range(0, len(x), 32):
        out += f.process(x[i:i + 32])[1]
    return np.array([(t, e) for t, e, w in out if w])


def sim(script, seed=0):
    s = SimSource(script, seed=seed)
    total = sum(float(p.split(":")[1]) for p in script.split(","))
    return s.generate(int(total * FS))


# ------------------------------------------------------------------ parser

def emg_frame(first, vals_mv, per_mv=10, clipped=0):
    v = np.round(np.asarray(vals_mv) * per_mv).astype("<u2")
    return frame(EMG, struct.pack("<IBB", first, len(v), clipped) + v.tobytes())


def status_frame(emg_hz=2000, per_mv=10):
    return frame(STATUS, struct.pack("<BHHHHIIII", 2, emg_hz, 8000, 50, per_mv, 0, 0, 0, 0))


def test_parser_round_trip_in_random_chunks():
    rng = np.random.default_rng(1)
    x = 1650 + rng.normal(0, 5, 32 * 50)
    stream = status_frame() + b"".join(emg_frame(i * 32, x[i * 32:(i + 1) * 32]) for i in range(50))
    stream += frame(0x03, b"\x00" * 21)            # an IMU frame: must be ignored
    dec, got = EmgDecoder(), []
    pos = 0
    while pos < len(stream):
        n = int(rng.integers(1, 300))
        got += dec.feed(stream[pos:pos + n])
        pos += n
    assert dec.got_status and dec.reader.crc_errors == 0
    assert [g[0] for g in got] == [i * 32 for i in range(50)]
    np.testing.assert_allclose(np.concatenate([g[1] for g in got]), np.round(x * 10) / 10, atol=1e-9)


def test_parser_resyncs_after_corruption():
    good = emg_frame(0, [1650.0] * 32)
    bad = bytearray(emg_frame(32, [1650.0] * 32))
    bad[10] ^= 0xFF
    dec = EmgDecoder()
    got = dec.feed(good + bytes(bad) + emg_frame(64, [1650.0] * 32))
    assert [g[0] for g in got] == [0, 64]
    assert dec.reader.crc_errors >= 1


# ------------------------------------------------------------------ envelope

def test_envelope_tracks_loudness_and_drops_offset_and_hum():
    x = sim("rest:3,loose:3,tight:3")
    e = run_env(x)
    lvl = {k: np.median(e[(e[:, 0] > a + 1) & (e[:, 0] < a + 3), 1]) for k, a in
           (("rest", 0), ("loose", 3), ("tight", 6))}
    assert lvl["rest"] < lvl["loose"] < lvl["tight"]
    # band-pass of white noise keeps ~sqrt(430/1000) of the RMS
    assert 0.5 < lvl["tight"] / 35 / np.sqrt(430 / 1000) < 1.4
    assert lvl["rest"] < 2.5          # the 1650 mV offset and 60 Hz hum are gone


def test_envelope_streaming_matches_one_shot():
    x = sim("rest:1,tight:1")
    one = gc.EnvelopeFilter(FS).process(x)[1]
    f, many = gc.EnvelopeFilter(FS), []
    i = 0
    rng = np.random.default_rng(3)
    while i < len(x):
        n = int(rng.integers(1, 500))
        many += f.process(x[i:i + n])[1]
        i += n
    np.testing.assert_allclose([e for _, e, _ in one], [e for _, e, _ in many], rtol=1e-9)


# ------------------------------------------------------------------ calibration + tracker

def calibrate_on(x):
    e = run_env(x)
    pick = lambda a: list(e[(e[:, 0] > a + 1) & (e[:, 0] < a + 4), 1])  # noqa: E731
    return gc.calibration_from({"rest": pick(0), "loose": pick(4), "tight": pick(8)})


def test_calibration_levels_and_no_warnings():
    cal = calibrate_on(sim("rest:4,loose:4,tight:4"))
    assert cal.rest_mv < cal.loose_mv < cal.tight_mv
    assert 15 < cal.loose_pct < 50
    assert cal.problems() == []


def test_calibration_warns_on_weak_signal():
    assert any("weak" in p for p in gc.Calibration(1.0, 1.8, 2.5).problems())
    assert any("order" in p for p in gc.Calibration(1.0, 3.0, 2.0).problems())


def track(cal, x):
    tr = gc.GripTracker(cal)
    events, states = [], []
    for t, env in run_env(x):
        g = tr.update(t, env)
        states.append((t, tr.state))
        if g:
            events.append(g)
    return events, states


def test_grasps_loose_tight_and_blip_ignored():
    cal = calibrate_on(sim("rest:4,loose:4,tight:4"))
    x = sim("rest:2,loose:3,rest:2,tight:3,rest:2,tight:0.1,rest:2", seed=5)
    events, _ = track(cal, x)
    assert [g.grip for g in events] == ["loose", "tight"]
    assert abs(events[0].start_s - 2.0) < 0.4 and abs(events[0].duration_s - 3.0) < 0.5
    assert abs(events[1].start_s - 7.0) < 0.4 and abs(events[1].duration_s - 3.0) < 0.5


def test_no_flicker_on_a_steady_hold():
    cal = calibrate_on(sim("rest:4,loose:4,tight:4"))
    _, states = track(cal, sim("rest:2,loose:8,rest:2", seed=9))
    changes = sum(1 for a, b in zip(states, states[1:]) if a[1] != b[1])
    assert changes == 2


# ------------------------------------------------------------------ engine end to end

def test_engine_calibrates_then_records(tmp_path):
    step = CAL_READY_S + CAL_COLLECT_S
    script = f"rest:{step},loose:{step},tight:{step},rest:2,loose:3,rest:2,tight:3,rest:2"
    src = SimSource(script, seed=2)
    eng = Engine(FS, str(tmp_path), ["chips", "bottle"], "test", "s1", log=lambda *_: None)
    eng.feed([(0, src.generate(32), 0)])
    eng.start_calibration()
    i = 32
    total = int(sum(float(p.split(":")[1]) for p in script.split(",")) * FS)
    while i < total:
        if i == 32 + int((3 * step + 1) * FS) // 32 * 32:
            eng.object = "bottle"
        eng.feed([(i, src.generate(32), 0)])
        i += 32
    assert eng.cal is not None and eng.cal_problems == []
    lines = [json.loads(l) for l in open(tmp_path / "grasps.jsonl")]
    assert [l["grip"] for l in lines] == ["loose", "tight"]
    assert all(l["object"] == "bottle" for l in lines)
    assert json.load(open(tmp_path / "calibration.json"))["tight_mv"] > 0


def test_engine_handles_gap_and_board_reset(tmp_path):
    eng = Engine(FS, str(tmp_path), ["x"], "t", "s", log=lambda *_: None)
    s = SimSource("rest:10")
    eng.feed([(0, s.generate(3200), 0)])
    eng.feed([(3200 + 64, s.generate(320), 0)])        # 64 lost samples
    assert eng.missing == 64
    eng.feed([(0, s.generate(3200), 0)])               # board rebooted: index starts over
    assert eng.env_hist                                 # still producing frames, no crash


# ------------------------------------------------------------------ real capstone recording

def real_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    for d in (os.environ.get("GRIP_REAL_DATA"),
              os.path.join(here, "..", "cap_embedded", "emg-sensor-testing", "data"),
              os.path.join(here, "..", "embedded", "emg-sensor-testing", "data")):
        if d and os.path.exists(os.path.join(d, "A_squeeze.csv.gz")):
            return d
    return None


@pytest.mark.skipif(real_dir() is None, reason="capstone EMG recordings not found")
def test_real_recording_finds_the_three_squeezes():
    """Person A, biceps, MyoWare RAW at 10 kHz. Squeezes at 5.5-10.2, 35.7-40.5, 65.6-69.6 s
    (from the team's analyze.py report). Same chain as the forearm demo."""
    with gzip.open(os.path.join(real_dir(), "A_squeeze.csv.gz"), "rt") as f:
        raw = np.loadtxt(f, delimiter=",", skiprows=1, usecols=0)
    mv = signal.decimate(raw * 3300 / 4095, 5, ftype="fir")      # counts -> mV, 10 kHz -> 2 kHz
    e = run_env(mv)
    rest = list(e[(e[:, 0] > 20) & (e[:, 0] < 30), 1])
    tight = list(e[(e[:, 0] > 6.5) & (e[:, 0] < 9.5), 1])
    r, t = np.median(rest), np.median(tight)
    cal = gc.Calibration(r, r + 0.3 * (t - r), t)                 # no loose hold in this recording
    assert t / r > 10
    events, _ = track(cal, mv)
    starts = [g.start_s for g in events if g.duration_s > 2]
    assert len(starts) == 3
    for s, want in zip(starts, (5.5, 35.7, 65.6)):
        assert abs(s - want) < 1.0
