# GripSense

Live grip sensing from one forearm EMG channel: **nothing / loose / tight**, plus one structured record per grasp.

A MyoWare 2.0 sits on the forearm's finger flexors and streams raw EMG at 2 kHz from an ESP32-S3. The
laptop turns that into a grip level calibrated to the wearer and logs every grasp, with nothing worn on the hand.

![GripSense live view (simulated data)](screenshot_sim.png)

## How it works

Squeezing recruits more motor units in the forearm flexors and fires them faster. Surface EMG picks this up as
noise-like activity in the 20–450 Hz band, and its loudness rises with grip effort. GripSense tracks that loudness.

```
raw EMG, 2 kHz
  → band-pass 20–450 Hz + 60 Hz notch    keep the muscle signal, drop motion drift and mains hum
  → RMS over 150 ms, 50 frames/s         the envelope: how loud the muscle is
  → % of your tight grip                 0 % = rest, 100 % = your calibrated tight grip
  → nothing / loose / tight              thresholds halfway between calibrated levels, with
                                         hysteresis and a 150 ms debounce
  → one record per grasp                 start, duration, hold %, peak %, loose or tight
```

**Calibration** takes about 30 seconds. Three rounds (hold nothing, hold an object loosely, grip it tightly),
each a 5 s countdown on a red screen and then a 5 s hold on a green screen. The median envelope of each hold
sets that level.

## Quick start

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python -m pytest -q

python grip_demo.py --sim          # no hardware: press c to calibrate, then z / x / v = nothing / loose / tight
python grip_demo.py                # live from the board (port auto-detected, or --port /dev/cu.usbmodemXXXX)
python grip_demo.py --replay grip_data/recordings/session_XXXX.bin   # replay a saved live session
python grip_demo.py --headless     # console only
```

Keys in the window: **c** calibrate, **q** quit.

Each run writes to `grip_data/` (simulator runs to `grip_data_sim/`):

| File | Contents |
|---|---|
| `calibration.json` | rest, loose and tight envelope levels (mV), reused until you recalibrate |
| `grasps.jsonl` | one line per grasp |
| `recordings/session_*.bin` | the raw stream of every live session, for exact replay |

An example grasp record:

```json
{"ts": "2026-12-21T09:41:12", "session": "20261221-093621", "user": "adi", "object": "bottle",
 "start_s": 23.24, "end_s": 26.32, "duration_s": 3.08, "hold_pct": 31.0, "peak_pct": 38.6,
 "grip": "loose", "tight_share": 0.0,
 "cal": {"rest_mv": 0.98, "loose_mv": 7.752, "tight_mv": 22.673},
 "quality": {"missing_samples": 0, "clipped": 0}}
```

## Hardware

- ESP32-S3 (Seeed XIAO) sampling the MyoWare 2.0 **RAW** output, decimated to 2 kHz on the board.
- The board streams framed binary over USB: `A5 5A | type | length | payload | CRC-16`, with EMG frames of
  32 samples and a status frame once a second. `frames.py` documents the format and ignores other frame types.
- Electrodes: the two sensor snaps on the flexor bulge about a third of the way from elbow to wrist, along the
  forearm; the reference on bone (the back of the elbow or the wrist).
- Run the laptop on battery while the electrodes are on.

## Limitations

- **A force proxy, not force.** The output is % of the wearer's calibrated tight grip, not newtons. There is no
  load-cell ground truth yet.
- **Calibrated per person and per session.** Electrode placement, skin contact and fatigue all change the levels.
- **Fatigue drifts it upward.** A tiring muscle needs more activity for the same force.
- **One channel.** Wrist flexion also uses forearm flexors; telling it apart from grip needs more channels.
- **A hand is not a gripper.** The data gives grip-force labels and grasp timing, not robot actions.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| "No EMG frames yet" | Wrong port, or the board isn't streaming the capture format |
| High or wavy envelope at rest | Charger plugged in (mains hum), poor electrode contact, or reference on muscle |
| Squeezing barely changes anything | Electrodes off the flexor bulge: move them about 2 cm |
| Flickers between LOOSE and TIGHT | Loose and tight were too close during calibration: recalibrate with a clearer difference |
| Arm movement triggers grasps | Cable tugging the electrodes: tape it down |
| `clipped` count rising | The ADC is saturating |

Calibration warnings (weak signal, levels too close) print in the terminal.

## Files

| File | Purpose |
|---|---|
| `grip_core.py` | The signal chain: filter, envelope, calibration, grip state and grasp records (no I/O) |
| `grip_demo.py` | Data sources (board, replay, simulator), calibration screens, live window, record logging |
| `frames.py` | Parser for the board's capture stream |
| `test_grip.py` | Tests for the parser, envelope, calibration, tracker and end-to-end engine |
