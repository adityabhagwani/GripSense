# GripSense: is there grip in the forearm EMG?

One MyoWare 2.0 on the forearm flexors → **nothing / loose / tight**, live, plus one JSON record per grasp.
Uses the capstone board as-is, in **capture mode** (raw EMG at 2 kHz over USB). No IMU, no new firmware.

```
raw EMG (2 kHz) → band-pass 20–450 Hz + 60 Hz notch → RMS over 150 ms (envelope)
  → % of your tight grip (rest = 0 %, tight = 100 %) → none / loose / tight → grasp record
```

![sim run](screenshot_sim.png)

## Morning checklist (in order; each step has a "done when")

**1. Laptop check, no board.**
```bash
cd gripsense
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python -m pytest -q                       # 10 pass (+1 real-data test if the capstone repo sits next to this folder)
python grip_demo.py --sim                 # press c; when the screen turns GREEN press z / x / v to match the instruction
```
Done when: the window shows NOTHING / LOOSE / TIGHT as you press z / x / v, and grasps print in the terminal.
(Sim runs save to `grip_data_sim/`, so a fake calibration never gets used with the real board.)

**2. Flash capture mode** (skip if the board already has it: the team's `tools/record.py` uses the same mode).
Arduino IDE: open `embedded/firmware/fatigue_sensor/fatigue_sensor.ino`, set `#define CAPTURE_MODE 1`, board
**XIAO_ESP32S3**, **PSRAM = OPI PSRAM**, upload. Or:
```bash
arduino-cli compile --upload -p /dev/cu.usbmodemXXXX --fqbn esp32:esp32:XIAO_ESP32S3:PSRAM=opi \
  --build-property "compiler.cpp.extra_flags=-DCAPTURE_MODE=1" firmware/fatigue_sensor
```
(Run that from the `embedded` repo. RAW is read on GPIO 1 = XIAO A0. On the old dev kit with RAW on GPIO 4, use `extra_flags=-DCAPTURE_MODE=1 -DEMG_PIN=4`.)

**3. Electrodes on the forearm** (fresh gel electrodes).
- Palm up, make a fist, press on the inner forearm: the bulge that hardens about **a third of the way from
  elbow to wrist** is the finger flexors.
- MyoWare's two board snaps go **on that bulge, in a line along the forearm**: middle snap on the thickest
  part, end snap toward the wrist.
- **Reference** electrode (the cable): a **bony spot away from the muscle**: the back of the elbow, or the
  bony knob on the back of the wrist (pinky side).
- Tape the cable so it can't tug. **Laptop on battery, charger unplugged.**

**4. Signal check (not calibrated yet).**
```bash
python grip_demo.py            # auto-finds the port; or --port /dev/cu.usbmodemXXXX
```
Relax, then squeeze, a few times. Done when: the top trace is flat at rest and fizzes on a squeeze, and the
envelope rises **at least ~5×** from rest. If not, see Debugging.

**5. Calibrate** with the object you'll demo (a bottle works well). Press **c**. Three rounds, each one:
**RED screen + 5 s countdown** = get into position → **GREEN screen + 5 s countdown** = hold steady.
Rounds: hold nothing → hold loosely (just enough not to drop it) → grip tightly (firm, like opening a jar; not your max).
At the end a green READY card shows for 3 s (any calibration warnings print in the terminal).
Keep your wrist neutral and still. Done when: the terminal shows no WARNING line. It's saved to
`grip_data/calibration.json` and reused next launch (press **c** any time to redo).

**6. Try it.** Hold loosely, set down, grip tightly, set down. (The object name saved in each record comes
from `--objects`; the first one is used, e.g. `--objects bottle`.) Done when: each grasp prints a line and the window agrees.
Records: `grip_data/grasps.jsonl`.

**7. Make the backups.** Every live run is saved raw to `grip_data/recordings/session_*.bin`. After one
clean run, note its filename; if the board misbehaves in the meeting:
```bash
python grip_demo.py --replay grip_data/recordings/session_XXXX.bin
```
(Same plots and records, replayed with the saved calibration. Say it's a recording.) Also screen-record
one 60 s run.

## The demo script (~2 min)

1. Hold nothing: **NOTHING**, flat line. (*"Muscle at rest: just electrical noise."*)
2. Hold the bottle loosely: **LOOSE** (orange band). (*"The fizz from the finger flexors gets louder."*)
3. Squeeze it: **TIGHT** (blue band). (*"Louder still: more motor units, firing faster."*)
4. Set it down; point at the terminal: one record per grasp, with duration, hold %, peak %, loose/tight.
   (*"Every grasp becomes a labeled data point, without anything on the hand."*)
5. Wave your arm without gripping: it should stay mostly NOTHING. (*"It's grip, not arm motion. Wrist
   bending does overlap, though: separating that needs more channels."*)

## What it does and doesn't show (say this before he does)

- It's a **force proxy**, in % of *your* calibrated tight grip, not newtons. No ground truth yet (next step:
  squeeze a load cell, or one of Lute's pads, while wearing it).
- **Per person and per session**: EMG depends on placement, skin and fatigue, so it's calibrated each time.
- **Fatigue drifts it**: a tiring muscle needs more effort for the same force, so % creeps up over many reps.
  (That's exactly what the capstone measures.)
- A human hand isn't a two-finger gripper: this gives **force labels and grasp timing**, not robot actions.

## Debugging

| You see | Likely cause → fix |
|---|---|
| "No EMG frames yet" | Board not in capture mode, or wrong port → reflash (step 2); `ls /dev/cu.usbmodem*` then `--port` |
| "No EMG data for 2 s" | USB unplugged / board reset → replug; the app reconnects only on restart |
| Rest envelope high (above ~3 mV) or the top trace looks like a smooth wave | Charger plugged in (hum), poor contact, or reference on muscle → unplug charger, fresh electrodes, reference on bone |
| Squeezing barely changes anything | Electrodes off the flexors → move ~2 cm along the bulge; check the reference snap |
| "weak signal: tight is only N× rest" | Same as above; or the tight grip was too gentle |
| "loose is too close to rest / tight" | Make loose and tight clearly different, then **c** to recalibrate |
| Flickers between LOOSE and TIGHT | Grip sits on the line → recalibrate with a more distinct loose vs tight; hold steadier |
| Arm movement makes fake grasps | Cable tugging → tape it; keep the wrist neutral |
| `clipped` count rising | The ADC is saturating → check the MyoWare is on 3.3 V; don't squeeze at max |
| Window won't open / backend error | Run `--headless` (console only, calibrates at start) |

If you're stuck, paste me the terminal output plus the health line at the bottom of the window.

## Files

| File | What |
|---|---|
| `grip_core.py` | The signal-to-meaning chain: filter, envelope, calibration, state + grasps (pure, tested) |
| `grip_demo.py` | Sources (board / replay / sim), calibration wizard, live window, records |
| `frames.py` | Reads the capture-mode stream (from the team repo's `tools/capture_format.py`; EMG + status only) |
| `test_grip.py` | Parser, envelope, calibration, tracker, engine, and the team's real recording (`A_squeeze`) |
