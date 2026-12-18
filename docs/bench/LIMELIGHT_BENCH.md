# Limelight 3A shop bench: two cameras on one Control Hub

Print this. Fill in the blanks with a pen. Bring the sheets and the pulled logs back to Queen Bee.

Date: ____________  Students: ______________________  Mentor: ______________

Control Hub serial / name: ______________  APK built from commit: ______________

## 1. Purpose and rule basis

We want to know if ONE Control Hub can read a SECOND Limelight 3A (a rear camera for Queen Bee).
These tests answer FL-CP-1 to FL-CP-5 of the Queen Bee plan (`research/coprocessor-option.md`, sections 2.1, 3.3, 4.6).

- **Q65:** there is no limit on the number of vision sensors; team code that reaches a second LL3A over its USB link does not appear to break R706.
- **R704:** no other wireless link, and no video stream off the robot.
- **R706 (our reading):** the Control Hub runs stock software. No root, no OS, firmware or file changes. A reboot must give back stock.
- **Our limit:** stock Android calls from team code only. Nothing is typed on the hub except pulling logs.
- **The inspector (LRI) has the final say.** Bring a printout of Q65 to inspection if we ever use two cameras.

All bench OpModes are in group **Bench** and start with `Bench: `. They never command a motor or a servo. They are shop tests: never run them in a match.

## 2. Parts and tools

- [ ] 2 x Limelight 3A. LL #1 = the StarterBot camera (do not change it). LL #2 = the second camera.
- [ ] USB hub. A powered one if we have it. Hub model: ______________  Powered from: ______________
- [ ] 2 x USB-A to USB-C cables (cameras to the hub). Plus the hub's cable to the Control Hub.
- [ ] For FL-CP-3 only: Adafruit 4449 lead (USB-A jack to 0.1 in jumpers) and Adafruit 4474 cable (USB-A to USB-C), to feed the hub from the Control Hub +5V port (plan section 3.3).
- [ ] Laptop with a browser, Android Studio or `adb`, and this repo built.
- [ ] Printed 36h11 AprilTags, IDs from 30 to 45. Black square 82.55 mm (3.25 in) edge, the marker size in `docs/limelight/AprilTagsFTC_pipeline0.vpr`. Measure after printing: ______ mm. Glue them to stiff board.
- [ ] Tape measure (5 m) and floor tape. Marks at 1, 2, 3 and 4 m from the camera lens (FL-CP-5: see section 6.2).
- [ ] Balls: yellow, red and blue. A ROBOT SIGN sample (red and blue side if we have both).
- [ ] Inline USB-C power meter (volts and amps). For camera voltage without it: a USB-C pass-through breakout board with labelled VBUS/GND test pads. A multimeter (DC volts; DC amps only with a mentor).
- [ ] The gate servo on the robot (Control Hub servo port 4, name `gate`) for the stall test.
- [ ] Charged robot battery. Voltage at start: ______ V
- [ ] A box or clamp to hold each camera still.
- [ ] For FL-CP-5: a clamp or stand that holds a camera with its lens 410 mm up, a phone inclinometer app, and a protractor (or floor-tape angles of 30 and 60 deg).

## 3. Setup

### 3.1 Install the app

Git Bash in the project folder (README, "Build and deploy"):

```bash
export JAVA_HOME="C:/Program Files/Eclipse Adoptium/jdk-17.0.19.10-hotspot"
./gradlew :TeamCode:assembleDebug
adb install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk
```

- [ ] `BUILD SUCCESSFUL` and `Success`.
- [ ] The Driver Station lists `Bench: Two Limelights (FL-CP-1)` and `Bench: Network Stock Check` in group Bench.
- [ ] Also listed (if built yet): `Bench: Pipeline Switch`, `Bench: Python Pipeline (FL-CP-2)`.

### 3.2 Prepare LL #2 on the laptop (never LL #1)

Do this with ONLY LL #2 plugged into the laptop by USB. Never open a camera web page through the robot's Wi-Fi.

1. Plug LL #2 into the laptop. Wait for the green light (about 20 s).
2. Open `http://limelight.local:5801`. If that fails, try `http://172.29.0.1:5801`.
3. In the settings, set **USB ID = 1**. Save. Let it restart.
4. Write down the IP it now reports. The code expects 172.29.1.1 (`DiagnosticsSettings.Bench.LL2_IP`, marked VERIFY).
5. If it is not 172.29.1.1: stop. A programmer changes `LL2_IP` in `config/DiagnosticsSettings.java` and rebuilds. It is not on the dashboard.

LL #2 USB ID: ______  LL #2 IP: ____________  Matches 172.29.1.1?  [ ] yes  [ ] no

LL #1 IP (expected 172.29.0.1, `LL1_IP`, VERIFY; read it only, change nothing): ____________

### 3.3 Pipeline slots on LL #2

Make these slots in LL #2's web UI. Match the indices the code uses. Check `DiagnosticsSettings.Bench` and the INIT screen of each OpMode; write the real index if it differs.

| Slot | What | How | Index in code |
|---|---|---|---|
| 0 | AprilTag, MegaTag2 | Upload `docs/limelight/AprilTagsFTC_pipeline0.vpr` (the match pipeline). Upload the field map if we have one. | ____ |
| 1 | Ball color, or the Python one | A color pipeline for the balls, or the same Python script as slot 2. | ____ |
| 2 | Python SnapScript | Paste `limelight/snapscript/biobuzz_rear_balls.py`. Save. | ____ |

- [ ] Slot 0 sees a printed tag in the web UI.
- [ ] Slot 2 runs with no Python error in the web UI.
- [ ] While LL #2 is on the laptop: the 36h11 dictionary check (section 6.1).
- [ ] Unplug LL #2 from the laptop.

### 3.4 Wire the bench

1. Robot on blocks. Battery in. Robot off.
2. USB hub into the Control Hub **blue** USB 3 port.
3. LL #1 and LL #2 into the hub. Note which hub port each uses: LL #1 port ____  LL #2 port ____
4. Power the hub (for FL-CP-1 any legal-looking source is fine at the bench; FL-CP-3 uses the Control Hub +5V port).
5. Robot on. Wait until both camera lights are green, then 30 s more.

### 3.5 Robot configuration

Keep the `limelight` entry exactly as it is. Do not overwrite the `Competition` configuration.

1. Driver Station: three-dot menu, **Configure Robot**, edit the active configuration.
2. **Control Hub Portal**, **Ethernet Devices**, **Scan**, with both cameras attached.
3. Does a second Limelight 3A appear?  [ ] yes  [ ] no
4. If yes: add it, name it `limelight2` (exactly). **Save as a new configuration** named `LLBench`. Activate `LLBench`.
5. If no: nothing to add. The FL-CP-1 OpMode will try the other ways by itself.

Write down what the scan listed (names, addresses): ____________________________________________

## 4. Card FL-CP-1: two cameras for 10 minutes

OpMode: **`Bench: Two Limelights (FL-CP-1)`**. Run time: `RUN_MINUTES` = 10 min (Kinetic dashboard, DiagnosticsSettings, not while running).

What it does at INIT: reads LL #1 (`limelight`). Then looks for LL #2 in this order, and logs every try:

- **0** = a configured `limelight2` (fully stock; screen shows `0:hw limelight2`).
- **a** = plain HTTP to 172.29.1.1 (`a:default`, or `a+ctor` when the SDK's own Limelight3A class reads it).
- **b** = a socket tied to the hub's own address on LL #2's subnet (`b:local ...`).
- **c1 / c2** = the Android network that carries LL #2's subnet (`c1:network ...`, `c2:network socket ...`).

It changes nothing on the hub. It tries again every 5 s (`PROBE_RETRY_SEC`) until PLAY.

### Steps

1. [ ] First run the stock check S0 (section 5, step 1).
2. [ ] INIT `Bench: Two Limelights (FL-CP-1)`. Screen:
   ```
   FL-CP-1 INIT: wait for both cameras, then PLAY
   LL1 : connected pipe 0
   LL2 : probing round 2: a fail b no 172.29.1.x addr c no network
   LL2 why : no interface
   Changes nothing on the hub. No motors. Log tag LLBench.
   ```
3. [ ] Wait until the `LL2` line shows a method and `connected` (for example `a+ctor  connected pipe 0`). **LL #2 found after PLAY is not counted.** If it never connects after 2 minutes, write down `LL2 why` and press PLAY anyway: LL #1 still runs and the result is FAIL.
4. [ ] Press PLAY. Leave the bench alone. Screen:
   ```
   RUNNING 3:12 / 10:00
   LL1 : hw:limelight  90.0 Hz  drop 0  gap 0.03 s  pipe 0
   LL2 : a+ctor  90.0 Hz  drop 0  gap 0.03 s  pipe 0
   DS link : up  loop 2/4/12 ms  pads 37
   ```
   `NOT CONNECTED` at the end of a camera line means it is down right now.
5. [ ] Twice during the run (about minute 2 and minute 8), gently move the left stick on gamepad 1 for 30 s. Nothing moves; it only times the Driver Station packets.
6. [ ] At 10:00 the first line becomes `PASS` or `FAIL: ...`. On FAIL an `LL2 why` line names the reason. Last line: `Log: tag LLBench in /sdcard/FIRST/matchlogs`.
7. [ ] Photo of the end screen. Then STOP.

Pressing STOP early logs `STOPPED EARLY (INCOMPLETE)`. That run does not count.

### PASS (all must hold; the OpMode checks the first three)

- Both cameras connected at least 99.9 % of the run (`MIN_CONNECTED_FRACTION` 0.999; connected = a reply within 250 ms).
- No dropouts on either camera (`MAX_DROPOUTS` 0; a dropout = no new frame for more than 250 ms, `DROPOUT_MS`).
- The Driver Station link never lost.
- Nothing persists after a reboot (section 5), and no root or OS change was needed.

### Results

Start time (laptop clock): ________  Hub clock at the same moment: ________

| Item | LL #1 | LL #2 |
|---|---|---|
| Method on screen | hw:limelight | |
| Rate (Hz) | | |
| Dropouts | | |
| Longest gap (s) | | |
| Pipeline | | |
| NOT CONNECTED at end? | | |

- DS link line at the end (up / LOST, loop median/p95/max, pads): ______________________
- First line at the end: [ ] PASS  [ ] FAIL: __________________________________________
- `LL2 why` (if shown): ____________________  (no interface / no address / no route / route but no reply / reply but bad data)
- Hub interfaces seen (from the stock check screen): __________________________________
- Did the scan in 3.5 find LL #2?  [ ] yes  [ ] no

Run 2 (optional, after the reboot): method ______  result ____________

## 5. Card: Network Stock Check (nothing persisted)

OpMode: **`Bench: Network Stock Check`**. It only lists. It shows two signatures of the network setup: `Signature` (interfaces and Android networks) and `Routing` (policy rules and every route table, from `ip rule` and `ip route show table all`).

### Steps

Same wiring as FL-CP-1, both cameras plugged in and green for 30 s, every time.

1. **S0:** fresh boot, before FL-CP-1. INIT the OpMode. Wait until `Signature` and `Routing` are not `listing...`. Write both down. STOP.
2. **S1:** right after FL-CP-1, same boot. Same steps.
3. **Reboot:** robot power off, wait 10 s, on. Wait for both green lights, then 30 s.
4. **S2:** after the reboot. Same steps.

Screen:

```
Lists only: changes nothing. A reboot restores stock.
Signature : 1a2b3c4d  (same before and after reboot = stock)
Routing : 5e6f7a8b  (same too)
eth0 172.29.0.2
wlan0 192.168.43.1
Android networks : 2
Full listing in the log, tag LLBench
```

### PASS

S1 = S2 (and both = S0) for BOTH signatures. Same `Signature` = the same interfaces, addresses and Android network routes (Android's network numbers are left out on purpose). Same `Routing` = the same policy rules and route tables (the IPv6 `expires` countdown is left out). If the log's `stock routing line` lines say `could not run` every time, SELinux refused the listing: write that down; then only `Signature` counts.

### Results

| Check | Signature | Routing | UP interface lines | Android networks |
|---|---|---|---|---|
| S0 before FL-CP-1 | | | | |
| S1 after FL-CP-1 | | | | |
| S2 after reboot | | | | |

[ ] PASS  [ ] FAIL. If they differ, which lines differ (`stock iface`/`stock android` lines for `Signature`, `stock routing line` lines for `Routing`): ______________________________________

## 6. Cards FL-CP-4 and FL-CP-5: pipeline switch and rear tag accuracy

OpMode: **`Bench: Pipeline Switch`**. In INIT, D-pad up/down picks the mode: `SWITCH run (FL-CP-4)`, `POSE check 1/2/3 m`, `SWITCH run, then POSE check`, or `REAR TAG check (FL-CP-5)`. Buttons: `docs/CONTROLS.md`.

**Which camera:** `SWITCH_CAMERA` (Kinetic dashboard, DiagnosticsSettings, Bench, not while running). 2 = LL #2 (the default: `limelight2` if configured, else the SDK class at `LL2_IP`), 1 = LL #1 (`limelight`). The INIT screen shows `LL1` or `LL2`.

- The switch run needs a ball slot, which only LL #2 has. Keep `SWITCH_CAMERA` = 2. On LL #1 the code refuses the switch modes: the INIT screen shows `FAIL at PLAY: LL1 is the match camera: set camera 2`, and PLAY sends nothing and shows `FAIL`. (`ALLOW_LL1_PIPELINE_CHANGES` = true lifts this; only with a mentor's OK. Leave it false.)
- LL #2 without a `limelight2` entry works only if FL-CP-1 reached it by method a. With method b or c only, write that down and skip the switch run.
- The REAR TAG check and the POSE check use only the tag pipeline (slot 0). They can run on LL #1 (no change to it, and it has the field map for MT1/MT2) or on LL #2. (If `TAG_PIPELINE` is ever set to another slot than the match pipeline 0, LL #1 refuses these too.)

### 6.1 FL-CP-4: switch latency

The ball pipeline should be the Python script, so the first switch into it shows any Python cold start. Use slot 1 with the same Python script as slot 2 (section 3.3). The code switches between `BALL_PIPELINE` (slot 1, the plan's P0) and `TAG_PIPELINE` (slot 0, the plan's P1).

#### Steps

1. [ ] Clamp LL #2 so it cannot move. Point it at one printed tag. Square to the tag.
2. [ ] Mode `SWITCH run (FL-CP-4)`. INIT. Camera on screen: ____  `Pipes` line: ball ____, tag ____, 100 switches at 2.0 Hz.
3. [ ] PLAY. It makes 100 switches (`SWITCHES`), one every 0.5 s (`SWITCH_HZ` 2), ball and tag in turn, so about 50 s. The first line shows `RUNNING switch n/100`, then `PASS switch: ...` or `FAIL switch: ...`.
4. [ ] Record the end screen. Photo. STOP.

What it measures for each switch (one `switch n -> p` line each in the log):

- **Settle time:** from the request to the first NEW frame that reports the new pipeline (`getPipelineIndex()`). It includes up to one poll period (10 ms at `POLL_HZ` 100).
- **Frames lost:** frames still from the old pipeline after the request, plus frames that never came in the gap before the settling frame (gap / normal frame period, minus 1). The normal period is timed between switches.
- **Call time:** how long `pipelineSwitch()` blocked the calling thread (in SDK 12.0 it is a blocking HTTP POST). It runs on a worker thread, never in the OpMode loop.
- **Cold start:** the FIRST switch into the ball pipeline is logged on its own (`COLD START`) and kept out of the stats. It may take up to 5000 ms (`COLD_SETTLE_TIMEOUT_MS`); the others time out at 1000 ms (`SETTLE_TIMEOUT_MS`).
- **Link:** `isConnected()` is watched the whole run. Dropouts (no new frame for 250 ms) are counted from switch 2 on, so a cold start is not a dropout.

The log ends with `END SUMMARY settle median ..., p95 ..., max ...` and `END COLD START ...`.

#### PASS (the OpMode checks it; the 150 ms is the plan's estimate)

- p95 settle time 150 ms or less (`PASS_P95_MS`), cold start left out.
- Every switch reached the new pipeline (no timeouts, no failed requests), and the cold start showed within 5 s.
- The link never dropped: `isConnected()` never false, no dropouts.

#### Check: does the 3A's Python OpenCV have the 36h11 dictionary?

This is the no-switch alternate (the Python pipeline would decode the tags itself). The OpMode cannot check it. Do it in LL #2's web UI with LL #2 on the laptop (section 3.2 rules; never through the robot's Wi-Fi), on a spare slot (for example 3), never over slots 0 to 2. Point it at a printed tag. Paste this SnapScript, save, and read the text on the camera picture:

```python
import cv2
import numpy as np

def runPipeline(image, llrobot):
    found = -1                                   # -1 = no aruco module or no 36h11 dictionary
    try:
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        try:
            ids = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(gray)[1]   # OpenCV 4.7 and later
        except AttributeError:
            ids = cv2.aruco.detectMarkers(gray, d)[1]                                                # older OpenCV
        found = 0 if ids is None else len(ids)
    except Exception:
        pass
    cv2.putText(image, "cv %s 36h11 %d" % (cv2.__version__, found), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    return np.array([[]]), image, [found]
```

`36h11 -1` = no dictionary. `36h11 0` = the dictionary is there but sees no tag. `36h11 1` (or more) = it decodes the tag. [VERIFY: this script has not run on a 3A yet; a Python error shows in the web UI.] Delete the spare slot afterwards.

#### Results

- Switches done: ____ / 100  Timeouts: ____  Failed requests: ____
- Settle time median / p95 / max (ms): ______ / ______ / ______
- Cold start (first switch into the ball pipeline): ______ ms  (the rest, median: ______ ms)
- Frames lost median / p95 / max: ______ / ______ / ______
- `pipelineSwitch` call (blocked the thread) median / p95 / max (ms): ______ / ______ / ______
- Link drops (screen `link drops`): ____  Dropouts: ____
- Result line: [ ] PASS  [ ] FAIL: __________________________
- 36h11 check: OpenCV version ______  [ ] `-1` no dictionary  [ ] `0` dictionary, no tag  [ ] `1+` decodes tags

#### Optional: POSE check 1/2/3 m (straight on)

Mode `POSE check 1/2/3 m` (or `SWITCH run, then POSE check`). Tag square to the camera. D-pad up/down picks 1, 2 or 3 m (tape, lens to tag face), A records 30 frames (`POSE_FRAMES`). Keep the robot still (the code sends the hub gyro's yaw to the camera for MegaTag2).

| Tape distance | Camera distance | Error | Tag ID | Notes |
|---|---|---|---|---|
| 1 m | | | | |
| 2 m | | | | |
| 3 m | | | | |

The match code scales camera distances by 0.96 (`Vision.CAMERA_DISTANCE_SCALE`: the camera reads about 4 % long). The screen shows the raw number; the log gives both.

### 6.2 FL-CP-5: rear tag accuracy (camera at the rear lens height, 5 deg up)

Mode **`REAR TAG check (FL-CP-5)`**. It only reads the tag pipeline and sends the hub gyro's yaw. Plan basis: `research/coprocessor-option.md` 7.1 (rear lens at 410 mm, pitch 5 deg up, decision CP-3).

#### Setup

1. [ ] Clamp the camera with the lens center **410 mm** above the floor. Measured: ______ mm.
2. [ ] Pitch it **5 deg UP** with a phone inclinometer on the camera body. Measured: ______ deg (+ = up). No printed rig.
3. [ ] Enter both numbers before INIT: `REAR_LENS_HEIGHT_MM`, `REAR_PITCH_DEG` (Kinetic dashboard, DiagnosticsSettings, Bench). They go in the log with every mark.
4. [ ] Mount one printed tag (IDs 30 to 45) like a HIVE tag face: center at the DOWN-row height 0.95 m, or the UP row 1.24 m. Height used: ______ m. The plan asks for **both tilt states** of the HIVE face: run 1 with the board vertical (0 deg), run 2 tilted back 30 deg (or the face tilt FL-LOC-5 found). Tilt run 1: ______ deg  run 2: ______ deg.
5. [ ] Floor tape along the line straight out from the tag face. Slant range = lens center to tag center (the code compares this with the camera's 3D distance). Floor distance for the tape = sqrt(slant^2 - (tag height - lens height)^2):

| Slant | Floor distance, tag at 0.95 m | Floor distance, tag at 1.24 m |
|---|---|---|
| 1.0 m | 0.84 m | 0.56 m |
| 1.6 m | 1.51 m | 1.37 m |
| 2.0 m | 1.93 m | 1.82 m |
| 2.6 m | 2.54 m | 2.46 m |

6. [ ] Angles: turn the tag board about its vertical center line to 0, 30 and 60 deg off the line to the camera (protractor or floor-tape angles). The camera stays on the line, aimed at the tag, so the slant does not change.

At 1.0 m the tag can sit above the top of the picture at 5 deg up (the plan's 7.1 says DOWN-row tags come into view only from about 0.85 m floor distance). Then the mark records no frames: that is a result. Write `no tag`.

#### Steps

1. [ ] Mode `REAR TAG check (FL-CP-5)`. INIT: the `Rear` line shows the lens height and pitch you entered. PLAY.
2. [ ] D-pad up/down = slant range (1.0, 1.6, 2.0, 2.6 m). D-pad left/right = angle (0, 30, 60 deg). The `Mark` line shows the pick.
3. [ ] Put the camera and tag at that mark. Wait until `Live` shows the tag. Press A: it records 30 frames (`POSE_FRAMES`), at most 10 s (`POSE_TIMEOUT_SEC`). Do not touch the bench while `RECORDING`.
4. [ ] Do all 12 marks. The screen shows `Marks n/12`, the last 3 marks, and the PASS hint line. A mark recorded again replaces the old one.
5. [ ] Photo of the screen. STOP (the log gets `REAR FINAL` with the whole table).
6. [ ] **Second tilt state:** tilt the board to the run 2 angle (step 4 of the setup). INIT and PLAY again, and do all 12 marks again. Photo. STOP. Fill in the second grid below.

**Not on this bench (deferred to the on-robot FL-CP-5 run, camera on the rear mount at the FL-LOC-4 marked poses):** occlusion of the DOWN-row tags by the robot frame, and the turret-zero difference against the turret LL. The bench has no frame and no turret LL. Write `deferred` in those lines below; do not guess.

Per mark (`REAR RECORD` line in the log):

- **Tag IDs seen** during the 30 frames, and the tag it followed (the biggest one).
- **Tag px:** long and short side from the tag's 4 corners; if the result has no corners, estimated from `ta` with a 640 x 480 picture (`TAG_PICTURE_WIDTH_PX`, `_HEIGHT_PX`). The line says which (`corners` or `ta`). The plan's 7.1 counts a tag as usable from 15 px (short side).
- **Slant range** by the camera (the tag's 3D pose in camera space) against the tape: error in mm, and the sd.
- **Angle** off the tag normal as the camera sees it, to check the protractor.
- **XY sigma** (mm) over the 30 frames: sqrt(sd x^2 + sd y^2) of the MegaTag2 robot pose if a field map is loaded (heading held, the plan's XY mode), else of the camera's floor position in the tag's frame (`tag`). **FULL sigma** (mm): the camera's 3D position spread in the tag's frame.
- **MT1 and MT2** robot poses (x, y, yaw) when the camera has a field map; `none` without one.

After every mark the log gets the whole table (`REAR TABLE` lines: one per slant, each angle's XY sigma, px, slant error and IDs) and the hint.

#### PASS hint (the plan's estimate, not a hard limit)

- XY sigma 30 mm or less at 2.0 m slant, at every angle recorded there (`REAR_HINT_XY_SIGMA_MM`, `REAR_HINT_SLANT_M`). The screen shows `PASS hint: ...` or `FAIL hint: ...` with the worst angle.
- The plan's 7.1 guesses about 60 mm for ONE tag with heading held at 2 m (25 mm for 4 tags of one CELL). One tag over 30 mm is not a surprise; write it down.

#### Results (XY sigma mm / tag px short side / slant error mm; `no tag` if nothing seen)

Run 1, first tilt state (______ deg):

| Slant | 0 deg | 30 deg | 60 deg |
|---|---|---|---|
| 1.0 m | ____ / ____ / ____ | ____ / ____ / ____ | ____ / ____ / ____ |
| 1.6 m | ____ / ____ / ____ | ____ / ____ / ____ | ____ / ____ / ____ |
| 2.0 m | ____ / ____ / ____ | ____ / ____ / ____ | ____ / ____ / ____ |
| 2.6 m | ____ / ____ / ____ | ____ / ____ / ____ | ____ / ____ / ____ |

Run 2, second tilt state (______ deg):

| Slant | 0 deg | 30 deg | 60 deg |
|---|---|---|---|
| 1.0 m | ____ / ____ / ____ | ____ / ____ / ____ | ____ / ____ / ____ |
| 1.6 m | ____ / ____ / ____ | ____ / ____ / ____ | ____ / ____ / ____ |
| 2.0 m | ____ / ____ / ____ | ____ / ____ / ____ | ____ / ____ / ____ |
| 2.6 m | ____ / ____ / ____ | ____ / ____ / ____ | ____ / ____ / ____ |

- DOWN-row occlusion by the frame: `deferred` (on-robot run)   Turret-zero difference vs the turret LL: `deferred` (on-robot run)
- XY sigma from: [ ] MT2 (field map loaded)  [ ] tag frame (no field map)   Tag px from: [ ] corners  [ ] ta
- Hint line run 1: [ ] PASS hint  [ ] FAIL hint: __________________________  run 2: [ ] PASS hint  [ ] FAIL hint: ____________
- Camera used: [ ] LL #1  [ ] LL #2   Mounted: [ ] landscape  [ ] portrait (the plan's rear mount is portrait)

## 7. Card FL-CP-2: Python pipeline

OpMode: **`Bench: Python Pipeline (FL-CP-2)`**. Script: `limelight/snapscript/biobuzz_rear_balls.py`, in slot `PYTHON_PIPELINE` (2, VERIFY) of the camera. Buttons: `docs/CONTROLS.md`.

**Which camera:** `PYTHON_CAMERA` (Kinetic dashboard, DiagnosticsSettings, Bench, not while running). 2 = LL #2 (the default: `limelight2` if configured, else the SDK class at `LL2_IP`), 1 = LL #1 (`limelight`). The INIT screen shows `LL1` or `LL2`.

- The script needs its own slot. LL #1 must not be changed, so keep `PYTHON_CAMERA` = 2 and put the script in slot 2 of LL #2 (section 3.3). On LL #1 the code refuses to start: the INIT screen shows `FAIL LL1 is the match camera: set camera 2` and nothing is sent to the camera. Use LL #1 only if a mentor agrees to add a slot 2 to it (slots 0 and 1 stay as they are) and sets `ALLOW_LL1_PIPELINE_CHANGES` = true for that run.
- The bench also reads the whole array itself with a plain GET of `/results` at `LL1_IP` or `LL2_IP` (both VERIFY). The SDK's `getPythonOutput()` keeps only 32 numbers (SDK 12.0), and the planned array has 98. LL #2 without a `limelight2` entry works only if FL-CP-1 reached it by method a.

What it does:

- **INIT:** switches the camera to the Python slot and sends the script its inputs: the FLOWER box (`PY_FLOWER_TX0_DEG` ... `PY_FLOWER_TY1_DEG`, all 0 = whole picture) and length test off. The `Seen` line already shows what the script finds, so you can aim.
- **PLAY, first the length sweep (about 10 to 30 s, `RUNNING length sweep`):** the script is asked to answer with exactly 8, 16, 32, 64, 98, 99, 128, 256 and 512 numbers (`PY_SWEEP_LENGTHS`). For each it logs the length that arrived in the camera's JSON and in the SDK. Do not touch anything.
- **Then the measuring run:** frames a second (by the camera's frame time), latency = capture + targeting + staleness (median/p90), the script's own time (`proc`), good and bad arrays, the counts and the nearest 3 balls.
- **Distance marks:** D-pad up/down picks 1, 2, 3 or 4 m (`PY_MARK_M`); A records 30 frames (`PY_MARK_FRAMES`, at most 10 s) and logs, for each kind (POLLEN, NECTAR_RED, NECTAR_BLUE, SIGN_RED, SIGN_BLUE), in how many frames it was found and its width in px.

### Steps

1. [ ] Camera clamped, pointed along the tape marks, at about robot camera height. Height: ______ cm. Mounted: [ ] landscape  [ ] portrait (the plan's rear mount is portrait; the script reports in the picture's own axes)
2. [ ] INIT. Camera on screen: ________  Slot: ____  The `Own GET` line says `ok`. If it says `FAIL`, write it down: the sweep and the marks need it.
3. [ ] Nothing in view. PLAY. Wait for the `Sweep` line to say `PASS` or `FAIL`, then for the first line to say `PASS` or `FAIL` (after 100 frames, `PY_MIN_FRAMES`). Record fps, latency and the sweep line (below).
4. [ ] Put one ball at 1 m on the tape. D-pad to `1 m`. Wait 3 s. Press A. Wait until `RECORDING` ends. Then 2, 3 and 4 m. Move the object, not the camera. Do the same for each ball color and the ROBOT SIGN.
5. [ ] After each mark the last screen line shows `n m: P .. R .. B .. Sr .. Sb .. /30` (frames found, and `w` = width in px). Write Y if it was found in most frames, N if not, and the width.
6. [ ] Photo of the screen. STOP (the log gets `PY FINAL` with every mark).

### Targets (estimates from the plan, not hard limits)

- 20 fps or more (`PY_MIN_FPS`). Latency p90 50 ms or less (`PY_MAX_LATENCY_MS`; the plan guesses 25 to 50 ms).
- No bad arrays (`PY_MAX_BAD_ARRAYS` 0) after the sweep.
- The full 98-number array arrives whole in the camera's JSON (the sweep). The SDK line always shows 32: that is the SDK, not the camera.
- Balls found out to 3 m. Hints out to about 4 m. The plan expects POLLEN about 23 px wide at 2 m, 15 px at 3 m and 12 px at 4 m.

### Results

- fps: ______  Latency median / p90 (ms): ______ / ______  Script `proc` median / p90 (ms): ______ / ______
- Sweep line: ______________________ (for example `no cap up to 512 (SDK 32)`).  Cut short?  [ ] yes, at ____  [ ] no
- Result line: [ ] PASS  [ ] FAIL: __________________________

| Distance | Yellow ball (Y/N, w px) | Red ball | Blue ball | ROBOT SIGN |
|---|---|---|---|---|
| 1 m | | | | |
| 2 m | | | | |
| 3 m | | | | |
| 4 m | | | | |

Lighting (shop lights, window, time of day): ______________________

If a ball is not found at 1 m, or found where there is none: the HSV numbers at the top of the script need tuning in the web UI (laptop, LL #2 only, section 3.2 rules). Write down the new numbers and give them to a programmer.

## 8. Card FL-CP-3: power (meters only)

No OpMode measures power. Use the inline USB-C meter and/or the multimeter only. A mentor watches.

**Limits:** never more than **2 A** on the Control Hub +5V pair. Stop at once if anything gets hot, smells or the cameras drop.

### Wiring

1. Robot off. Push the Adafruit 4449 jumpers onto the Control Hub **+5V** port: red to +5V, black to GND (data wires stay taped). Tape the jumpers to the hub so they cannot pull off or shift one pin over. Do NOT plug the 4474 cable into the USB hub yet.
2. **Polarity check, before anything is connected to the 4449:** multimeter on DC volts, red lead in the V jack. Robot on. Probe the 4449's red wire (meter red) and black wire (meter black), or VBUS and GND of its USB-A jack. It must read about **+5 V** (not -5 V, not 0). Wrong or 0: robot off, fix the jumpers, check again. Then robot off.
3. Robot still off: the Adafruit 4474 cable from the 4449's USB-A jack into the USB hub's USB-C power input.
4. **Current on the +5V pair:** inline USB-C meter between the 4474 cable and the hub's power input. (Or a multimeter on DC amps in series with the red wire. Only with a mentor, robot off while you wire it.)
5. **If the multimeter was on amps:** robot off. Take the meter out of the circuit and close the red wire again. Move the meter's red lead from the A/10A jack back to the **V** jack and set **DC volts** before it touches anything else. A meter left on the amps jack across +5V and GND is a dead short.
6. **Voltage at each camera:** inline USB-C meter right at the camera end of its cable, or a USB-C pass-through breakout board with labelled VBUS/GND test pads at the camera end (multimeter on DC volts on those pads). Never probe the pins of a USB-C plug or socket. No inline meter or breakout: skip the camera voltage and write `not measured`.
7. If a camera drops off with a meter in line, note it, remove the meter and use the breakout board instead (or write `not measured`).
8. Robot on. Both green lights, then 30 s.

### Steps

1. **Idle:** no OpMode running. The cameras run their pipelines anyway.
2. **Cameras read:** INIT and PLAY `Bench: Two Limelights (FL-CP-1)` with tags in view of both cameras. Read the meters after 1 minute. STOP.
3. **Gate servo stalled:** robot off first. Block the gate arm at CLOSED with a rigid block clamped to the robot frame, or zip-tie it at CLOSED, so it cannot move toward OPEN. Never hold it by hand. Robot on. INIT `Gate Servo Setup` (group AutoShoot; INIT closes the arm). PLAY. Hands clear of the arm, then press **A** (open). The servo now pushes against the block. Read the meters within 3 s. Press **A** again to close. Never stall it more than 5 s. The mentor watches. No motors move in this OpMode (docs/CONTROLS.md). Robot off before you remove the block or zip-tie.
   - Other way: `00 Robot Check` step 8 opens the arm for only 1 s. Use it only if your meter keeps a max reading.
4. Repeat step 3 once more. Keep the larger numbers.

### PASS

- Voltage at each LL3A 4.5 V or more in every step.
- Current on the +5V pair under 2 A in every step. (The plan's budget: about 1.7 A worst case. Moving the webcam onto this hub needs under 1.6 A sustained.)
- Nothing hot.

### Results

| Step | +5V pair (A) | LL #1 (V) | LL #2 (V) | Hot? |
|---|---|---|---|---|
| Idle | | | | |
| Cameras read | | | | |
| Servo stalled (1) | | | | |
| Servo stalled (2) | | | | |

Battery voltage at the end: ______ V  Meter model: ______________  [ ] PASS  [ ] FAIL

## 9. Pull the logs

Every bench line is in the robot log with tag **`LLBench`** (the bench OpModes write through `RobotLog`). One file per OpMode run is in `/sdcard/FIRST/matchlogs/`. The full log is `/sdcard/robotControllerLog.txt`.

Git Bash on the laptop, robot by USB (or `adb connect 192.168.43.1:5555` on the robot's Wi-Fi). `MSYS_NO_PATHCONV=1` stops Git Bash from turning `/sdcard` into a Windows path.

```bash
export MSYS_NO_PATHCONV=1
date; adb shell date                      # write both down: the hub clock offset
mkdir -p hub-logs
adb pull /sdcard/FIRST/matchlogs/ hub-logs/
adb pull /sdcard/robotControllerLog.txt hub-logs/
grep -rh "LLBench" hub-logs/ > hub-logs/llbench.txt
```

Laptop time: ________  Hub time: ________  Offset: ________ (last time the hub was about 2 h ahead)

Only pull and read the date. Do not type any other command on the hub.

Lines worth checking in `llbench.txt`:

- `method 0: configured 'limelight2' found ... USING IT` or `method 0: no 'limelight2' in the configuration`.
- `LL2: METHOD ... WORKS`, or `probe round ...; FAIL reason: ...`.
- `r1 routing:` lines (interfaces, address, route to LL #2's subnet).
- `END t=...` and `RESULT ...`. Also `STOPPED EARLY (INCOMPLETE)` or `DS link LOST at STOP`.
- `stock check signature ...` and `stock check routing signature ...` for S0, S1, S2.
- Pipeline switch: `switch n -> p` (one per switch), `END SUMMARY`, `END COLD START`, `LINK:`. Rear tag check: `REAR RECORD`, `REAR TABLE`, `REAR FINAL`.
- Python pipeline: `SWEEP N ...` (one per length), `SWEEP RESULT`, `MEASURE start`, `SUMMARY` (every 30 s), `END`, `BAD array`, `MARK ...` (one per kind), `PY TABLE`, `PY FINAL`.
- Any `Permission denied` or `failed` on a listing (`ip`, `getprop`, `/proc/net/route`).

### What to send back to Queen Bee

- [ ] Photos of these filled sheets and of each end screen.
- [ ] `hub-logs/llbench.txt` and the `hub-logs/` folder.
- [ ] The clock offset.
- [ ] LL #2 USB ID and IP. Whether the scan found it. Which method worked (0, a, b, c1, c2).
- [ ] The hub interface name LL #2 got (for example `eth1`), from the stock check or the `routing` lines.
- [ ] Stock check S0, S1, S2.
- [ ] Power table.
- [ ] The FL-CP-4 results and the FL-CP-5 grid (section 6), with the lens height and pitch used.
- [ ] The FL-CP-2 sheet (section 7) and any new HSV numbers.

## 10. If it fails

Record what you saw, pull the logs, stop. No workarounds that need root, a hub setting, an extra app or a command typed on the hub.

- **LL #2 never reached:** write down `LL2 why`. Check the LL #2 cable, its green light and its IP (section 3.2). Run once more. Still failing: stop and send the logs.
- **Signature differs after the reboot:** write down the lines that differ. Reboot once more and check again. Still different: do not use this hub in a match; tell a mentor and send the logs.
- **Driver Station disconnects:** note the time. Stop the test. Send the logs.
- **Dropouts or NOT CONNECTED:** note the camera, the time and the hub power source. Try a powered hub if it was not. One retry, then stop.
- **Under 4.5 V or 2 A or more:** unplug LL #2 at once. Record. Other power feeds (Expansion Hub +5V, a USB pack) are a separate test, later, with a mentor.
- **Anything hot:** robot off. Tell a mentor.
- **An OpMode crashes or the app restarts:** photo of the error. Pull the logs. Stop.

## 11. Back to match setup

- [ ] Activate the `Competition` configuration again.
- [ ] LL #2 unplugged. LL #1 straight into the Control Hub blue USB 3 port, as before.
- [ ] Run `Limelight Diagnostic`, or `00 Robot Check` step 10: LL #1 shows pipeline 0 and sees tags.
- [ ] Hub rebooted once after the bench.
