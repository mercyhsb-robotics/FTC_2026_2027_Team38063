# Limelight 3A shop bench

Print this. Fill in the blanks with a pen. Bring the sheets and the pulled logs back to Queen Bee.

Date: ____________  Students: ______________________  Mentor: ______________

Control Hub serial / name: ______________  APK built from commit: ______________

## 1. Purpose and rule basis

We test the rear-camera ideas for Queen Bee on ONE Limelight 3A: the robot's match camera, plugged into the Control Hub as in a match.
These tests answer FL-CP-2 to FL-CP-5 of the Queen Bee plan (`research/coprocessor-option.md`, sections 2.1, 3.3, 4.6).

**FL-CP-1 (two cameras read at once for 10 minutes) was dropped:** a REV Control Hub cannot support two Limelights, so its OpMode `Bench: Two Limelights (FL-CP-1)` and card are gone. This bench uses one camera only.

- **R704:** no other wireless link, and no video stream off the robot.
- **R706 (our reading):** the Control Hub runs stock software. No root, no OS, firmware or file changes. A reboot must give back stock.
- **Our limit:** stock Android calls from team code only. Nothing is typed on the hub except pulling logs.
- **The inspector (LRI) has the final say.**

All bench OpModes are in group **Bench** and start with `Bench: `. They never command a motor or a servo. They are shop tests: never run them in a match.

**The only camera is the match camera.** In Configure Robot it is `limelight`, at 172.29.0.1. The Network Stock Check, the POSE check and the REAR TAG check do not change it. The SWITCH run (section 5.1) and the Python Pipeline bench (section 6) move it off the match pipeline, so they need `ALLOW_LL1_PIPELINE_CHANGES` = true, set only with a mentor's OK (section 3.6). Section 10 sets it back to false and checks the camera is on the match pipeline again before the robot goes to a match.

## 2. Parts and tools

- [ ] 1 x Limelight 3A: the robot's match camera (`limelight`). Its USB-A to USB-C cable. No USB hub.
- [ ] For FL-CP-5, if the camera comes off its robot mount: a USB cable long enough to reach the Control Hub from the clamp.
- [ ] Laptop with a browser, Android Studio or `adb`, and this repo built.
- [ ] Printed 36h11 AprilTags, IDs from 30 to 45. Black square 82.55 mm (3.25 in) edge, the marker size in `docs/limelight/AprilTagsFTC_pipeline0.vpr`. Measure after printing: ______ mm. Glue them to stiff board.
- [ ] Tape measure (5 m) and floor tape. Marks at 1, 2, 3 and 4 m from the camera lens (FL-CP-5: see section 5.2).
- [ ] Balls: yellow, red and blue. A ROBOT SIGN sample (red and blue side if we have both).
- [ ] Inline USB-C power meter (volts and amps). For camera voltage without it: a USB-C pass-through breakout board with labelled VBUS/GND test pads, and a multimeter (DC volts).
- [ ] The gate servo on the robot (Control Hub servo port 4, name `gate`) for the stall test.
- [ ] Charged robot battery. Voltage at start: ______ V
- [ ] A box or clamp to hold the camera still.
- [ ] For FL-CP-5: a clamp or stand that holds the camera with its lens 410 mm up, a phone inclinometer app, and a protractor (or floor-tape angles of 30 and 60 deg).

## 3. Setup

### 3.1 Install the app

Git Bash in the project folder (README, "Build and deploy"):

```bash
export JAVA_HOME="C:/Program Files/Eclipse Adoptium/jdk-17.0.19.10-hotspot"
./gradlew :TeamCode:assembleDebug
adb install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk
```

- [ ] `BUILD SUCCESSFUL` and `Success`.
- [ ] The Driver Station lists `Bench: Network Stock Check` in group Bench.
- [ ] Also listed (if built yet): `Bench: Pipeline Switch`, `Bench: Python Pipeline (FL-CP-2)`.

### 3.2 Check the camera on the laptop (read only)

Do this with the camera unplugged from the robot and plugged into the laptop by USB. Never open the camera web page through the robot's Wi-Fi.

1. Plug the camera into the laptop. Wait for the green light (about 20 s).
2. Open `http://limelight.local:5801`. If that fails, try `http://172.29.0.1:5801`.
3. Read the settings. Change nothing: USB ID should be 0 and the IP 172.29.0.1 (`DiagnosticsSettings.Bench.LL1_IP`, marked VERIFY).
4. If the IP is not 172.29.0.1: stop. A programmer changes `LL1_IP` (Kinetic dashboard, DiagnosticsSettings, Bench, or `config/DiagnosticsSettings.java`). Do not change the camera.

USB ID: ______  IP: ____________  Matches 172.29.0.1?  [ ] yes  [ ] no

### 3.3 Pipeline slots on the camera

Slot 0 is the match AprilTag pipeline (`HardwareNames.PIPELINE_INDEX`, from `docs/limelight/AprilTagsFTC_pipeline0.vpr`). **Never change slot 0 or the camera settings.** The bench slots below are added to the match camera, so add them only with the mentor's OK (section 3.6), in the web UI with the camera on the laptop (section 3.2 rules).

First write down what each slot holds now: slot 1 ______________  slot 2 ______________

| Slot | What | How | Index in code |
|---|---|---|---|
| 0 | AprilTag, MegaTag2 (the match pipeline) | Leave it as it is. Only check it. | ____ |
| 1 | Ball color, or the Python one (FL-CP-4) | A color pipeline for the balls, or the same Python script as slot 2. | ____ |
| 2 | Python SnapScript (FL-CP-2) | Paste `limelight/snapscript/biobuzz_rear_balls.py`. Save. | ____ |

The code uses slot 1 (`BALL_PIPELINE`) and slot 2 (`PYTHON_PIPELINE`), both VERIFY. If slot 1 or 2 already holds something the team uses, do not overwrite it: put the bench pipeline in a free slot (3 to 9) and set `BALL_PIPELINE` or `PYTHON_PIPELINE` to it (Kinetic dashboard, DiagnosticsSettings, Bench). Write the real index in the table. Check the INIT screen of each OpMode.

- [ ] Slot 0 sees a printed tag in the web UI.
- [ ] The Python slot runs with no Python error in the web UI.
- [ ] While the camera is on the laptop: the 36h11 dictionary check (section 5.1).
- [ ] Unplug the camera from the laptop.

### 3.4 Wire the bench

1. Robot on blocks. Battery in. Robot off.
2. The camera straight into the Control Hub **blue** USB 3 port, as in a match. No USB hub.
3. Robot on. Wait until the camera light is green, then 30 s more.

The camera can stay on its robot mount for every card except FL-CP-5, which wants it clamped at the rear lens height (section 5.2). Taking it off the mount needs the mentor's OK, and section 10 puts it back.

### 3.5 Robot configuration

Use the `Competition` configuration as it is. Do not add, rename or delete anything.

1. Driver Station: three-dot menu, **Configure Robot**. Check the active configuration is `Competition`.
2. Check it has the camera as `limelight` (Control Hub Portal, Ethernet Devices). Back out without saving.

Active configuration: ______________  `limelight` listed?  [ ] yes  [ ] no

### 3.6 Mentor OK (only for the SWITCH run and the Python Pipeline bench)

The SWITCH run (section 5.1) and the Python Pipeline bench (section 6) move the match camera off the match pipeline. The code refuses them unless `ALLOW_LL1_PIPELINE_CHANGES` = true (Kinetic dashboard, DiagnosticsSettings, Bench; set it before INIT, not while running).

1. [ ] A mentor agrees. Mentor initials: ______  Time: ______
2. [ ] Set `ALLOW_LL1_PIPELINE_CHANGES` = true on the Tunables page. Do **not** press **Save on robot** for it: it should not outlive this session.
3. [ ] Leave `SWITCH_CAMERA` and `PYTHON_CAMERA` at 1 (the match camera, the default).

Section 10 sets it back to false. The other cards (Network Stock Check, POSE check, REAR TAG check, FL-CP-3 power) do not need it.

## 4. Card: Network Stock Check (nothing persisted)

OpMode: **`Bench: Network Stock Check`**. It only lists. It shows two signatures of the network setup: `Signature` (interfaces and Android networks) and `Routing` (policy rules and every route table, from `ip rule` and `ip route show table all`).

### Steps

Same wiring as section 3.4, the camera plugged in and green for 30 s, every time.

1. **S0:** fresh boot, before any bench run. INIT the OpMode. Wait until `Signature` and `Routing` are not `listing...`. Write both down. STOP.
2. **S1:** right after a bench run (Pipeline Switch or Python Pipeline), same boot. Same steps.
3. **Reboot:** robot power off, wait 10 s, on. Wait for the green camera light, then 30 s.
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
| S0 before a bench run | | | | |
| S1 after a bench run | | | | |
| S2 after reboot | | | | |

[ ] PASS  [ ] FAIL. If they differ, which lines differ (`stock iface`/`stock android` lines for `Signature`, `stock routing line` lines for `Routing`): ______________________________________

## 5. Cards FL-CP-4 and FL-CP-5: pipeline switch and rear tag accuracy

OpMode: **`Bench: Pipeline Switch`**. In INIT, D-pad up/down picks the mode: `SWITCH run (FL-CP-4)`, `POSE check 1/2/3 m`, `SWITCH run, then POSE check`, or `REAR TAG check (FL-CP-5)`. Buttons: `docs/CONTROLS.md`.

**Which camera:** `SWITCH_CAMERA` (Kinetic dashboard, DiagnosticsSettings, Bench, not while running). 1 = the match camera `limelight` (the default). Keep it at 1. The INIT screen shows `LL1`. (2 is only for a spare Limelight plugged in alone in place of the match camera, at `LL2_IP`; not part of this procedure.)

- The REAR TAG check and the POSE check use only the tag pipeline (`TAG_PIPELINE`, the match pipeline 0). They do not change the camera and run with `ALLOW_LL1_PIPELINE_CHANGES` = false. (If `TAG_PIPELINE` is ever set to another slot than the match pipeline 0, the code refuses these too, like the SWITCH run.)
- The SWITCH run (and `SWITCH run, then POSE check`) moves the camera to the ball pipeline and back, so it needs `ALLOW_LL1_PIPELINE_CHANGES` = true with the mentor's OK (section 3.6). With it false the INIT screen shows `FAIL at PLAY: LL1 is the match camera: set camera 2`, and PLAY sends nothing and shows `FAIL`. Here that means: get the mentor's OK and set `ALLOW_LL1_PIPELINE_CHANGES` = true. Do not set camera 2: there is no second camera.
- The run always ends on the tag pipeline. Section 10 still checks it.

### 5.1 FL-CP-4: switch latency

The ball pipeline should be the Python script, so the first switch into it shows any Python cold start. Use slot 1 with the same Python script as slot 2 (section 3.3). The code switches between `BALL_PIPELINE` (slot 1, the plan's P0) and `TAG_PIPELINE` (slot 0, the plan's P1).

#### Steps

1. [ ] Mentor OK and `ALLOW_LL1_PIPELINE_CHANGES` = true (section 3.6).
2. [ ] Keep the camera still: robot on blocks with the camera on its mount, or the camera clamped. Point it at one printed tag. Square to the tag.
3. [ ] Mode `SWITCH run (FL-CP-4)`. INIT. Camera on screen: ____  `Pipes` line: ball ____, tag ____, 100 switches at 2.0 Hz.
4. [ ] PLAY. It makes 100 switches (`SWITCHES`), one every 0.5 s (`SWITCH_HZ` 2), ball and tag in turn, so about 50 s. The first line shows `RUNNING switch n/100`, then `PASS switch: ...` or `FAIL switch: ...`.
5. [ ] Record the end screen. Photo. STOP.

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

This is the no-switch alternate (the Python pipeline would decode the tags itself). The OpMode cannot check it. Do it in the camera's web UI with the camera on the laptop (section 3.2 rules; never through the robot's Wi-Fi; mentor's OK as in section 3.3), on a spare slot (for example 3), never over slot 0 or the bench slots. Point it at a printed tag. Paste this SnapScript, save, and read the text on the camera picture:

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

Mode `POSE check 1/2/3 m` (or `SWITCH run, then POSE check`, which needs section 3.6). Tag square to the camera. D-pad up/down picks 1, 2 or 3 m (tape, lens to tag face), A records 30 frames (`POSE_FRAMES`). Keep the robot still (the code sends the hub gyro's yaw to the camera for MegaTag2).

| Tape distance | Camera distance | Error | Tag ID | Notes |
|---|---|---|---|---|
| 1 m | | | | |
| 2 m | | | | |
| 3 m | | | | |

The match code scales camera distances by 0.96 (`Vision.CAMERA_DISTANCE_SCALE`: the camera reads about 4 % long). The screen shows the raw number; the log gives both.

### 5.2 FL-CP-5: rear tag accuracy (camera at the rear lens height, 5 deg up)

Mode **`REAR TAG check (FL-CP-5)`**. It only reads the tag pipeline and sends the hub gyro's yaw, so it does not need section 3.6. Plan basis: `research/coprocessor-option.md` 7.1 (rear lens at 410 mm, pitch 5 deg up, decision CP-3).

The camera is the match camera. Either take it off its robot mount onto the clamp (mentor's OK; section 10 puts it back), or leave it on the robot and enter its real lens height and pitch: then the results are for that height and pitch, not the plan's 410 mm and 5 deg. Write down which.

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
- Camera: [ ] on the clamp  [ ] on its robot mount (real height and pitch entered)   Mounted: [ ] landscape  [ ] portrait (the plan's rear mount is portrait)

## 6. Card FL-CP-2: Python pipeline

OpMode: **`Bench: Python Pipeline (FL-CP-2)`**. Script: `limelight/snapscript/biobuzz_rear_balls.py`, in slot `PYTHON_PIPELINE` (2, VERIFY) of the camera (section 3.3). Buttons: `docs/CONTROLS.md`.

**Which camera:** `PYTHON_CAMERA` (Kinetic dashboard, DiagnosticsSettings, Bench, not while running). 1 = the match camera `limelight` (the default). Keep it at 1. The INIT screen shows `LL1`. (2 is only for a spare Limelight plugged in alone in place of the match camera, at `LL2_IP`; not part of this procedure.)

- This bench always changes the camera: it switches to the Python slot and sends the script its inputs. So it needs `ALLOW_LL1_PIPELINE_CHANGES` = true with the mentor's OK (section 3.6). With it false the code refuses to start: the INIT screen shows `FAIL LL1 is the match camera: set camera 2` and nothing is sent to the camera. Here that means: get the mentor's OK and set `ALLOW_LL1_PIPELINE_CHANGES` = true. Do not set camera 2: there is no second camera.
- The camera stays on the Python slot after STOP. Section 10 puts it back on the match pipeline and checks it.
- The bench also reads the whole array itself with a plain GET of `/results` at `LL1_IP` (VERIFY, section 3.2). The SDK's `getPythonOutput()` keeps only 32 numbers (SDK 12.0), and the planned array has 98.

What it does:

- **INIT:** switches the camera to the Python slot and sends the script its inputs: the FLOWER box (`PY_FLOWER_TX0_DEG` ... `PY_FLOWER_TY1_DEG`, all 0 = whole picture) and length test off. The `Seen` line already shows what the script finds, so you can aim.
- **PLAY, first the length sweep (about 10 to 30 s, `RUNNING length sweep`):** the script is asked to answer with exactly 8, 16, 32, 64, 98, 99, 128, 256 and 512 numbers (`PY_SWEEP_LENGTHS`). For each it logs the length that arrived in the camera's JSON and in the SDK. Do not touch anything.
- **Then the measuring run:** frames a second (by the camera's frame time), latency = capture + targeting + staleness (median/p90), the script's own time (`proc`), good and bad arrays, the counts and the nearest 3 balls.
- **Distance marks:** D-pad up/down picks 1, 2, 3 or 4 m (`PY_MARK_M`); A records 30 frames (`PY_MARK_FRAMES`, at most 10 s) and logs, for each kind (POLLEN, NECTAR_RED, NECTAR_BLUE, SIGN_RED, SIGN_BLUE), in how many frames it was found and its width in px.

### Steps

1. [ ] Mentor OK and `ALLOW_LL1_PIPELINE_CHANGES` = true (section 3.6).
2. [ ] Camera held still (on its robot mount or clamped), pointed along the tape marks, at about robot camera height. Height: ______ cm. Mounted: [ ] landscape  [ ] portrait (the plan's rear mount is portrait; the script reports in the picture's own axes)
3. [ ] INIT. Camera on screen: ________  Slot: ____  The `Own GET` line says `ok`. If it says `FAIL`, write it down: the sweep and the marks need it.
4. [ ] Nothing in view. PLAY. Wait for the `Sweep` line to say `PASS` or `FAIL`, then for the first line to say `PASS` or `FAIL` (after 100 frames, `PY_MIN_FRAMES`). Record fps, latency and the sweep line (below).
5. [ ] Put one ball at 1 m on the tape. D-pad to `1 m`. Wait 3 s. Press A. Wait until `RECORDING` ends. Then 2, 3 and 4 m. Move the object, not the camera. Do the same for each ball color and the ROBOT SIGN.
6. [ ] After each mark the last screen line shows `n m: P .. R .. B .. Sr .. Sb .. /30` (frames found, and `w` = width in px). Write Y if it was found in most frames, N if not, and the width.
7. [ ] Photo of the screen. STOP (the log gets `PY FINAL` with every mark).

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

If a ball is not found at 1 m, or found where there is none: the HSV numbers at the top of the script need tuning in the web UI (laptop, the Python slot only, section 3.2 and 3.3 rules). Write down the new numbers and give them to a programmer.

## 7. Card FL-CP-3: power (meters only)

No OpMode measures power. Use the inline USB-C meter and/or the multimeter only. A mentor watches. The camera is powered from the Control Hub blue USB 3 port, as in a match (section 3.4). The plan's feed from the Control Hub +5V port (plan section 3.3) was for a USB hub with two cameras; it is not tested here.

**Limits:** stop at once if the camera current reaches **2 A**, if anything gets hot or smells, or if the camera drops.

### Wiring

1. Robot off. Inline USB-C meter between the camera's cable and the camera: it reads the camera's current and the voltage at the camera.
2. No inline meter: a USB-C pass-through breakout board with labelled VBUS/GND test pads at the camera end, multimeter on DC volts on those pads. Then the current is `not measured`. Never probe the pins of a USB-C plug or socket. No inline meter or breakout: write `not measured` for both.
3. If the camera drops off with a meter in line, note it, remove the meter and use the breakout board instead (or write `not measured`).
4. Robot on. Green camera light, then 30 s.

### Steps

1. **Idle:** no OpMode running. The camera runs its pipeline anyway.
2. **Gate servo stalled:** robot off first. Block the gate arm at CLOSED with a rigid block clamped to the robot frame, or zip-tie it at CLOSED, so it cannot move toward OPEN. Never hold it by hand. Robot on. INIT `Gate Servo Setup` (group 4 Setup; INIT closes the arm). PLAY. Hands clear of the arm, then press **A** (open). The servo now pushes against the block. Read the meters within 3 s. Press **A** again to close. Never stall it more than 5 s. The mentor watches. No motors move in this OpMode (docs/CONTROLS.md). Robot off before you remove the block or zip-tie.
   - Other way: `00 Robot Check` step 8 opens the arm for only 1 s. Use it only if your meter keeps a max reading.
3. Repeat step 2 once more. Keep the larger numbers.

### PASS

- Voltage at the LL3A 4.5 V or more in every step.
- Camera current under 2 A in every step.
- Nothing hot.

### Results

| Step | Camera (A) | Camera (V) | Hot? |
|---|---|---|---|
| Idle | | | |
| Servo stalled (1) | | | |
| Servo stalled (2) | | | |

Battery voltage at the end: ______ V  Meter model: ______________  [ ] PASS  [ ] FAIL

## 8. Pull the logs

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

- `RESULT ...`. Also `STOPPED EARLY (INCOMPLETE)`.
- `stock check signature ...` and `stock check routing signature ...` for S0, S1, S2.
- Pipeline switch: `switch n -> p` (one per switch), `END SUMMARY`, `END COLD START`, `LINK:`. Rear tag check: `REAR RECORD`, `REAR TABLE`, `REAR FINAL`.
- Python pipeline: `SWEEP N ...` (one per length), `SWEEP RESULT`, `MEASURE start`, `SUMMARY` (every 30 s), `END`, `BAD array`, `MARK ...` (one per kind), `PY TABLE`, `PY FINAL`.
- Any `Permission denied` or `failed` on a listing (`ip`, `getprop`, `/proc/net/route`).

### What to send back to Queen Bee

- [ ] Photos of these filled sheets and of each end screen.
- [ ] `hub-logs/llbench.txt` and the `hub-logs/` folder.
- [ ] The clock offset.
- [ ] The camera's USB ID and IP (section 3.2), and the slots used (section 3.3).
- [ ] Stock check S0, S1, S2.
- [ ] Power table.
- [ ] The FL-CP-4 results and the FL-CP-5 grid (section 5), with the lens height and pitch used.
- [ ] The FL-CP-2 sheet (section 6) and any new HSV numbers.
- [ ] Section 10 done, with the mentor's initials.

## 9. If it fails

Record what you saw, pull the logs, stop. No workarounds that need root, a hub setting, an extra app or a command typed on the hub.

- **Camera never reached:** write down what the INIT screen shows. Check the cable, the green light, its IP (section 3.2) and that `limelight` is in the active configuration (section 3.5). Run once more. Still failing: stop and send the logs.
- **`FAIL ... LL1 is the match camera: set camera 2`:** `ALLOW_LL1_PIPELINE_CHANGES` is false. Only that SWITCH run or Python bench needs it (section 3.6). Do not set camera 2.
- **Signature differs after the reboot:** write down the lines that differ. Reboot once more and check again. Still different: do not use this hub in a match; tell a mentor and send the logs.
- **Driver Station disconnects:** note the time. Stop the test. Send the logs.
- **Dropouts or NOT CONNECTED:** note the time and what was running. Check the cable is pushed fully in at both ends. One retry, then stop.
- **Under 4.5 V or 2 A or more:** robot off at once. Record. Other power feeds are a separate test, later, with a mentor.
- **Anything hot:** robot off. Tell a mentor.
- **An OpMode crashes or the app restarts:** photo of the error. Pull the logs. Stop.

Whatever failed, still do section 10 before the robot goes to a match.

## 10. Back to match setup

Do all of this before the robot goes to a match, even if a card failed.

- [ ] `ALLOW_LL1_PIPELINE_CHANGES` back to **false** (Kinetic dashboard, Tunables, DiagnosticsSettings, Bench). If it was saved on the robot, **Revert** it: the **Saved on robot** filter must not list it. Reads false?  [ ] yes
- [ ] `SWITCH_CAMERA` and `PYTHON_CAMERA` at 1, and any other Bench setting you changed back to its code value (for example `BALL_PIPELINE`, `PYTHON_PIPELINE`, `TAG_PIPELINE`).
- [ ] The camera back on its robot mount if it came off (same mount, same screws, same aim). Its cable straight into the Control Hub blue USB 3 port.
- [ ] Slot 0 unchanged. Bench slots you added (section 3.3): removed by the mentor, or written down that they stay: ______________
- [ ] The `Competition` configuration active, with `limelight` (section 3.5).
- [ ] Hub rebooted once after the bench (this also clears the Python inputs the bench sent).
- [ ] Run `Limelight Diagnostic`, or `00 Robot Check` step 10: the camera is on the match pipeline (pipeline 0, `HardwareNames.PIPELINE_INDEX`) and sees tags.
- [ ] Mentor initials: ______
