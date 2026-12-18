package org.firstinspires.ftc.teamcode.opmodes.bench;

import java.net.InetAddress;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.SerialNumber;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.HubImu;
import org.firstinspires.ftc.teamcode.logic.bench.BenchNet;
import org.firstinspires.ftc.teamcode.logic.bench.Ll1Guard;
import org.firstinspires.ftc.teamcode.logic.bench.PipelineSettle;
import org.firstinspires.ftc.teamcode.logic.bench.PoseGrid;
import org.firstinspires.ftc.teamcode.logic.bench.PoseRecord;
import org.firstinspires.ftc.teamcode.logic.bench.StreamStats;
import org.firstinspires.ftc.teamcode.logic.bench.StreamVerdict;
import org.firstinspires.ftc.teamcode.logic.bench.SwitchStats;
import org.firstinspires.ftc.teamcode.logic.bench.TagPixels;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;

/**
 * FL-CP-4 and FL-CP-5 shop bench tests for the rear AprilTag backup design: ONE Limelight 3A (SWITCH_CAMERA: LL #2, or LL #1
 * "limelight", where only the POSE and REAR checks on the match tag pipeline run unless ALLOW_LL1_PIPELINE_CHANGES) switches between a ball (Python) pipeline (BALL_PIPELINE, the plan's P0) and the AprilTag pipeline (TAG_PIPELINE, the
 * plan's P1). Modes, picked in INIT with the D-pad:
 * <ul>
 * <li>SWITCH (FL-CP-4): SWITCHES requests, ball and tag in turn, SWITCH_HZ a second. Each one measures the blocking
 * pipelineSwitch call (ms), the time and the NEW frames from the request until a frame reports the new pipeline, the frames lost
 * (old-pipeline frames plus frames that never came in the gap), and timeouts (SETTLE_TIMEOUT_MS). The FIRST switch into the ball
 * pipeline is a possible cold start: logged on its own and kept out of the stats. While the tag pipeline runs, the hub IMU yaw goes
 * to the camera ORIENT_HZ times a second (MegaTag2). PASS = no timeout or failed request, p95 at or below PASS_P95_MS, isConnected
 * never false, and the stream without dropouts after the cold start (as FL-CP-1).</li>
 * <li>POSE: stays on the tag pipeline. The tape distance (1/2/3 m) is picked with the D-pad, A records POSE_FRAMES frames of one
 * tag: camera-to-tag distance (mean, sd, error vs the tape, mm) and MegaTag1/MegaTag2 robot poses when a field map is loaded.
 * INFO only.</li>
 * <li>REAR (FL-CP-5): the POSE check on a grid of slant ranges (REAR_SLANT_M, D-pad up/down) x angles off the tag normal
 * (REAR_ANGLE_DEG, D-pad left/right), the camera clamped at REAR_LENS_HEIGHT_MM and REAR_PITCH_DEG. Per mark: tag IDs seen, tag
 * px (from the corners, else from ta), slant error vs the tape, XY and FULL sigma, MT1/MT2. A summary table goes to the log; the
 * PASS hint is XY sigma at or below REAR_HINT_XY_SIGMA_MM at REAR_HINT_SLANT_M.</li>
 * </ul>
 * Whether the camera's Python OpenCV has the 36h11 dictionary (the no-switch alternate) is a web-UI SnapScript check in the bench
 * procedure (docs/bench/LIMELIGHT_BENCH.md), not this OpMode.
 * Every blocking camera call (pipelineSwitch, updateRobotOrientation) runs on the "switch" worker thread, never in loop(); a
 * second "watch" thread only reads the latest result (non-blocking), so frames are also counted during a blocking call. Both
 * stop in stop(); an SDK POST already in flight cannot be cancelled (see BenchWorker), so the worker checks stopped() after each
 * one. No motors or servos; nothing on the hub is changed. Log: tag "LLBench" (see BenchLog).
 */
@TeleOp(name = "Bench: Pipeline Switch", group = "Bench")
public class LimelightPipelineSwitchBench extends OpMode {
    /** What the PLAY run does. */
    private enum Mode {
        SWITCH("SWITCH run (FL-CP-4)", true, false, false), POSE("POSE check 1/2/3 m", false, true, false),
        SWITCH_THEN_POSE("SWITCH run, then POSE check", true, true, false), REAR("REAR TAG check (FL-CP-5)", false, true, true);

        final String label;
        final boolean switches;   // runs the switch run
        final boolean pose;       // runs a pose check
        final boolean rear;       // the pose check is the FL-CP-5 range x angle grid

        Mode(String label, boolean switches, boolean pose, boolean rear) {
            this.label = label;
            this.switches = switches;
            this.pose = pose;
            this.rear = rear;
        }
    }

    /** Milliseconds in one second. */
    private static final double MS_PER_SEC = 1000.0;
    /** Nanoseconds in one second. */
    private static final double NANOS_PER_SEC = 1e9;
    /** The straight-on pose check's only angle (deg). */
    private static final double[] STRAIGHT_ON_DEG = {0.0};
    /** Frame intervals kept per pipeline for its normal frame period (the rest are not needed). */
    private static final int MAX_PERIOD_SAMPLES = 5000;
    /** Serial number given to an LL #2 built with the SDK constructor (only shown by getConnectionInfo()). */
    private static final String LL2_CTOR_SERIAL = "EthernetOverUsb:unknown:0.0.0.0";
    /** Nanoseconds in one millisecond. */
    private static final double NANOS_PER_MS = 1e6;
    /** Millimeters in one meter. */
    private static final double MM_PER_M = 1000.0;
    /** Half a turn (deg), for wrapping a yaw into -180..180. */
    private static final double HALF_TURN_DEG = 180.0;
    /** A full turn (deg). */
    private static final double FULL_TURN_DEG = 360.0;
    /** How often the INIT task looks whether the camera is connected (ms). */
    private static final long INIT_WAIT_MS = 50;
    /** Pose check records kept on the screen (all are in the log). */
    private static final int SCREEN_RECORDS = 3;

    private Limelight3A ll;
    private String camName = "LL1";   // "LL1" or "LL2" (SWITCH_CAMERA)
    private CameraStream stream;
    private HubImu imu;
    private String problem = "";
    private BenchWorker worker;   // blocking camera calls, in order
    private BenchWorker watch;    // reads the latest result only (frames during a blocking call)

    private Mode mode = Mode.SWITCH_THEN_POSE;
    private final ButtonPress upPress = new ButtonPress();
    private final ButtonPress downPress = new ButtonPress();
    private final ButtonPress aPress = new ButtonPress();
    private final ButtonPress leftPress = new ButtonPress();
    private final ButtonPress rightPress = new ButtonPress();
    private volatile boolean playing;
    private double playSec;
    private boolean refused;          // the PLAY run would change LL #1 (Ll1Guard): nothing runs

    // Switch run numbers (worker writes, loop reads; all under lock).
    private final Object lock = new Object();
    private final SwitchStats callMs = new SwitchStats();
    private final SwitchStats settleMs = new SwitchStats();
    private final SwitchStats settleToBallMs = new SwitchStats();
    private final SwitchStats settleToTagMs = new SwitchStats();
    private final SwitchStats settleFrames = new SwitchStats();
    private final SwitchStats lostFrames = new SwitchStats();
    private final SwitchStats orientMs = new SwitchStats();
    private final SwitchStats gapFrames = new SwitchStats();     // frames that never came in the gap before the settling frame
    private final SwitchStats lostTotal = new SwitchStats();     // old-pipeline frames + gap frames
    private final SwitchStats periodBallMs = new SwitchStats();  // intervals between frames outside switches, per pipeline
    private final SwitchStats periodTagMs = new SwitchStats();
    private int yawUnreadable;
    private int notConnected;                     // watch-thread looks with isConnected() false during the switch run
    // The first switch into the ball pipeline (a possible cold start), kept out of the stats.
    private boolean coldSeen;                     // worker only
    private volatile double coldSettleMs = Double.NaN;
    private volatile double coldCallMs = Double.NaN;
    private volatile double coldLost = Double.NaN;
    private volatile boolean coldTimedOut;
    private volatile boolean linkWatch;           // the watch thread counts isConnected() (switch run)
    // Watch thread only: the last frame outside a switch, for the frame period.
    private double idleKey = Double.NaN;
    private long idleMs;
    private int idlePipe = -1;

    // The switch being watched by the watch thread (null between switches); its request time (hub wall clock, ms).
    private volatile PipelineSettle current;
    private volatile long currentRequestWallMs;

    private volatile String phase = "INIT";
    private volatile int switchNumber;
    private volatile int lastRequested = -1;
    private volatile boolean switchDone;
    private volatile String verdict = "";         // PASS / FAIL line of the switch run
    private volatile String poseInfo = "";        // INFO line of the pose check

    // Pose check (worker writes, loop reads).
    private volatile PoseGrid grid;               // set at PLAY: 1/2/3 m x 0 deg, or the REAR grid (under lock once set)
    private volatile int tapeIndex = 1;           // grid row (range)
    private volatile int angleIndex;              // grid column (angle)
    private volatile int recordAsked = -1;        // mark to record (row x columns + column), -1 = none (loop sets, worker takes)
    private volatile String live = "waiting for a frame";
    private volatile String recording = "";
    private volatile double yawSentDeg = Double.NaN;
    private final List<PoseRecord> records = new ArrayList<PoseRecord>();   // under lock
    private final List<String> moveLines = new ArrayList<String>();         // under lock
    private double imuZeroRad = Double.NaN;       // hub IMU yaw at the start of the run (worker only)
    private long nextOrientNanos;                 // worker only

    @Override
    public void init() {
        BenchLog.start("Bench: Pipeline Switch INIT");
        BenchLog.log(String.format(Locale.ROOT, "settings: camera LL%d, ball pipe %d, tag pipe %d, %d switches at %.2f Hz, settle timeout %d ms"
                        + " (cold %d ms), orient %.0f Hz, pass p95 %.0f ms, poll %d Hz, sample %d Hz, pose %d frames, field yaw %.1f deg;"
                        + " rear: lens %.0f mm, pitch %+.1f deg (+ up), hint XY sigma %.0f mm at %.1f m",
                DiagnosticsSettings.Bench.SWITCH_CAMERA, DiagnosticsSettings.Bench.BALL_PIPELINE, DiagnosticsSettings.Bench.TAG_PIPELINE,
                DiagnosticsSettings.Bench.SWITCHES, DiagnosticsSettings.Bench.SWITCH_HZ, DiagnosticsSettings.Bench.SETTLE_TIMEOUT_MS,
                DiagnosticsSettings.Bench.COLD_SETTLE_TIMEOUT_MS, DiagnosticsSettings.Bench.ORIENT_HZ, DiagnosticsSettings.Bench.PASS_P95_MS,
                DiagnosticsSettings.Bench.POLL_HZ, DiagnosticsSettings.Bench.SAMPLE_HZ, DiagnosticsSettings.Bench.POSE_FRAMES,
                DiagnosticsSettings.Bench.BENCH_FIELD_YAW_DEG, DiagnosticsSettings.Bench.REAR_LENS_HEIGHT_MM, DiagnosticsSettings.Bench.REAR_PITCH_DEG,
                DiagnosticsSettings.Bench.REAR_HINT_XY_SIGMA_MM, DiagnosticsSettings.Bench.REAR_HINT_SLANT_M));
        if (DiagnosticsSettings.Bench.BALL_PIPELINE == DiagnosticsSettings.Bench.TAG_PIPELINE) {
            problem = "BALL_PIPELINE = TAG_PIPELINE: nothing to switch";
            BenchLog.log(problem);
            return;
        }
        boolean second = DiagnosticsSettings.Bench.SWITCH_CAMERA == 2;
        camName = second ? "LL2" : "LL1";
        try {
            String method = "hw:" + (second ? DiagnosticsSettings.Bench.LL2_DEVICE_NAME : HardwareNames.LIMELIGHT);
            if (!second) {
                ll = hardwareMap.get(Limelight3A.class, HardwareNames.LIMELIGHT);
            } else {
                ll = hardwareMap.tryGet(Limelight3A.class, DiagnosticsSettings.Bench.LL2_DEVICE_NAME);
                if (ll == null) {
                    // Not configured: the SDK class at LL2_IP, polled with plain routing (FL-CP-1 method a). No socket is opened here.
                    ll = new Limelight3A(SerialNumber.fromString(LL2_CTOR_SERIAL), "LL2 bench",
                            InetAddress.getByName(DiagnosticsSettings.Bench.LL2_IP));
                    method = "a+ctor " + DiagnosticsSettings.Bench.LL2_IP;
                }
            }
            stream = CameraStream.ofDevice(camName, method, ll);   // starts the poller at POLL_HZ
            stream.startSampling();
            BenchLog.log(camName + ": " + method + ", " + ll.getConnectionInfo() + "; polling");
        } catch (Throwable e) {
            ll = null;
            problem = second ? "LL #2 not set up (" + BenchNet.describe(e) + ")" : "no '" + HardwareNames.LIMELIGHT + "' in the configuration";
            BenchLog.log(camName + ": " + problem + ": " + BenchNet.describe(e));
            return;
        }
        imu = new HubImu(hardwareMap);
        BenchLog.log("hub IMU: " + imu.note());
        watch = new BenchWorker("watch");
        watch.every(DiagnosticsSettings.Bench.SAMPLE_HZ, new Runnable() {
            @Override
            public void run() {
                watchOnce();
            }
        });
        worker = new BenchWorker("switch");
        worker.submit(new Runnable() {
            @Override
            public void run() {
                initSwitchToTag();
            }
        });
    }

    @Override
    public void init_loop() {
        if (upPress.pressed(gamepad1.dpad_up)) {
            mode = Mode.values()[(mode.ordinal() + Mode.values().length - 1) % Mode.values().length];
        }
        if (downPress.pressed(gamepad1.dpad_down)) {
            mode = Mode.values()[(mode.ordinal() + 1) % Mode.values().length];
        }
        telemetry.addLine("Pipeline Switch bench (FL-CP-4/5). No motors.");
        telemetry.addData("Mode", mode.label + "  (D-pad up/down)");
        if (ll == null) {
            telemetry.addData("FAIL", problem);
            return;
        }
        telemetry.addData(camName, stream.status() + "  " + phase);
        if (!ll1Refusal(mode).isEmpty()) {
            telemetry.addData("FAIL at PLAY", Ll1Guard.SCREEN_TEXT);
        }
        telemetry.addData("Pipes", String.format(Locale.ROOT, "ball %d, tag %d, %d switches at %.1f Hz", DiagnosticsSettings.Bench.BALL_PIPELINE,
                DiagnosticsSettings.Bench.TAG_PIPELINE, DiagnosticsSettings.Bench.SWITCHES, DiagnosticsSettings.Bench.SWITCH_HZ));
        if (mode.rear) {
            telemetry.addData("Rear", String.format(Locale.ROOT, "lens %.0f mm, pitch %+.1f deg (+ up)", DiagnosticsSettings.Bench.REAR_LENS_HEIGHT_MM,
                    DiagnosticsSettings.Bench.REAR_PITCH_DEG));
        }
        telemetry.addData("IMU", imu.note());
        telemetry.addLine("Log tag LLBench. Changes nothing on the hub.");
    }

    @Override
    public void start() {
        playing = true;
        BenchLog.start("Bench: Pipeline Switch PLAY, mode " + mode.label);
        if (ll == null) {
            verdict = "FAIL: " + problem;
            BenchLog.log("RESULT " + verdict);
            return;
        }
        String why = ll1Refusal(mode);
        if (!why.isEmpty()) {
            refused = true;
            verdict = "FAIL: " + Ll1Guard.SCREEN_TEXT;
            BenchLog.log("RESULT FAIL: " + why);
            return;
        }
        playSec = CameraStream.nowSec();
        synchronized (lock) {
            grid = mode.rear ? new PoseGrid(DiagnosticsSettings.Bench.REAR_SLANT_M, DiagnosticsSettings.Bench.REAR_ANGLE_DEG)
                    : new PoseGrid(DiagnosticsSettings.Bench.POSE_TAPE_M, STRAIGHT_ON_DEG);
        }
        tapeIndex = mode.rear ? 0 : Math.min(1, grid.rows() - 1);
        angleIndex = 0;
        final Mode m = mode;
        worker.submit(new Runnable() {
            @Override
            public void run() {
                runAll(m);
            }
        });
    }

    @Override
    public void loop() {
        double now = CameraStream.nowSec();
        if (ll == null) {
            telemetry.addData("FAIL", problem);
            return;
        }
        if (refused) {
            telemetry.addLine(verdict);
            return;
        }
        boolean posing = phase.startsWith("POSE");
        if (posing) {
            PoseGrid g = grid;
            if (upPress.pressed(gamepad1.dpad_up)) {
                tapeIndex = Math.min(g.rows() - 1, tapeIndex + 1);
            }
            if (downPress.pressed(gamepad1.dpad_down)) {
                tapeIndex = Math.max(0, tapeIndex - 1);
            }
            if (rightPress.pressed(gamepad1.dpad_right)) {
                angleIndex = Math.min(g.columns() - 1, angleIndex + 1);
            }
            if (leftPress.pressed(gamepad1.dpad_left)) {
                angleIndex = Math.max(0, angleIndex - 1);
            }
            if (aPress.pressed(gamepad1.a) && recording.isEmpty()) {
                recordAsked = tapeIndex * g.columns() + angleIndex;
            }
        }
        if (!verdict.isEmpty()) {
            telemetry.addLine(verdict);
        }
        if (!poseInfo.isEmpty()) {
            telemetry.addLine(poseInfo);
        }
        if (!posing || !switchDone) {
            showSwitch(now);
        }
        if (posing) {
            showPose();
        }
    }

    /** The switch run lines: progress, settle and call times, lost frames, the cold start, the camera's stream. */
    private void showSwitch(final double now) {
        if (!mode.switches) {
            return;
        }
        if (!switchDone) {
            telemetry.addLine(String.format(Locale.ROOT, "RUNNING switch %d/%d -> pipe %d", switchNumber,
                    DiagnosticsSettings.Bench.SWITCHES, lastRequested));
        }
        synchronized (lock) {
            telemetry.addData("Settle ms", medP95Max(settleMs) + "  (med/p95/max)  t/o " + settleMs.timeouts());
            telemetry.addData("Call ms", medP95Max(callMs) + "  fails " + callMs.failures());
            telemetry.addData("Lost frames", medP95Max(lostTotal) + "  link drops " + notConnected);
        }
        telemetry.addData("Cold start", coldTimedOut ? "TIMEOUT" : Double.isNaN(coldSettleMs) ? "-"
                : String.format(Locale.ROOT, "%.0f ms (1st ball switch, not in p95)", coldSettleMs));
        telemetry.addLine("36h11 in Python OpenCV: web UI check, not here");
        telemetry.addData(camName, stream.withStats(new CameraStream.StatsReader<String>() {
            @Override
            public String read(StreamStats st) {
                return String.format(Locale.ROOT, "%.1f Hz  drop %d  pipe %d%s", st.rateHz(now), st.dropouts(now), stream.pipeline(),
                        stream.connected() ? "" : "  NOT CONNECTED");
            }
        }));
    }

    /** The pose check lines: what it expects, the tape distance, the live reading and the recorded samples. */
    private void showPose() {
        if (mode.rear) {
            showRear();
            return;
        }
        telemetry.addLine(String.format(Locale.ROOT, "POSE: tags %d-%d %s %.2f mm, Full 3D on, pipe %d", firstTagId(), lastTagId(),
                HardwareNames.EXPECTED_TAG_FAMILY, DiagnosticsSettings.Bench.TAG_MARKER_MM, DiagnosticsSettings.Bench.TAG_PIPELINE));
        telemetry.addData("Tape", String.format(Locale.ROOT, "%.0f m (D-pad up/down)  A = record %d frames",
                grid.rangeM(tapeIndex), DiagnosticsSettings.Bench.POSE_FRAMES));
        telemetry.addData("Live", recording.isEmpty() ? live : recording);
        telemetry.addData("Yaw sent", Double.isNaN(yawSentDeg) ? "none (no IMU yaw)" : String.format(Locale.ROOT, "%.1f deg", yawSentDeg));
        synchronized (lock) {
            for (int i = Math.max(0, records.size() - SCREEN_RECORDS); i < records.size(); i++) {
                PoseRecord r = records.get(i);
                telemetry.addLine(r.frames() == 0 ? String.format(Locale.ROOT, "%.0f m: no frames", r.tapeM)
                        : String.format(Locale.ROOT, "%.0f m: err %+.0f mm  sd %.1f mm  MT2 %s", r.tapeM, r.distanceErrorMm(),
                        r.distanceStdMm(), r.poseFrames(true) == 0 ? "none" : String.format(Locale.ROOT, "sd %.0f mm", r.poseStdMm(true))));
            }
            if (!moveLines.isEmpty()) {
                telemetry.addLine(moveLines.get(moveLines.size() - 1));
            }
        }
    }

    /** The REAR TAG check lines (FL-CP-5): the clamp, the mark, the live reading, the grid count and the last marks. */
    private void showRear() {
        PoseGrid g = grid;
        telemetry.addLine(String.format(Locale.ROOT, "REAR: lens %.0f mm, pitch %+.1f deg, tags %d-%d, pipe %d",
                DiagnosticsSettings.Bench.REAR_LENS_HEIGHT_MM, DiagnosticsSettings.Bench.REAR_PITCH_DEG, firstTagId(), lastTagId(),
                DiagnosticsSettings.Bench.TAG_PIPELINE));
        telemetry.addData("Mark", String.format(Locale.ROOT, "%.1f m x %.0f deg  A = record %d", g.rangeM(tapeIndex), g.angleDeg(angleIndex),
                DiagnosticsSettings.Bench.POSE_FRAMES));
        telemetry.addLine("D-pad up/down = slant m, left/right = angle");
        telemetry.addData("Live", recording.isEmpty() ? live : recording);
        synchronized (lock) {
            telemetry.addData("Marks", g.recorded() + "/" + g.size());
            for (int i = Math.max(0, records.size() - SCREEN_RECORDS); i < records.size(); i++) {
                PoseRecord r = records.get(i);
                telemetry.addLine(r.frames() == 0 ? String.format(Locale.ROOT, "%.1f m %.0f deg: no frames", r.tapeM, r.angleDeg)
                        : String.format(Locale.ROOT, "%.1f m %.0f deg: XY %s  px %.0f/%.0f  err %+.0f mm", r.tapeM, r.angleDeg,
                        Double.isNaN(r.xySigmaMm()) ? "-" : String.format(Locale.ROOT, "%.0f mm %s", r.xySigmaMm(), r.xySource()),
                        r.pxLong(), r.pxShort(), r.distanceErrorMm()));
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ worker thread

    /** INIT (worker): once the camera answers, one switch to the tag pipeline, so the run starts from a known pipeline. */
    private void initSwitchToTag() {
        try {
            while (!ll.isConnected() && !playing && !worker.stopped()) {
                phase = "waiting for camera";
                Thread.sleep(INIT_WAIT_MS);
            }
            if (playing || worker.stopped()) {
                return;
            }
            if (!ll1Refusal(Mode.POSE).isEmpty()) {
                phase = "no INIT switch (LL1)";
                BenchLog.log("INIT: no switch to tag pipe " + DiagnosticsSettings.Bench.TAG_PIPELINE + " on LL #1 (not the match pipe "
                        + HardwareNames.PIPELINE_INDEX + ", ALLOW_LL1_PIPELINE_CHANGES off)");
                return;
            }
            long t0 = System.nanoTime();
            worker.sdkPost("pipelineSwitch(" + DiagnosticsSettings.Bench.TAG_PIPELINE + ")");
            boolean ok = ll.pipelineSwitch(DiagnosticsSettings.Bench.TAG_PIPELINE);
            worker.sdkPost(null);
            lastRequested = DiagnosticsSettings.Bench.TAG_PIPELINE;
            phase = ok ? "ready" : "tag switch FAILED";
            BenchLog.log(String.format(Locale.ROOT, "INIT switch to tag pipe %d: %s in %.1f ms (not counted)", DiagnosticsSettings.Bench.TAG_PIPELINE,
                    ok ? "ok" : "FAILED", msSince(t0)));
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** PLAY (worker): the switch run and/or the pose check, as picked in INIT. */
    private void runAll(Mode m) {
        imuZeroRad = imu.yawRad();
        BenchLog.log(String.format(Locale.ROOT, "hub IMU yaw at PLAY %.1f deg (%s); yaw sent = field yaw %.1f deg + IMU turn since PLAY",
                Math.toDegrees(imuZeroRad), imu.note(), DiagnosticsSettings.Bench.BENCH_FIELD_YAW_DEG));
        try {
            if (m.switches) {
                runSwitches();
            }
            if (m.pose && !worker.stopped()) {
                runPoseCheck();
            } else {
                phase = "DONE";
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();   // STOP
        }
    }

    /** SWITCHES requests, ball then tag in turn, then the verdict. Ends on the tag pipeline. */
    private void runSwitches() throws InterruptedException {
        phase = "SWITCH";
        linkWatch = true;
        int n = DiagnosticsSettings.Bench.SWITCHES;
        for (int i = 0; i < n && !worker.stopped(); i++) {
            switchNumber = i + 1;
            boolean cold = oneSwitch(i + 1, i % 2 == 0 ? DiagnosticsSettings.Bench.BALL_PIPELINE : DiagnosticsSettings.Bench.TAG_PIPELINE);
            if (i == 0) {
                // The stream (dropouts, connected share) counts from after the first switch, so a cold start is not a dropout;
                // isConnected() is watched from the first request on.
                stream.startCounting(CameraStream.nowSec());
                BenchLog.log("stream counted from switch 2" + (cold ? " (after the cold start)" : ""));
            }
        }
        linkWatch = false;
        if (worker.stopped()) {
            return;
        }
        double now = CameraStream.nowSec();
        stream.finish(now);
        if (lastRequested != DiagnosticsSettings.Bench.TAG_PIPELINE) {
            long t0 = System.nanoTime();
            worker.sdkPost("pipelineSwitch(" + DiagnosticsSettings.Bench.TAG_PIPELINE + ")");
            boolean ok = ll.pipelineSwitch(DiagnosticsSettings.Bench.TAG_PIPELINE);
            worker.sdkPost(null);
            lastRequested = DiagnosticsSettings.Bench.TAG_PIPELINE;
            BenchLog.log(String.format(Locale.ROOT, "back to tag pipe: %s in %.1f ms (not counted)", ok ? "ok" : "FAILED", msSince(t0)));
        }
        String result = switchVerdict(now);
        logSwitchSummary("END", now);
        BenchLog.log("RESULT switch: " + result);
        verdict = result.equals("PASS") ? String.format(Locale.ROOT, "PASS switch: p95 %.0f ms <= %.0f, no timeouts, link never dropped",
                p95(), DiagnosticsSettings.Bench.PASS_P95_MS) : result.replaceFirst("^FAIL", "FAIL switch");
        switchDone = true;
    }

    /**
     * One switch request to {@code target}: call time, settle time, new and lost frames, then the rest of the period (yaw if tags).
     * The first switch into the ball pipeline is the cold start: logged on its own, not in the stats. Returns true for it.
     */
    private boolean oneSwitch(int number, int target) throws InterruptedException {
        long t0 = System.nanoTime();
        long endNanos = t0 + (long) (NANOS_PER_SEC / DiagnosticsSettings.Bench.SWITCH_HZ);
        boolean cold = target == DiagnosticsSettings.Bench.BALL_PIPELINE && !coldSeen;
        if (!ll.isConnected()) {
            synchronized (lock) {
                callMs.failure();
                settleMs.failure();
            }
            BenchLog.log(String.format(Locale.ROOT, "switch %d -> %d: camera NOT CONNECTED, no request", number, target));
            sleepUntil(endNanos);
            return false;
        }
        coldSeen |= cold;
        LLResult before = ll.getLatestResult();
        long requestWallMs = System.currentTimeMillis();
        double baselineMs = before == null || before.getControlHubTimeStamp() == 0 ? Double.NaN
                : before.getControlHubTimeStamp() - requestWallMs;
        PipelineSettle settle = new PipelineSettle(target, frameKey(before), baselineMs);
        currentRequestWallMs = requestWallMs;
        current = settle;
        t0 = System.nanoTime();
        boolean ok;
        String error = "";
        worker.sdkPost("pipelineSwitch(" + target + ")");
        try {
            ok = ll.pipelineSwitch(target);   // blocking HTTP POST
        } catch (RuntimeException e) {
            ok = false;
            error = " " + BenchNet.describe(e);
        } finally {
            worker.sdkPost(null);
        }
        double call = msSince(t0);
        lastRequested = target;
        // Wait for a frame of the new pipeline (the watch thread fills in settle), at most the timeout from the request.
        int timeoutMs = cold ? DiagnosticsSettings.Bench.COLD_SETTLE_TIMEOUT_MS : DiagnosticsSettings.Bench.SETTLE_TIMEOUT_MS;
        long timeoutNanos = t0 + (long) (timeoutMs * NANOS_PER_MS);
        while (!isSettled(settle) && System.nanoTime() < timeoutNanos && !worker.stopped()) {
            Thread.sleep(samplePeriodMs());
        }
        current = null;
        if (worker.stopped()) {
            return cold;
        }
        boolean settled;
        double ms;
        int frames;
        int old;
        double gap;
        synchronized (settle) {
            ms = settle.settledMs();
            settled = settle.settled() && ms <= timeoutMs;   // a late frame is still a timeout
            frames = settle.newFrames();
            old = settle.oldPipelineFrames();
            gap = settle.gapMs();
        }
        boolean toTag = target == DiagnosticsSettings.Bench.TAG_PIPELINE;
        double period;
        synchronized (lock) {
            period = (toTag ? periodTagMs : periodBallMs).median();
        }
        double missing = PipelineSettle.missingFrames(gap, period);
        double lost = old + (Double.isNaN(missing) ? 0 : missing);
        synchronized (lock) {
            if (cold) {
                coldCallMs = ok ? call : Double.NaN;
                coldSettleMs = settled ? ms : Double.NaN;
                coldLost = settled ? lost : Double.NaN;
                coldTimedOut = !settled;
                if (!ok) {
                    callMs.failure();
                }
            } else {
                if (ok) {
                    callMs.add(call);
                } else {
                    callMs.failure();
                }
                if (settled) {
                    settleMs.add(ms);
                    (toTag ? settleToTagMs : settleToBallMs).add(ms);
                    settleFrames.add(frames);
                    lostFrames.add(old);
                    gapFrames.add(missing);
                    lostTotal.add(lost);
                } else {
                    settleMs.timeout();
                    (toTag ? settleToTagMs : settleToBallMs).timeout();
                }
            }
        }
        BenchLog.log(String.format(Locale.ROOT, "switch %d -> %d%s: call %.1f ms %s%s, %s, %d new frames, lost %s (%d old pipeline + %s missing in a"
                        + " %s ms gap, period %s ms)", number, target, cold ? " COLD START (first into the ball pipeline; not in the stats)" : "",
                call, ok ? "ok" : "FAILED", error, settled ? String.format(Locale.ROOT, "settled %.1f ms", ms) : "TIMEOUT after " + timeoutMs + " ms",
                frames, num(lost), old, num(missing), num(gap), num(period)));
        // The rest of the period: on the tag pipeline the IMU yaw goes to the camera, as the match code would do.
        while (System.nanoTime() < endNanos && !worker.stopped()) {
            if (toTag) {
                feedYawIfDue();
            }
            Thread.sleep(samplePeriodMs());
        }
        return cold;
    }

    /** POSE check (worker): tag pipeline, yaw fed, live distance shown, a sample recorded when A is pressed. */
    private void runPoseCheck() throws InterruptedException {
        phase = "POSE";
        if (lastRequested != DiagnosticsSettings.Bench.TAG_PIPELINE) {
            worker.sdkPost("pipelineSwitch(" + DiagnosticsSettings.Bench.TAG_PIPELINE + ")");
            boolean ok = ll.pipelineSwitch(DiagnosticsSettings.Bench.TAG_PIPELINE);
            worker.sdkPost(null);
            lastRequested = DiagnosticsSettings.Bench.TAG_PIPELINE;
            BenchLog.log("POSE: switch to tag pipe " + DiagnosticsSettings.Bench.TAG_PIPELINE + (ok ? " ok" : " FAILED"));
        }
        BenchLog.log(String.format(Locale.ROOT, "POSE: expects tags %d-%d, family %s, marker %.2f mm, Full 3D on; MT1/MT2 need the field map",
                firstTagId(), lastTagId(), HardwareNames.EXPECTED_TAG_FAMILY, DiagnosticsSettings.Bench.TAG_MARKER_MM));
        if (grid.columns() > 1) {
            BenchLog.log(String.format(Locale.ROOT, "REAR (FL-CP-5): lens %.0f mm above the floor, pitch %+.1f deg (+ = up), facing a HIVE tag;"
                            + " %d slants x %d angles, %d frames a mark. XY sigma = sqrt(sx^2+sy^2) of MT2 when a field map gives it, else of the"
                            + " camera in the tag's frame (x, z); FULL = sqrt(sx^2+sy^2+sz^2) in the tag's frame. Tag px from the corners, else from"
                            + " ta with a %dx%d picture. Slant = camera-to-tag distance from the tag's pose in camera space.",
                    DiagnosticsSettings.Bench.REAR_LENS_HEIGHT_MM, DiagnosticsSettings.Bench.REAR_PITCH_DEG, grid.rows(), grid.columns(),
                    DiagnosticsSettings.Bench.POSE_FRAMES, DiagnosticsSettings.Bench.TAG_PICTURE_WIDTH_PX, DiagnosticsSettings.Bench.TAG_PICTURE_HEIGHT_PX));
        }
        double lastKey = Double.NaN;
        PoseRecord rec = null;
        long recEndNanos = 0;
        while (!worker.stopped()) {
            feedYawIfDue();
            int asked = recordAsked;
            if (rec == null && asked >= 0) {
                recordAsked = -1;
                rec = new PoseRecord(grid.rangeM(asked / grid.columns()), grid.angleDeg(asked % grid.columns()));
                recEndNanos = System.nanoTime() + (long) (DiagnosticsSettings.Bench.POSE_TIMEOUT_SEC * MS_PER_SEC * NANOS_PER_MS);
                recording = String.format(Locale.ROOT, "RECORDING 0/%d at %s", DiagnosticsSettings.Bench.POSE_FRAMES, markText(rec));
                BenchLog.log(String.format(Locale.ROOT, "POSE: recording %d frames at tape %.3f m, %.0f deg off the normal",
                        DiagnosticsSettings.Bench.POSE_FRAMES, rec.tapeM, rec.angleDeg));
            }
            LLResult r = ll.getLatestResult();
            double key = frameKey(r);
            if (!Double.isNaN(key) && key != lastKey) {
                lastKey = key;
                poseFrame(r, rec);
            }
            if (rec != null && (rec.frames() >= DiagnosticsSettings.Bench.POSE_FRAMES || System.nanoTime() > recEndNanos)) {
                finishRecord(rec);
                rec = null;
                recording = "";
            } else if (rec != null) {
                recording = String.format(Locale.ROOT, "RECORDING %d/%d at %s", rec.frames(), DiagnosticsSettings.Bench.POSE_FRAMES, markText(rec));
            }
            Thread.sleep(samplePeriodMs());
        }
    }

    /** One new frame in the pose check: live text, and added to the record in progress (if any). */
    private void poseFrame(LLResult r, PoseRecord rec) {
        if (r.getPipelineIndex() != DiagnosticsSettings.Bench.TAG_PIPELINE) {
            live = "camera on pipe " + r.getPipelineIndex() + ", not the tag pipe";
            return;
        }
        if (rec != null) {
            for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                rec.sawTag(f.getFiducialId());
            }
        }
        LLResultTypes.FiducialResult tag = pickTag(r, rec == null ? -1 : rec.tagId());
        if (tag == null) {
            live = "no tag " + firstTagId() + "-" + lastTagId() + " in view";
            return;
        }
        double dist = length(tag.getTargetPoseCameraSpace());
        if (Double.isNaN(dist)) {
            live = "tag " + tag.getFiducialId() + ": no 3D (turn on Full 3D)";
            return;
        }
        double[] mt1 = xyYaw(r.getBotpose());
        double[] mt2 = xyYaw(r.getBotpose_MT2());
        double tape = rec != null ? rec.tapeM : grid.rangeM(tapeIndex);
        double[] px = tagPixels(tag);
        live = String.format(Locale.ROOT, "tag %d %.3f m (%+.0f mm) %.0f px  MT1 %s  MT2 %s", tag.getFiducialId(), dist, (dist - tape) * MM_PER_M,
                px[0], Double.isNaN(mt1[0]) ? "no" : "yes", Double.isNaN(mt2[0]) ? "no" : "yes");
        if (rec != null && rec.add(tag.getFiducialId(), dist, mt1[0], mt1[1], mt1[2], mt2[0], mt2[1])) {
            double[] cam = xyz(tag.getCameraPoseTargetSpace());
            rec.addTagSpace(cam[0], cam[1], cam[2]);
            rec.addPixels(px[0], px[1], px[2] > 0);
        }
    }

    /**
     * Logs a finished pose record. Straight on: how far the robot poses moved since the last record at another tape distance.
     * REAR: the mark line, then the whole range x angle table and the PASS hint.
     */
    private void finishRecord(PoseRecord rec) {
        String scaled = String.format(Locale.ROOT, " | yaw sent %.1f deg | dist x CAMERA_DISTANCE_SCALE %.3f err %+.1f mm", yawSentDeg,
                BioBuzzConstants.Vision.CAMERA_DISTANCE_SCALE, (rec.distanceM() * BioBuzzConstants.Vision.CAMERA_DISTANCE_SCALE - rec.tapeM) * MM_PER_M);
        if (grid.columns() > 1) {
            finishRearRecord(rec, scaled);
            return;
        }
        BenchLog.log("POSE RECORD " + rec.describe() + scaled);
        if (rec.frames() < DiagnosticsSettings.Bench.POSE_FRAMES) {
            BenchLog.log(String.format(Locale.ROOT, "POSE: only %d of %d frames in %.0f s (tag not in view, or no 3D)", rec.frames(),
                    DiagnosticsSettings.Bench.POSE_FRAMES, DiagnosticsSettings.Bench.POSE_TIMEOUT_SEC));
        }
        synchronized (lock) {
            PoseRecord prev = null;
            for (int i = records.size() - 1; i >= 0 && prev == null; i--) {
                if (records.get(i).tapeM != rec.tapeM && records.get(i).frames() > 0) {
                    prev = records.get(i);
                }
            }
            records.add(rec);
            grid.put(rec);
            if (prev != null && rec.frames() > 0) {
                String move = String.format(Locale.ROOT, "%.0f->%.0f m moved: MT1 %s  MT2 %s", prev.tapeM, rec.tapeM,
                        mm(PoseRecord.moveErrorMm(prev, rec, false)), mm(PoseRecord.moveErrorMm(prev, rec, true)));
                moveLines.add(move);
                BenchLog.log("POSE " + move + " (pose moved minus tape moved; camera moved straight toward the tag)");
            }
            StringBuilder info = new StringBuilder("INFO pose:");
            for (PoseRecord p : records) {
                info.append(p.frames() == 0 ? String.format(Locale.ROOT, " %.0f m none;", p.tapeM)
                        : String.format(Locale.ROOT, " %.0f m %+.0f mm;", p.tapeM, p.distanceErrorMm()));
            }
            poseInfo = info.toString();
            BenchLog.log(poseInfo);
        }
    }

    /** REAR (FL-CP-5): logs the mark, stores it in the grid, logs the summary table and the PASS hint (shown on the screen). */
    private void finishRearRecord(PoseRecord rec, String scaled) {
        BenchLog.log(String.format(Locale.ROOT, "REAR RECORD lens %.0f mm pitch %+.1f deg | ", DiagnosticsSettings.Bench.REAR_LENS_HEIGHT_MM,
                DiagnosticsSettings.Bench.REAR_PITCH_DEG) + rec.describeMark() + scaled);
        if (rec.frames() < DiagnosticsSettings.Bench.POSE_FRAMES) {
            BenchLog.log(String.format(Locale.ROOT, "REAR: only %d of %d frames in %.0f s (tag not in view, or no 3D)", rec.frames(),
                    DiagnosticsSettings.Bench.POSE_FRAMES, DiagnosticsSettings.Bench.POSE_TIMEOUT_SEC));
        }
        synchronized (lock) {
            records.add(rec);
            grid.put(rec);
            logRearTable("REAR TABLE");
        }
    }

    /** The REAR summary table and the PASS hint, to the log; the hint also goes on the screen. Caller holds lock. */
    private void logRearTable(String prefix) {
        for (String line : grid.table()) {
            BenchLog.log(prefix + " " + line);
        }
        poseInfo = grid.hint(DiagnosticsSettings.Bench.REAR_HINT_SLANT_M, DiagnosticsSettings.Bench.REAR_HINT_XY_SIGMA_MM);
        BenchLog.log(prefix + String.format(Locale.ROOT, " %d/%d marks, ", grid.recorded(), grid.size()) + poseInfo);
    }

    /** Why mode {@code m} may not run on this camera (it would move LL #1 off the match pipeline), or "" if it may (Ll1Guard). */
    private String ll1Refusal(Mode m) {
        boolean changes = m.switches || DiagnosticsSettings.Bench.TAG_PIPELINE != HardwareNames.PIPELINE_INDEX;
        return Ll1Guard.refusal("LL1".equals(camName) ? 1 : 2, changes, DiagnosticsSettings.Bench.ALLOW_LL1_PIPELINE_CHANGES);
    }

    /** Sends the IMU yaw for MegaTag2 when ORIENT_HZ says it is time (blocking HTTP POST; worker only). */
    private void feedYawIfDue() {
        long now = System.nanoTime();
        if (now < nextOrientNanos || worker.stopped()) {   // after STOP (a late SDK POST returned): no IMU read, no camera call
            return;
        }
        nextOrientNanos = now + (long) (MS_PER_SEC / DiagnosticsSettings.Bench.ORIENT_HZ * NANOS_PER_MS);
        double yaw = imu.yawRad();
        if (Double.isNaN(yaw) || Double.isNaN(imuZeroRad)) {
            synchronized (lock) {
                yawUnreadable++;
            }
            yawSentDeg = Double.NaN;
            return;
        }
        double deg = wrapDeg(DiagnosticsSettings.Bench.BENCH_FIELD_YAW_DEG + Math.toDegrees(yaw - imuZeroRad));
        long t0 = System.nanoTime();
        boolean ok;
        worker.sdkPost("updateRobotOrientation");
        try {
            ok = ll.updateRobotOrientation(deg);
        } catch (RuntimeException e) {
            ok = false;
        } finally {
            worker.sdkPost(null);
        }
        double ms = msSince(t0);
        yawSentDeg = deg;
        synchronized (lock) {
            if (ok) {
                orientMs.add(ms);
            } else {
                orientMs.failure();
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ watch thread

    /**
     * Watch thread: counts isConnected() false during the switch run, feeds the latest result to the switch being watched, and
     * between switches times the frames for each pipeline's frame period (non-blocking reads only).
     */
    private void watchOnce() {
        if (linkWatch && !ll.isConnected()) {
            synchronized (lock) {
                notConnected++;
                if (notConnected == 1) {
                    BenchLog.log("LINK: isConnected() false during the switch run (switch " + switchNumber + ")");
                }
            }
        }
        LLResult r = ll.getLatestResult();
        PipelineSettle s = current;
        if (s == null) {
            idleFrame(r);
            return;
        }
        idleKey = Double.NaN;   // a switch: the period count starts over after it
        if (r == null) {
            return;
        }
        // Request to the moment the hub received the frame (ms). It includes up to one poll period (1000 / POLL_HZ ms).
        double ms = r.getControlHubTimeStamp() - currentRequestWallMs;
        synchronized (s) {
            s.sample(ms, frameKey(r), r.getPipelineIndex());
        }
    }

    /** Between switches: the time from the last frame to this new frame of the same pipeline goes into that pipeline's period. */
    private void idleFrame(LLResult r) {
        double key = frameKey(r);
        if (Double.isNaN(key) || key == idleKey || phase.startsWith("POSE")) {
            return;
        }
        long t = r.getControlHubTimeStamp();
        int pipe = r.getPipelineIndex();
        double dt = t - idleMs;
        if (!Double.isNaN(idleKey) && pipe == idlePipe && dt > 0 && dt <= DiagnosticsSettings.Bench.DROPOUT_MS) {
            synchronized (lock) {
                SwitchStats p = pipe == DiagnosticsSettings.Bench.TAG_PIPELINE ? periodTagMs
                        : pipe == DiagnosticsSettings.Bench.BALL_PIPELINE ? periodBallMs : null;
                if (p != null && p.count() < MAX_PERIOD_SAMPLES) {
                    p.add(dt);
                }
            }
        }
        idleKey = key;
        idleMs = t;
        idlePipe = pipe;
    }

    private static boolean isSettled(PipelineSettle s) {
        synchronized (s) {
            return s.settled();
        }
    }

    // ------------------------------------------------------------------------------------------------ helpers

    /**
     * Verdict of the switch run: the switch numbers (cold start left out of the p95), a cold start that never showed, isConnected()
     * never false, and the camera's stream (dropouts, connected share).
     */
    private String switchVerdict(final double now) {
        String s;
        synchronized (lock) {
            s = settleMs.problem(DiagnosticsSettings.Bench.PASS_P95_MS);
            if (callMs.failures() > settleMs.failures()) {
                s += (s.isEmpty() ? "" : ", ") + (callMs.failures() - settleMs.failures()) + " requests returned false";
            }
            if (coldTimedOut) {
                s += (s.isEmpty() ? "" : ", ") + "cold start: no ball frame in " + DiagnosticsSettings.Bench.COLD_SETTLE_TIMEOUT_MS + " ms";
            }
            if (notConnected > 0) {
                s += (s.isEmpty() ? "" : ", ") + "link dropped (isConnected false " + notConnected + "x)";
            }
        }
        String link = stream.withStats(new CameraStream.StatsReader<String>() {
            @Override
            public String read(StreamStats st) {
                return StreamVerdict.problem(st, now, DiagnosticsSettings.Bench.MIN_CONNECTED_FRACTION, DiagnosticsSettings.Bench.MAX_DROPOUTS);
            }
        });
        return StreamVerdict.verdict(new String[]{"switch", camName}, new String[]{s, link});
    }

    private double p95() {
        synchronized (lock) {
            return settleMs.p95();
        }
    }

    /** Logs every switch number, then LL #1's stream. */
    private void logSwitchSummary(String when, final double now) {
        synchronized (lock) {
            BenchLog.log(when + " settle ms (request to first frame of the new pipeline; cold start left out): " + settleMs.describe("ms"));
            BenchLog.log(when + String.format(Locale.ROOT, " SUMMARY settle median %s, p95 %s, max %s ms (PASS p95 <= %.0f); link drops %d",
                    num(settleMs.median()), num(settleMs.p95()), num(settleMs.max()), DiagnosticsSettings.Bench.PASS_P95_MS, notConnected));
            BenchLog.log(when + String.format(Locale.ROOT, " COLD START (first switch into ball pipe %d): %s, call %s ms, lost %s frames;"
                            + " the rest: median %s ms", DiagnosticsSettings.Bench.BALL_PIPELINE,
                    coldTimedOut ? "TIMEOUT after " + DiagnosticsSettings.Bench.COLD_SETTLE_TIMEOUT_MS + " ms" : "settled " + num(coldSettleMs) + " ms",
                    num(coldCallMs), num(coldLost), num(settleMs.median())));
            BenchLog.log(when + " settle ms to ball: " + settleToBallMs.describe("ms") + " | to tag: " + settleToTagMs.describe("ms"));
            BenchLog.log(when + " new frames until settled: " + settleFrames.describe("frames") + " | old-pipeline frames: "
                    + lostFrames.describe("frames"));
            BenchLog.log(when + " frames lost (old pipeline + missing in the gap): " + lostTotal.describe("frames") + " | missing in the gap: "
                    + gapFrames.describe("frames"));
            BenchLog.log(when + " frame period ms (between switches) ball: " + periodBallMs.describe("ms") + " | tag: " + periodTagMs.describe("ms"));
            BenchLog.log(when + " pipelineSwitch call ms (how long it blocked the calling thread; blocking POST): " + callMs.describe("ms"));
            BenchLog.log(when + " updateRobotOrientation call ms: " + orientMs.describe("ms") + ", IMU yaw unreadable " + yawUnreadable + "x");
        }
        BenchLog.log(when + " " + camName + " stream: " + stream.withStats(new CameraStream.StatsReader<String>() {
            @Override
            public String read(StreamStats st) {
                return st.describe(now);
            }
        }) + ", " + stream.latencies());
    }

    /** The expected tag with the biggest area (or tag {@code id} if not -1); null if none is in view. */
    private static LLResultTypes.FiducialResult pickTag(LLResult r, int id) {
        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int fid = f.getFiducialId();
            boolean wanted = id >= 0 ? fid == id : fid >= firstTagId() && fid <= lastTagId();
            if (wanted && (best == null || f.getTargetArea() > best.getTargetArea())) {
                best = f;
            }
        }
        return best;
    }

    /** Lowest tag ID on the HIVE cells (FieldGeometry). */
    private static int firstTagId() {
        return Math.min(Math.min(FieldGeometry.RED_REAR_BASE_TAG_ID, FieldGeometry.RED_AUDIENCE_BASE_TAG_ID),
                Math.min(FieldGeometry.BLUE_AUDIENCE_BASE_TAG_ID, FieldGeometry.BLUE_REAR_BASE_TAG_ID));
    }

    /** Highest tag ID on the HIVE cells (FieldGeometry). */
    private static int lastTagId() {
        return Math.max(Math.max(FieldGeometry.RED_REAR_BASE_TAG_ID, FieldGeometry.RED_AUDIENCE_BASE_TAG_ID),
                Math.max(FieldGeometry.BLUE_AUDIENCE_BASE_TAG_ID, FieldGeometry.BLUE_REAR_BASE_TAG_ID)) + FieldGeometry.TAGS_PER_CLUSTER - 1;
    }

    /** Distance from the origin of a pose (m); NaN if missing or all zero (the SDK's "no pose"). */
    private static double length(Pose3D p) {
        if (p == null || p.getPosition() == null) {
            return Double.NaN;
        }
        Position m = p.getPosition().toUnit(DistanceUnit.METER);
        if (m.x == 0 && m.y == 0 && m.z == 0) {
            return Double.NaN;
        }
        return Math.sqrt(m.x * m.x + m.y * m.y + m.z * m.z);
    }

    /** {x (m), y (m), yaw (deg)} of a robot pose; NaN if missing or all zero (no field map, or not solved). */
    private static double[] xyYaw(Pose3D p) {
        double[] none = {Double.NaN, Double.NaN, Double.NaN};
        if (Double.isNaN(length(p))) {
            return none;
        }
        Position m = p.getPosition().toUnit(DistanceUnit.METER);
        return new double[]{m.x, m.y, p.getOrientation().getYaw(AngleUnit.DEGREES)};
    }

    /** Frame key of a result: the camera's ts, or the hub clock when ts is missing; NaN with no result. */
    private static double frameKey(LLResult r) {
        if (r == null) {
            return Double.NaN;
        }
        double ts = r.getTimestamp();
        return ts != 0 ? ts : r.getControlHubTimeStamp();
    }

    /** "85/120/140" (median/p95/max, whole numbers) for the screen, or "-". */
    private static String medP95Max(SwitchStats st) {
        return st.count() == 0 ? "-" : String.format(Locale.ROOT, "%.0f/%.0f/%.0f", st.median(), st.p95(), st.max());
    }

    /** A number for the log (1 decimal), or "?" if unknown. */
    private static String num(double v) {
        return Double.isNaN(v) ? "?" : String.format(Locale.ROOT, "%.1f", v);
    }

    /** "2 m" (straight on) or "1.6 m x 30 deg" (REAR). */
    private String markText(PoseRecord r) {
        return grid.columns() > 1 ? String.format(Locale.ROOT, "%.1f m x %.0f deg", r.tapeM, r.angleDeg) : String.format(Locale.ROOT, "%.0f m", r.tapeM);
    }

    /**
     * {long side, short side, 1 if from the corners else 0} of a tag in the picture (px): from its 4 corners ("pts") when the
     * result has them, else estimated from ta and TAG_PICTURE_WIDTH_PX x TAG_PICTURE_HEIGHT_PX.
     */
    private static double[] tagPixels(LLResultTypes.FiducialResult f) {
        List<List<Double>> pts = f.getTargetCorners();
        if (pts != null && pts.size() == 4) {
            double[] xs = new double[4];
            double[] ys = new double[4];
            for (int i = 0; i < 4; i++) {
                xs[i] = pts.get(i).get(0);
                ys[i] = pts.get(i).get(1);
            }
            double[] sides = TagPixels.fromCorners(xs, ys);
            if (sides != null) {
                return new double[]{sides[0], sides[1], 1};
            }
        }
        double side = TagPixels.fromArea(f.getTargetArea(), DiagnosticsSettings.Bench.TAG_PICTURE_WIDTH_PX,
                DiagnosticsSettings.Bench.TAG_PICTURE_HEIGHT_PX);
        return new double[]{side, side, 0};
    }

    /** {x, y, z} (m) of a pose; NaN if missing or all zero. */
    private static double[] xyz(Pose3D p) {
        if (Double.isNaN(length(p))) {
            return new double[]{Double.NaN, Double.NaN, Double.NaN};
        }
        Position m = p.getPosition().toUnit(DistanceUnit.METER);
        return new double[]{m.x, m.y, m.z};
    }

    private static String mm(double v) {
        return Double.isNaN(v) ? "none" : String.format(Locale.ROOT, "%+.0f mm", v);
    }

    private static double wrapDeg(double deg) {
        double d = deg % FULL_TURN_DEG;
        if (d > HALF_TURN_DEG) {
            d -= FULL_TURN_DEG;
        } else if (d <= -HALF_TURN_DEG) {
            d += FULL_TURN_DEG;
        }
        return d;
    }

    private static long samplePeriodMs() {
        return Math.max(1L, Math.round(MS_PER_SEC / DiagnosticsSettings.Bench.SAMPLE_HZ));
    }

    private void sleepUntil(long endNanos) throws InterruptedException {
        while (System.nanoTime() < endNanos && !worker.stopped()) {
            Thread.sleep(samplePeriodMs());
        }
    }

    private static double msSince(long t0) {
        return (System.nanoTime() - t0) / NANOS_PER_MS;
    }

    @Override
    public void stop() {
        double now = CameraStream.nowSec();
        if (playing && ll != null && !refused && mode.switches && !switchDone) {
            BenchLog.log(String.format(Locale.ROOT, "STOPPED EARLY (INCOMPLETE) at switch %d of %d, %.1f s after PLAY", switchNumber,
                    DiagnosticsSettings.Bench.SWITCHES, now - playSec));
            logSwitchSummary("STOPPED EARLY", now);
        }
        if (worker != null) {
            worker.stop(DiagnosticsSettings.Bench.STOP_WAIT_MS);
        }
        if (watch != null) {
            watch.stop(DiagnosticsSettings.Bench.STOP_WAIT_MS);
        }
        if (stream != null) {
            stream.stop();   // also stops the SDK poller, as LimelightVision does at STOP
        }
        PoseGrid g = grid;
        if (playing && g != null && g.columns() > 1 && g.recorded() > 0) {
            synchronized (lock) {
                logRearTable("REAR FINAL");
            }
        }
        if (lastRequested >= 0 && lastRequested != DiagnosticsSettings.Bench.TAG_PIPELINE) {
            BenchLog.log("camera left on pipe " + lastRequested + "; the match code selects pipe " + HardwareNames.PIPELINE_INDEX + " at INIT");
        }
        BenchLog.log("STOP: threads ended; nothing on the hub was changed");
    }
}
