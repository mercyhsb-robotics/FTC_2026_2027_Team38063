package org.firstinspires.ftc.teamcode.opmodes.bench;

import java.net.InetAddress;
import java.util.Arrays;
import java.util.Locale;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.SerialNumber;

import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.bench.BenchNet;
import org.firstinspires.ftc.teamcode.logic.bench.DetectionMark;
import org.firstinspires.ftc.teamcode.logic.bench.Ll1Guard;
import org.firstinspires.ftc.teamcode.logic.bench.LlPythonUnpacker;
import org.firstinspires.ftc.teamcode.logic.bench.LoopTimes;
import org.firstinspires.ftc.teamcode.logic.bench.PythonLengthSweep;
import org.firstinspires.ftc.teamcode.logic.bench.ResultsJson;
import org.firstinspires.ftc.teamcode.logic.bench.StreamStats;
import org.firstinspires.ftc.teamcode.logic.bench.StreamVerdict;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;

/**
 * FL-CP-2 shop bench test: the rear-camera Python SnapScript ({@code limelight/snapscript/biobuzz_rear_balls.py}) on one
 * Limelight 3A (PYTHON_CAMERA: LL #2, or LL #1 "limelight" only with ALLOW_LL1_PIPELINE_CHANGES; else FAIL at INIT and no
 * request is sent), in pipeline slot PYTHON_PIPELINE.
 * <ul>
 * <li>INIT (worker): once the camera answers, switch to the Python pipeline and send the script its inputs (the FLOWER box,
 * length test off). The screen already shows what the script finds, so the camera can be aimed.</li>
 * <li>PLAY, first the length-cap sweep (worker): for N in PY_SWEEP_LENGTHS the script is asked (llrobot[4] = N) to answer with
 * exactly N numbers 0, 1, 2, ...; the length that arrives is recorded twice: in the camera's /results JSON (our own GET) and in
 * the SDK's getPythonOutput() (which pads or cuts to 32 in SDK 12.0). Result: the cap, or "no cap up to 512".</li>
 * <li>Then the measuring run: fps (new frames a second by the result's ts), latency = capture + targeting + staleness of each
 * new SDK frame (median/p90), the script's own procMs from the array, the unpacked counts and the nearest detections.</li>
 * <li>Distance marks: D-pad up/down picks 1/2/3/4 m (PY_MARK_M), A records PY_MARK_FRAMES frames and logs, per kind of target,
 * how often it was found and its size (wPx), so the detection range can be written down.</li>
 * </ul>
 * PASS needs: an array of 98 numbers arrives whole (sweep), at least PY_MIN_FPS, latency p90 at or below PY_MAX_LATENCY_MS, and
 * at most PY_MAX_BAD_ARRAYS bad arrays. Every blocking call (pipelineSwitch, updatePythonInputs, our GETs) runs on the "python"
 * worker thread, never in loop(); the SDK frames are read by the CameraStream thread (non-blocking). Both stop in stop(); an SDK
 * POST already in flight cannot be cancelled (see BenchWorker), so the worker checks stopped() after each one. No motors or
 * servos; nothing on the hub is changed. Log: tag "LLBench" (see BenchLog).
 */
@TeleOp(name = "Bench: Python Pipeline (FL-CP-2)", group = "Bench")
public class LimelightPythonBench extends OpMode {
    /** Nanoseconds in one millisecond. */
    private static final double NANOS_PER_MS = 1e6;
    /** Milliseconds in one second. */
    private static final double MS_PER_SEC = 1000.0;
    /** How often the worker looks whether the camera is connected (ms). */
    private static final long INIT_WAIT_MS = 50;
    /** Serial number given to an LL #2 built with the SDK constructor (only shown by getConnectionInfo()). */
    private static final String LL2_CTOR_SERIAL = "EthernetOverUsb:unknown:0.0.0.0";
    /** Share of the latencies at or below the p90. */
    private static final double P90 = 0.9;
    /** Nearest detections shown on the screen (all are in the mark log lines). */
    private static final int SCREEN_NEAREST = 3;
    /** Characters of a reply body copied into the log. */
    private static final int LOG_BODY_CHARS = 200;
    /** Characters of an error shown on the Driver Station screen. */
    private static final int SCREEN_CHARS = 40;
    /** The SDK's getPythonOutput() length in SDK 12.0 (LLResult source: a new double[32], padded or cut). */
    private static final int SDK_PYTHON_LENGTH = 32;

    private Limelight3A ll;
    private String camName = "LL1";
    private String camIp = "";
    private CameraStream stream;
    private LlHttp.Getter getter;
    private BenchWorker worker;   // "python": every blocking camera call, in order
    private String problem = "";

    private final ButtonPress upPress = new ButtonPress();
    private final ButtonPress downPress = new ButtonPress();
    private final ButtonPress aPress = new ButtonPress();
    private volatile boolean playing;
    private volatile String phase = "INIT";
    private volatile boolean switched;            // the worker switched the camera to the Python pipeline
    private volatile int lastLengthSent;          // length test last sent (0 = off)
    private volatile int ownPipe = -1;            // pipeline of the last own GET
    private volatile String ownGetNote = "no GET yet";

    // Numbers of the measuring run (under lock): the stream thread adds latencies, the worker adds arrays.
    private final Object lock = new Object();
    private final LoopTimes latencyMs = LoopTimes.standard();
    private final LoopTimes captureMs = LoopTimes.standard();
    private final LoopTimes targetingMs = LoopTimes.standard();
    private final LoopTimes staleMs = LoopTimes.standard();
    private final LoopTimes procMs = LoopTimes.standard();
    private final LoopTimes getMs = LoopTimes.standard();
    private long goodArrays;
    private long badArrays;
    private String lastBad = "";
    private volatile boolean measuring;
    private double measureStartSec;
    private volatile double nextLogSec;

    // The worker's view.
    private volatile LlPythonUnpacker.Frame latest;   // last good array (immutable)
    private volatile PythonLengthSweep sweep;          // set at PLAY
    private volatile String sweepResult = "";          // "" until the sweep is done
    private volatile String sweepProblem = "";
    private double lastOwnTs = Double.NaN;             // worker only
    private boolean tsMissingLogged;                    // worker only
    private String lastGetError = "";                   // worker only

    // Distance marks (loop asks, worker records; table under lock).
    private volatile int markIndex = 1;
    private volatile int markAsked = -1;
    private volatile String recording = "";
    private final DetectionMark[] marks = new DetectionMark[DiagnosticsSettings.Bench.PY_MARK_M.length];
    private volatile String lastMark = "";

    @Override
    public void init() {
        BenchLog.start("Bench: Python Pipeline (FL-CP-2) INIT");
        BenchLog.log(String.format(Locale.ROOT, "settings: camera LL%d, python pipe %d, own GET %.0f Hz, pass >= %.0f fps, latency p90 <= %.0f ms,"
                        + " bad arrays <= %d, min frames %d, sweep %s (timeout %d ms, skip %d, confirm %d), marks %s m x %d frames,"
                        + " flower box %.1f,%.1f to %.1f,%.1f deg, poll %d Hz, sample %d Hz",
                DiagnosticsSettings.Bench.PYTHON_CAMERA, DiagnosticsSettings.Bench.PYTHON_PIPELINE, DiagnosticsSettings.Bench.PY_GET_HZ,
                DiagnosticsSettings.Bench.PY_MIN_FPS, DiagnosticsSettings.Bench.PY_MAX_LATENCY_MS, DiagnosticsSettings.Bench.PY_MAX_BAD_ARRAYS,
                DiagnosticsSettings.Bench.PY_MIN_FRAMES, Arrays.toString(DiagnosticsSettings.Bench.PY_SWEEP_LENGTHS),
                DiagnosticsSettings.Bench.PY_SWEEP_TIMEOUT_MS, DiagnosticsSettings.Bench.PY_SWEEP_SKIP_FRAMES,
                DiagnosticsSettings.Bench.PY_SWEEP_CONFIRM_FRAMES, Arrays.toString(DiagnosticsSettings.Bench.PY_MARK_M),
                DiagnosticsSettings.Bench.PY_MARK_FRAMES, DiagnosticsSettings.Bench.PY_FLOWER_TX0_DEG, DiagnosticsSettings.Bench.PY_FLOWER_TY0_DEG,
                DiagnosticsSettings.Bench.PY_FLOWER_TX1_DEG, DiagnosticsSettings.Bench.PY_FLOWER_TY1_DEG, DiagnosticsSettings.Bench.POLL_HZ,
                DiagnosticsSettings.Bench.SAMPLE_HZ));
        BenchLog.log("llpython layout v" + LlPythonUnpacker.VERSION + ", " + LlPythonUnpacker.LENGTH + " numbers; SDK getPythonOutput() gives "
                + SDK_PYTHON_LENGTH + " (pads or cuts), so the whole array is read from our own GET of /results (PythonOut)");
        if (DiagnosticsSettings.Bench.PYTHON_PIPELINE == HardwareNames.PIPELINE_INDEX) {
            BenchLog.log("WARNING: PYTHON_PIPELINE = the match tag pipeline " + HardwareNames.PIPELINE_INDEX);
        }
        boolean second = DiagnosticsSettings.Bench.PYTHON_CAMERA == 2;
        camName = second ? "LL2" : "LL1";
        camIp = second ? DiagnosticsSettings.Bench.LL2_IP : DiagnosticsSettings.Bench.LL1_IP;
        String refused = Ll1Guard.refusal(second ? 2 : 1, true, DiagnosticsSettings.Bench.ALLOW_LL1_PIPELINE_CHANGES);
        if (!refused.isEmpty()) {
            problem = Ll1Guard.SCREEN_TEXT;
            BenchLog.log("RESULT FAIL: " + refused);
            return;
        }
        try {
            String method = "hw:" + (second ? DiagnosticsSettings.Bench.LL2_DEVICE_NAME : HardwareNames.LIMELIGHT);
            if (!second) {
                ll = hardwareMap.get(Limelight3A.class, HardwareNames.LIMELIGHT);
            } else {
                ll = hardwareMap.tryGet(Limelight3A.class, DiagnosticsSettings.Bench.LL2_DEVICE_NAME);
                if (ll == null) {
                    // Not configured: the SDK class at LL2_IP, polled with plain routing. No socket is opened here.
                    ll = new Limelight3A(SerialNumber.fromString(LL2_CTOR_SERIAL), "LL2 bench", InetAddress.getByName(camIp));
                    method = "a+ctor " + camIp;
                }
            }
            stream = CameraStream.ofDevice(camName, method, ll);   // starts the poller at POLL_HZ
            stream.setFrameListener(new CameraStream.FrameListener() {
                @Override
                public void onNewFrame(LLResult r) {
                    addLatency(r);
                }
            });
            stream.startSampling();
            BenchLog.log(camName + ": " + method + ", " + ll.getConnectionInfo() + "; polling; own GET at " + camIp + ":"
                    + DiagnosticsSettings.Bench.LL2_PORT + " (VERIFY the IP setting)");
        } catch (Throwable e) {
            ll = null;
            problem = second ? "LL #2 not set up (" + BenchNet.describe(e) + ")" : "no '" + HardwareNames.LIMELIGHT + "' in the configuration";
            BenchLog.log(camName + ": " + problem + ": " + BenchNet.describe(e));
            return;
        }
        getter = LlHttp.direct(camIp, DiagnosticsSettings.Bench.LL2_PORT);
        worker = new BenchWorker("python");
        worker.submit(new Runnable() {
            @Override
            public void run() {
                workerMain();
            }
        });
    }

    @Override
    public void init_loop() {
        pickMark();
        line("FL-CP-2 Python Pipeline, no motors");
        if (ll == null) {
            data("FAIL", problem);
            return;
        }
        data(camName, stream.status() + "  " + phase);
        data("Own GET", ownGetNote);
        showSeen();
        line("PLAY: length sweep, then fps/latency");
        line("D-pad + A: marks");
        line("Log tag LLBench; changes nothing");
    }

    @Override
    public void start() {
        playing = true;
        BenchLog.start("Bench: Python Pipeline (FL-CP-2) PLAY");
        if (ll == null) {
            BenchLog.log("RESULT FAIL: " + problem);
        }
    }

    @Override
    public void loop() {
        if (ll == null) {
            data("FAIL", problem);
            return;
        }
        double now = CameraStream.nowSec();
        pickMark();
        if (aPress.pressed(gamepad1.a) && measuring && recording.isEmpty()) {
            markAsked = markIndex;
        }
        String[] lines = verdictLines(now);
        line(lines[0]);
        data("Sweep", lines[1]);
        data("Rate", lines[2]);
        data("Latency", lines[3]);
        data("Script", lines[4]);
        showSeen();
        data("Mark", recording.isEmpty() ? String.format(Locale.ROOT, "%.0f m (D-pad)  A = record %d",
                DiagnosticsSettings.Bench.PY_MARK_M[markIndex], DiagnosticsSettings.Bench.PY_MARK_FRAMES) : recording);
        if (!lastMark.isEmpty()) {
            line(lastMark);
        }
        if (!stream.connected()) {
            data(camName, "NOT CONNECTED");
        }
        if (measuring && now >= nextLogSec) {
            nextLogSec = now + DiagnosticsSettings.Bench.LOG_EVERY_SEC;
            logSummary("SUMMARY", now);
        }
    }

    private void pickMark() {
        int last = DiagnosticsSettings.Bench.PY_MARK_M.length - 1;
        if (upPress.pressed(gamepad1.dpad_up)) {
            markIndex = Math.min(last, markIndex + 1);
        }
        if (downPress.pressed(gamepad1.dpad_down)) {
            markIndex = Math.max(0, markIndex - 1);
        }
    }

    /** The counts of the last good array and the nearest few detections. */
    private void showSeen() {
        LlPythonUnpacker.Frame f = latest;
        if (f == null) {
            data("Seen", "no good array yet (pipe " + ownPipe + ")");
            return;
        }
        data("Seen", String.format(Locale.ROOT, "P %d R %d B %d Sr %d Sb %d  flower %.0f px %.0f blobs",
                f.count(LlPythonUnpacker.POLLEN), f.count(LlPythonUnpacker.NECTAR_RED), f.count(LlPythonUnpacker.NECTAR_BLUE),
                f.signCount(LlPythonUnpacker.SIGN_RED), f.signCount(LlPythonUnpacker.SIGN_BLUE), f.flowerColoredPx, f.flowerBlobs));
        for (int i = 0; i < Math.min(SCREEN_NEAREST, f.balls.size()); i++) {
            line(" " + f.balls.get(i).describe());
        }
    }

    /** {first line, sweep, rate, latency, script}: each PASS/FAIL/RUNNING; the first is the overall result. */
    private String[] verdictLines(final double now) {
        String sweepLine;
        PythonLengthSweep s = sweep;
        if (!sweepResult.isEmpty()) {
            sweepLine = (sweepProblem.isEmpty() ? "PASS " : "FAIL ") + sweepResult;
        } else if (s != null) {
            sweepLine = String.format(Locale.ROOT, "RUNNING %d/%d (N %d)", Math.min(s.step() + 1, s.steps()), s.steps(), s.asked());
        } else {
            sweepLine = "RUNNING (waiting for camera)";
        }
        final int need = DiagnosticsSettings.Bench.PY_MIN_FRAMES;
        double[] rate = stream.withStats(new CameraStream.StatsReader<double[]>() {
            @Override
            public double[] read(StreamStats st) {
                return new double[]{st.frames(), st.rateHz(now), st.dropouts(now)};
            }
        });
        boolean enough = measuring && rate[0] >= need;
        String rateProblem = rate[1] < DiagnosticsSettings.Bench.PY_MIN_FPS
                ? String.format(Locale.ROOT, "%.1f fps < %.0f", rate[1], DiagnosticsSettings.Bench.PY_MIN_FPS) : "";
        String rateLine = !measuring ? "RUNNING (after the sweep)" : String.format(Locale.ROOT, "%s %.1f fps (min %.0f)  drop %d",
                !enough ? "RUNNING" : rateProblem.isEmpty() ? "PASS" : "FAIL", rate[1], DiagnosticsSettings.Bench.PY_MIN_FPS, (int) rate[2]);
        String latProblem;
        String latLine;
        String arrayProblem;
        String scriptLine;
        synchronized (lock) {
            double p90 = latencyMs.percentile(P90);
            latProblem = p90 > DiagnosticsSettings.Bench.PY_MAX_LATENCY_MS
                    ? String.format(Locale.ROOT, "latency p90 %.0f ms > %.0f", p90, DiagnosticsSettings.Bench.PY_MAX_LATENCY_MS) : "";
            latLine = latencyMs.count() == 0 ? "RUNNING" : String.format(Locale.ROOT, "%s %.0f/%.0f ms med/p90 (max %.0f)",
                    !enough ? "RUNNING" : latProblem.isEmpty() ? "PASS" : "FAIL", latencyMs.median(), p90, DiagnosticsSettings.Bench.PY_MAX_LATENCY_MS);
            arrayProblem = goodArrays == 0 ? "no good array" : badArrays > DiagnosticsSettings.Bench.PY_MAX_BAD_ARRAYS
                    ? badArrays + " bad arrays (" + lastBad + ")" : "";
            scriptLine = String.format(Locale.ROOT, "%s proc %.0f/%.0f ms med/p90  ok %d bad %d", !measuring || !enough ? "RUNNING"
                    : arrayProblem.isEmpty() ? "PASS" : "FAIL", procMs.median(), procMs.percentile(P90), goodArrays, badArrays);
        }
        String first;
        if (sweepResult.isEmpty()) {
            first = "RUNNING length sweep";
        } else if (!enough) {
            first = String.format(Locale.ROOT, "RUNNING measuring %d/%d frames", (int) rate[0], need);
        } else {
            first = StreamVerdict.verdict(new String[]{"sweep", "rate", "latency", "arrays"},
                    new String[]{sweepProblem, rateProblem, latProblem, arrayProblem});
        }
        return new String[]{first, sweepLine, rateLine, latLine, scriptLine};
    }

    // ------------------------------------------------------------------------------------------------ stream thread

    /** Each new SDK frame while measuring: capture + targeting + staleness (ms). Non-blocking. */
    private void addLatency(LLResult r) {
        if (!measuring) {
            return;
        }
        double cl = r.getCaptureLatency();
        double tl = r.getTargetingLatency();
        double stale = r.getStaleness();
        synchronized (lock) {
            captureMs.add(cl);
            targetingMs.add(tl);
            staleMs.add(stale);
            latencyMs.add(cl + tl + stale);
        }
    }

    // ------------------------------------------------------------------------------------------------ worker thread

    /** INIT: switch and inputs, then poll for the screen; PLAY: the sweep, then the measuring run and the marks. */
    private void workerMain() {
        try {
            while (!ll.isConnected() && !worker.stopped()) {
                phase = "waiting for camera";
                Thread.sleep(INIT_WAIT_MS);
            }
            if (worker.stopped()) {
                return;
            }
            long t0 = System.nanoTime();
            worker.sdkPost("pipelineSwitch(" + DiagnosticsSettings.Bench.PYTHON_PIPELINE + ")");
            boolean ok = ll.pipelineSwitch(DiagnosticsSettings.Bench.PYTHON_PIPELINE);   // blocking HTTP POST
            worker.sdkPost(null);
            switched = true;
            phase = ok ? "python pipe " + DiagnosticsSettings.Bench.PYTHON_PIPELINE : "pipe switch FAILED";
            BenchLog.log(String.format(Locale.ROOT, "INIT switch to python pipe %d: %s in %.1f ms", DiagnosticsSettings.Bench.PYTHON_PIPELINE,
                    ok ? "ok" : "FAILED", msSince(t0)));
            if (worker.stopped()) {
                return;   // STOP came during the POST: no further camera call
            }
            sendInputs(0);
            while (!playing && !worker.stopped()) {
                consume(pollOnce());
                sleepPeriod();
            }
            if (worker.stopped()) {
                return;
            }
            runSweep();
            if (worker.stopped()) {
                return;
            }
            sendInputs(0);
            if (worker.stopped()) {
                return;
            }
            waitForGoodArray();
            startMeasuring();
            while (!worker.stopped()) {
                int m = markAsked;
                if (m >= 0) {
                    markAsked = -1;
                    recordMark(m);
                    continue;
                }
                consume(pollOnce());
                sleepPeriod();
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();   // STOP
        }
    }

    /** The length-cap sweep: one request per length, then new frames until the step is decided or times out. */
    private void runSweep() throws InterruptedException {
        PythonLengthSweep s = new PythonLengthSweep(DiagnosticsSettings.Bench.PY_SWEEP_LENGTHS, DiagnosticsSettings.Bench.PY_SWEEP_SKIP_FRAMES,
                DiagnosticsSettings.Bench.PY_SWEEP_CONFIRM_FRAMES);
        sweep = s;
        phase = "sweep";
        BenchLog.log("SWEEP start: llrobot[" + LlPythonUnpacker.LENGTH_TEST_INPUT + "] = N, the script answers 0, 1, 2, ... N-1");
        while (!s.done() && !worker.stopped()) {
            int step = s.step();
            int n = s.asked();
            boolean sent = sendInputs(n);
            if (worker.stopped()) {
                return;   // STOP came during the POST: no further camera call
            }
            s.begin();
            long deadline = System.nanoTime() + (long) (DiagnosticsSettings.Bench.PY_SWEEP_TIMEOUT_MS * NANOS_PER_MS);
            boolean decided = false;
            while (!decided && System.nanoTime() < deadline && !worker.stopped()) {
                double[] out = pollOnce();
                if (out != null) {
                    decided = s.offer(out, sdkRamp());
                }
                if (!decided) {
                    sleepPeriod();
                }
            }
            if (worker.stopped()) {
                return;
            }
            if (!decided) {
                s.timeout();
            }
            BenchLog.log("SWEEP " + s.line(step) + (sent ? "" : " (updatePythonInputs FAILED)"));
        }
        sweepProblem = s.problem(LlPythonUnpacker.LENGTH);
        sweepResult = String.format(Locale.ROOT, "%s (SDK %d)", s.capText(), s.longestSdk());
        BenchLog.log("SWEEP RESULT camera JSON: " + s.capText() + "; longest whole " + s.longestJson() + "; " + LlPythonUnpacker.LENGTH
                + " fits: " + (sweepProblem.isEmpty() ? "yes" : "NO (" + sweepProblem + ")"));
        BenchLog.log("SWEEP RESULT SDK getPythonOutput(): longest ramp " + s.longestSdk() + " (SDK 12.0 pads or cuts to " + SDK_PYTHON_LENGTH
                + "; a " + LlPythonUnpacker.LENGTH + "-number layout needs the /results JSON, or a layout of " + SDK_PYTHON_LENGTH + " or less)");
    }

    /** After the sweep: wait (at most PY_SWEEP_TIMEOUT_MS) for the first good array, so the run does not start on a ramp. */
    private void waitForGoodArray() throws InterruptedException {
        long deadline = System.nanoTime() + (long) (DiagnosticsSettings.Bench.PY_SWEEP_TIMEOUT_MS * NANOS_PER_MS);
        while (System.nanoTime() < deadline && !worker.stopped()) {
            double[] out = pollOnce();
            if (out != null && consume(out)) {
                return;
            }
            sleepPeriod();
        }
        BenchLog.log("no good array within " + DiagnosticsSettings.Bench.PY_SWEEP_TIMEOUT_MS + " ms after the sweep (pipe " + ownPipe + ")");
    }

    /** Clears the run numbers and starts counting frames, latency and arrays. */
    private void startMeasuring() {
        double now = CameraStream.nowSec();
        synchronized (lock) {
            latencyMs.reset();
            captureMs.reset();
            targetingMs.reset();
            staleMs.reset();
            procMs.reset();
            getMs.reset();
            goodArrays = 0;
            badArrays = 0;
            lastBad = "";
            measureStartSec = now;
        }
        stream.startCounting(now);
        nextLogSec = now + DiagnosticsSettings.Bench.LOG_EVERY_SEC;
        measuring = true;
        phase = "measuring";
        BenchLog.log("MEASURE start (after the sweep): fps, latency, script time, arrays");
    }

    /** A distance mark: PY_MARK_FRAMES good arrays (at most PY_MARK_TIMEOUT_SEC), then one log line per kind of target. */
    private void recordMark(int index) throws InterruptedException {
        double m = DiagnosticsSettings.Bench.PY_MARK_M[index];
        DetectionMark mark = new DetectionMark(m);
        long deadline = System.nanoTime() + (long) (DiagnosticsSettings.Bench.PY_MARK_TIMEOUT_SEC * MS_PER_SEC * NANOS_PER_MS);
        while (mark.frames() < DiagnosticsSettings.Bench.PY_MARK_FRAMES && System.nanoTime() < deadline && !worker.stopped()) {
            recording = String.format(Locale.ROOT, "RECORDING %.0f m %d/%d", m, mark.frames(), DiagnosticsSettings.Bench.PY_MARK_FRAMES);
            double[] out = pollOnce();
            if (out != null) {
                consume(out);
                mark.add(LlPythonUnpacker.unpack(out));
            }
            sleepPeriod();
        }
        if (worker.stopped()) {
            return;
        }
        BenchLog.log(String.format(Locale.ROOT, "MARK %.1f m: %d good frames%s", m, mark.frames(),
                mark.frames() < DiagnosticsSettings.Bench.PY_MARK_FRAMES ? " (TIMEOUT)" : ""));
        for (int k = 0; k < DetectionMark.KINDS; k++) {
            BenchLog.log("MARK " + mark.line(k));
        }
        synchronized (lock) {
            marks[index] = mark;
            logMarkTable("PY TABLE");
        }
        lastMark = mark.shortText();
        recording = "";
    }

    /** One line per recorded mark (caller holds the lock). */
    private void logMarkTable(String head) {
        for (DetectionMark mk : marks) {
            if (mk != null) {
                BenchLog.log(head + " " + mk.shortText());
            }
        }
    }

    /**
     * One GET of /results. Returns the PythonOut numbers of a NEW frame (by ts; an empty array when the reply has none), or null
     * when the GET failed or the frame was seen before.
     */
    private double[] pollOnce() {
        int timeout = DiagnosticsSettings.Bench.POLL_TIMEOUT_MS;
        LlHttp.Result res = getter.get("/results", timeout, timeout, worker);
        if (!res.ok() || !ResultsJson.looksLikeObject(res.body)) {
            String why = res.code < 0 ? res.error : "HTTP " + res.code + (res.ok() ? " not JSON" : "");
            if (!why.equals(lastGetError)) {   // only when the error changes, so the log stays short
                BenchLog.log("own GET " + camIp + ": " + res.describe() + (res.ok() ? " " + BenchNet.clip(res.body, LOG_BODY_CHARS) : ""));
            }
            lastGetError = why;
            ownGetNote = camIp + " FAIL " + BenchNet.clip(why, SCREEN_CHARS);
            return null;
        }
        if (!lastGetError.isEmpty()) {
            BenchLog.log("own GET " + camIp + ": ok again");
            lastGetError = "";
        }
        ownGetNote = camIp + " ok";
        double pid = ResultsJson.number(res.body, "pID");
        ownPipe = Double.isNaN(pid) ? -1 : (int) pid;
        if (measuring) {
            synchronized (lock) {
                getMs.add(res.ms);
            }
        }
        double ts = ResultsJson.number(res.body, "ts");
        if (Double.isNaN(ts) || ts == 0) {
            if (!tsMissingLogged) {
                tsMissingLogged = true;
                BenchLog.log("own GET: reply has no ts; every reply counts as a new frame: " + BenchNet.clip(res.body, LOG_BODY_CHARS));
            }
        } else if (ts == lastOwnTs) {
            return null;
        }
        lastOwnTs = ts;
        double[] out = ResultsJson.numbers(res.body, "PythonOut");
        return out == null ? new double[0] : out;
    }

    /** Unpacks one new array: the screen's latest, and (while measuring) the good and bad counts. True if it was good. */
    private boolean consume(double[] out) {
        if (out == null) {
            return false;
        }
        LlPythonUnpacker.Frame f = LlPythonUnpacker.unpack(out);
        if (f.ok()) {
            latest = f;
        }
        if (!measuring) {
            return f.ok();
        }
        synchronized (lock) {
            if (f.ok()) {
                goodArrays++;
                procMs.add(f.procMs);
            } else {
                badArrays++;
                String why = f.problem + ", pipe " + ownPipe;
                if (!why.equals(lastBad)) {
                    BenchLog.log("BAD array: " + why);
                }
                lastBad = why;
            }
        }
        return f.ok();
    }

    /** The SnapScript inputs: the FLOWER box and the length test (0 = off). Blocking POST. True if the camera took them. */
    private boolean sendInputs(int lengthTest) {
        double[] in = LlPythonUnpacker.inputs(DiagnosticsSettings.Bench.PY_FLOWER_TX0_DEG, DiagnosticsSettings.Bench.PY_FLOWER_TY0_DEG,
                DiagnosticsSettings.Bench.PY_FLOWER_TX1_DEG, DiagnosticsSettings.Bench.PY_FLOWER_TY1_DEG, lengthTest);
        long t0 = System.nanoTime();
        boolean ok;
        worker.sdkPost("updatePythonInputs");
        try {
            ok = ll.updatePythonInputs(in);
        } catch (RuntimeException e) {
            ok = false;
            BenchLog.log("updatePythonInputs: " + BenchNet.describe(e));
        } finally {
            worker.sdkPost(null);
        }
        lastLengthSent = lengthTest;
        BenchLog.log(String.format(Locale.ROOT, "inputs %s: %s in %.1f ms", Arrays.toString(in), ok ? "ok" : "FAILED", msSince(t0)));
        return ok;
    }

    /** Ramp length of the SDK's getPythonOutput() now (non-blocking); 0 with no result. */
    private int sdkRamp() {
        LLResult r = ll.getLatestResult();
        return r == null ? 0 : LlPythonUnpacker.rampLength(r.getPythonOutput());
    }

    private void sleepPeriod() throws InterruptedException {
        Thread.sleep(Math.max(1L, Math.round(MS_PER_SEC / DiagnosticsSettings.Bench.PY_GET_HZ)));
    }

    private static double msSince(long t0) {
        return (System.nanoTime() - t0) / NANOS_PER_MS;
    }

    // ------------------------------------------------------------------------------------------------ log

    /** The run numbers in one log line, plus the verdict. */
    private void logSummary(String head, final double now) {
        String st = stream.withStats(new CameraStream.StatsReader<String>() {
            @Override
            public String read(StreamStats s) {
                return s.describe(now);
            }
        });
        synchronized (lock) {
            BenchLog.log(String.format(Locale.ROOT, "%s t=%.1f s | stream %s | latency %s p90 %.2f | capture %s | targeting %s | stale %s"
                            + " | script %s | own GET %s | arrays ok %d bad %d%s", head, now - measureStartSec, st, latencyMs.describe(),
                    latencyMs.percentile(P90), captureMs.describe(), targetingMs.describe(), staleMs.describe(), procMs.describe(),
                    getMs.describe(), goodArrays, badArrays, lastBad.isEmpty() ? "" : " (last bad: " + lastBad + ")"));
        }
        BenchLog.log(head + " RESULT " + verdictLines(now)[0]);
    }

    @Override
    public void stop() {
        double now = CameraStream.nowSec();
        if (playing && ll != null) {
            if (sweepResult.isEmpty()) {
                BenchLog.log("STOPPED EARLY (INCOMPLETE) during the length sweep");
            }
            if (measuring) {
                logSummary("END", now);
            }
        }
        if (worker != null) {
            worker.stop(DiagnosticsSettings.Bench.STOP_WAIT_MS);
        }
        if (stream != null) {
            stream.setFrameListener(null);
            stream.stop();   // also stops the SDK poller, as LimelightVision does at STOP
        }
        synchronized (lock) {
            logMarkTable("PY FINAL");
        }
        if (lastLengthSent != 0) {
            BenchLog.log("python inputs left at length test " + lastLengthSent + ": the script answers a ramp until this bench runs again"
                    + " or the camera restarts (the match pipelines do not use it)");
        }
        if (switched) {
            BenchLog.log("camera left on pipe " + DiagnosticsSettings.Bench.PYTHON_PIPELINE + "; the match code selects pipe "
                    + HardwareNames.PIPELINE_INDEX + " at INIT");
        }
        BenchLog.log("STOP: threads ended; nothing on the hub was changed");
    }

    /** "caption: value" in lines of at most ScreenText.MAX characters. */
    private void data(String caption, Object value) {
        line(caption + ": " + value);
    }

    /** Text in lines of at most ScreenText.MAX characters (a long one goes on over the next line). */
    private void line(String text) {
        for (String l : ScreenText.wrap(text)) {
            telemetry.addLine(l);
        }
    }
}
