package org.firstinspires.ftc.teamcode.opmodes.bench;

import java.util.Locale;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.logic.bench.BenchNet;
import org.firstinspires.ftc.teamcode.logic.bench.LinkDiagnosis;
import org.firstinspires.ftc.teamcode.logic.bench.ResultsJson;
import org.firstinspires.ftc.teamcode.logic.bench.StreamStats;

/**
 * One camera's result stream on the bench: where it comes from (an SDK {@link Limelight3A}, or our own GET of /results), its
 * {@link StreamStats} and its last numbers. Its own {@link BenchWorker} looks at the camera SAMPLE_HZ times a second (SDK device)
 * or polls it POLL_HZ times a second (own GET). The loop only reads the numbers. Thread-safe.
 */
public final class CameraStream {
    /** Nanoseconds in one second. */
    private static final double NANOS_PER_SEC = 1e9;
    /** Nanoseconds in one millisecond. */
    private static final double NANOS_PER_MS = 1e6;
    /** Characters of a reply body copied into the log. */
    private static final int LOG_BODY_CHARS = 200;

    /** "LL1" or "LL2". */
    public final String name;
    /** How this stream is read ("hw:limelight", "ctor", "a:default", ...). */
    public final String method;
    private final Limelight3A device;            // null for an own-GET stream
    private final LlHttp.Getter getter;          // null for a device stream
    private final StreamStats stats = new StreamStats(DiagnosticsSettings.Bench.DROPOUT_MS / 1000.0);
    private final BenchWorker worker;

    // Last numbers (any thread writes, the loop reads).
    private volatile boolean connected;
    private volatile int pipeline = -1;
    private volatile double captureMs;
    private volatile double targetingMs;
    private volatile long replies;
    private volatile long failures;
    private volatile String lastError = "";
    private volatile long lastGoodNanos;
    private volatile boolean tsMissingLogged;
    // Outcome of the last look (LinkDiagnosis.REPLY_*), for the FAIL reason.
    private volatile int reply = LinkDiagnosis.REPLY_NONE;
    // Device stream: told of each new frame on the sampling thread (null = nobody); the last frame key seen.
    private volatile FrameListener listener;
    private double lastKey = Double.NaN;

    private CameraStream(String name, String method, Limelight3A device, LlHttp.Getter getter) {
        this.name = name;
        this.method = method;
        this.device = device;
        this.getter = getter;
        this.worker = new BenchWorker("sample-" + name);
    }

    /**
     * A stream read from an SDK Limelight3A. Sets its poll rate to POLL_HZ and starts its poller (non-blocking); {@link #stop}
     * stops the poller again, as LimelightVision does at STOP.
     */
    public static CameraStream ofDevice(String name, String method, Limelight3A device) {
        device.setPollRateHz(DiagnosticsSettings.Bench.POLL_HZ);   // ignored if it already runs
        device.start();
        return new CameraStream(name, method, device, null);
    }

    /** A stream we poll ourselves with GET /results. */
    public static CameraStream ofGetter(String name, LlHttp.Getter getter) {
        return new CameraStream(name, getter.name(), null, getter);
    }

    /** Starts looking at the camera on this stream's own thread (counting starts only at {@link #startCounting}). */
    public void startSampling() {
        if (device != null) {
            worker.every(DiagnosticsSettings.Bench.SAMPLE_HZ, new Runnable() {
                @Override
                public void run() {
                    sampleDevice();
                }
            });
        } else {
            worker.every(DiagnosticsSettings.Bench.POLL_HZ, new Runnable() {
                @Override
                public void run() {
                    pollOnce();
                }
            });
        }
    }

    /** Clock of all bench streams (s). */
    public static double nowSec() {
        return System.nanoTime() / NANOS_PER_SEC;
    }

    private void sampleDevice() {
        boolean c = device.isConnected();
        LLResult r = device.getLatestResult();
        double key = Double.NaN;
        // Not connected: the result is old, or the SDK's own empty one (ts 0) before the first reply; no frame key from it.
        if (r != null && c) {
            double ts = r.getTimestamp();
            if (ts == 0 && !tsMissingLogged) {
                tsMissingLogged = true;
                BenchLog.log(name + ": result has no ts; frames counted by the hub clock (replies, not pictures)");
            }
            key = ts != 0 ? ts : r.getControlHubTimeStamp();
            pipeline = r.getPipelineIndex();
            captureMs = r.getCaptureLatency();
            targetingMs = r.getTargetingLatency();
        }
        connected = c;
        reply = c ? LinkDiagnosis.REPLY_GOOD : LinkDiagnosis.REPLY_NONE;   // the SDK keeps only good replies
        if (c) {
            lastGoodNanos = System.nanoTime();
        }
        record(c, key);
        FrameListener l = listener;
        if (r != null && !Double.isNaN(key) && key != lastKey) {
            lastKey = key;
            if (l != null) {
                l.onNewFrame(r);
            }
        }
    }

    private void pollOnce() {
        int timeout = DiagnosticsSettings.Bench.POLL_TIMEOUT_MS;
        LlHttp.Result res = getter.get("/results", timeout, timeout, worker);
        long now = System.nanoTime();
        double key = Double.NaN;
        boolean json = ResultsJson.looksLikeObject(res.body);
        reply = LinkDiagnosis.reply(res.code, json);
        if (res.ok() && json) {
            replies++;
            lastGoodNanos = now;
            double ts = ResultsJson.number(res.body, "ts");
            if ((Double.isNaN(ts) || ts == 0) && !tsMissingLogged) {
                tsMissingLogged = true;
                BenchLog.log(name + ": reply has no ts; frames counted per good reply (replies, not pictures): "
                        + BenchNet.clip(res.body, LOG_BODY_CHARS));
            }
            key = Double.isNaN(ts) || ts == 0 ? replies : ts;   // replies: a new key for every good reply
            double pid = ResultsJson.number(res.body, "pID");
            pipeline = Double.isNaN(pid) ? -1 : (int) pid;
            captureMs = ResultsJson.number(res.body, "cl");
            targetingMs = ResultsJson.number(res.body, "tl");
        } else {
            failures++;
            String e = res.describe();
            if (!e.equals(lastError)) {
                BenchLog.log(name + " poll: " + e);   // only when the error text changes, so the log stays short
            }
            lastError = e;
        }
        boolean c = lastGoodNanos != 0 && (now - lastGoodNanos) / NANOS_PER_MS <= DiagnosticsSettings.Bench.CONNECTED_MS;
        connected = c;
        record(c, key);
    }

    private void record(boolean c, double key) {
        double now = nowSec();
        synchronized (stats) {
            stats.sample(now, c, key);
        }
    }

    /** Counting starts from zero now (PLAY). */
    public void startCounting(double nowSec) {
        synchronized (stats) {
            stats.start(nowSec);
        }
    }

    /** Counting ends now (end of the run); the camera keeps being read until {@link #stop}. */
    public void finish(double nowSec) {
        synchronized (stats) {
            stats.finish(nowSec);
        }
    }

    /** Runs {@code reader} with the stats locked (for the verdict and the screen). */
    public <T> T withStats(StatsReader<T> reader) {
        synchronized (stats) {
            return reader.read(stats);
        }
    }

    /** Reads the locked stats. */
    public interface StatsReader<T> {
        T read(StreamStats s);
    }

    /** Told of each new frame of a device stream (frame key changed), on the sampling thread: keep it short, never block. */
    public interface FrameListener {
        void onNewFrame(LLResult r);
    }

    /** Sets (or clears, null) the new-frame listener of a device stream; an own-GET stream never calls it. */
    public void setFrameListener(FrameListener l) {
        listener = l;
    }

    public boolean connected() {
        return connected;
    }

    public int pipeline() {
        return pipeline;
    }

    /** Outcome of the last look: LinkDiagnosis.REPLY_GOOD, REPLY_BAD (an HTTP reply that is not /results JSON) or REPLY_NONE. */
    public int reply() {
        return reply;
    }

    /** Short status for the INIT screen: connected, pipeline, replies or poll failures. */
    public String status() {
        String s = (connected ? "connected" : "NOT connected") + " pipe " + pipeline;
        return device != null ? s : s + String.format(Locale.ROOT, "  replies %d  fails %d", replies, failures);
    }

    /** Last latencies for the log: "lat 12.0+3.1 ms". */
    public String latencies() {
        return String.format(Locale.ROOT, "lat %.1f+%.1f ms", captureMs, targetingMs);
    }

    /** Stops the sampling thread and the device's poller. Never throws. */
    public void stop() {
        worker.stop(DiagnosticsSettings.Bench.STOP_WAIT_MS);
        if (device != null) {
            try {
                device.stop();
            } catch (Throwable ignored) {
                // shutting down
            }
        }
    }
}
