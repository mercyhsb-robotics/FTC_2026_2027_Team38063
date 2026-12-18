package org.firstinspires.ftc.teamcode.opmodes.bench;

import java.io.Closeable;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.ThreadFactory;
import java.util.concurrent.TimeUnit;

import org.firstinspires.ftc.teamcode.logic.bench.BenchNet;

/**
 * One background thread of a bench OpMode, for the blocking network calls (HTTP GETs, listings) that must never run in loop().
 * A daemon thread; {@link #stop} ends it at STOP and closes the socket or process it is waiting on (our own GETs and listings).
 * One exception: an SDK POST (Limelight3A pipelineSwitch, updatePythonInputs, updateRobotOrientation) uses the SDK's own
 * connection, which nothing outside the SDK can close. If STOP comes during one, the thread lives on until it returns (at most
 * SDK_POST_TIMEOUT_MS; stop() logs it) and then ends: the benches check {@link #stopped} after every SDK POST and make no
 * further camera call. Tasks never throw out: a failure goes to the bench log.
 */
public final class BenchWorker {
    /** Microseconds in one second (period of a rate in Hz). */
    private static final double MICROS_PER_SEC = 1e6;
    /** Read timeout of an SDK POST (ms; Limelight3A.POSTREQUEST_TIMEOUT in SDK 12.0): the longest a thread can live after STOP. */
    public static final int SDK_POST_TIMEOUT_MS = 15000;

    private final String name;
    private final ScheduledExecutorService exec;
    private volatile boolean stopped;
    // The socket, connection or process the thread is blocked on now (closed by stop()); null if none.
    private volatile Closeable inFlight;
    // The SDK POST the thread is blocked on now ("pipelineSwitch(2)"), which stop() cannot close; null if none.
    private volatile String sdkPost;

    public BenchWorker(final String name) {
        this.name = name;
        this.exec = Executors.newSingleThreadScheduledExecutor(new ThreadFactory() {
            @Override
            public Thread newThread(Runnable r) {
                Thread t = new Thread(r, "LLBench-" + name);
                t.setDaemon(true);
                return t;
            }
        });
    }

    /** Runs the task once on this thread, now. */
    public void submit(Runnable task) {
        if (!stopped) {
            exec.execute(guarded(task));
        }
    }

    /** Runs the task once after {@code delaySec} (s). */
    public void later(double delaySec, Runnable task) {
        if (!stopped) {
            exec.schedule(guarded(task), (long) (delaySec * MICROS_PER_SEC), TimeUnit.MICROSECONDS);
        }
    }

    /** Runs the task {@code hz} times a second, starting now. A slow run delays the next ones; runs never overlap. */
    public void every(double hz, Runnable task) {
        if (!stopped) {
            exec.scheduleAtFixedRate(guarded(task), 0, Math.max(1L, (long) (MICROS_PER_SEC / hz)), TimeUnit.MICROSECONDS);
        }
    }

    /** True after {@link #stop}: long tasks check it between steps. */
    public boolean stopped() {
        return stopped;
    }

    /** Remembers what the thread is about to block on, so {@link #stop} can close it. Pass null when done. */
    public void track(Closeable c) {
        inFlight = c;
    }

    /** Remembers the SDK POST the thread is about to block on, for the STOP log (it cannot be closed). Pass null when done. */
    public void sdkPost(String what) {
        sdkPost = what;
    }

    /** Ends the thread: no new runs, interrupts the current one, closes what it waits on, waits at most {@code waitMs} (ms). */
    public void stop(int waitMs) {
        stopped = true;
        exec.shutdownNow();
        Closeable c = inFlight;
        if (c != null) {
            try {
                c.close();
            } catch (Throwable ignored) {
                // already closed
            }
        }
        try {
            if (!exec.awaitTermination(waitMs, TimeUnit.MILLISECONDS)) {
                String post = sdkPost;
                BenchLog.log("worker " + name + " still busy after " + waitMs + " ms at STOP (daemon thread; ends at its timeout)"
                        + (post == null ? "" : ": SDK " + post + " in flight, cannot be cancelled; the thread ends when it returns (at most "
                        + SDK_POST_TIMEOUT_MS + " ms) and makes no further camera call"));
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    private Runnable guarded(final Runnable task) {
        return new Runnable() {
            @Override
            public void run() {
                if (stopped) {
                    return;
                }
                try {
                    task.run();
                } catch (Throwable t) {
                    if (!stopped) {
                        BenchLog.log("worker " + name + " task failed: " + BenchNet.describe(t));
                    }
                }
            }
        };
    }
}
