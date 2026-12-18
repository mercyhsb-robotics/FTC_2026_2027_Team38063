package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.Locale;

/**
 * The Driver Station link as the Robot Controller sees it during a bench run, from two read-only signals sampled each loop:
 * <ul>
 * <li>PEER: the SDK's "DS connected" flag. It turns false only after 2 s with no packet from the DS, and the SDK then stops the
 * OpMode, so a loss is seen at most once, at the end.</li>
 * <li>GAMEPADS: a new gamepad packet = its timestamp changed. The DS sends a gamepad only when it changes, so a gap longer than
 * {@code idleGapSec} is the driver resting (counted as an idle stretch, not timed); shorter gaps are timed. Hold a stick moving
 * to see the link's real packet gaps.</li>
 * </ul>
 * Plain Java; not thread-safe (the loop owns it).
 */
public final class DsLinkStats {
    /** Milliseconds in one second. */
    private static final double MS_PER_SEC = 1000.0;

    private final double idleGapSec;
    private final LoopTimes padGapsMs = LoopTimes.standard();

    private boolean started;
    private double startSec;
    private double lastSec;
    private boolean up;
    private double upSec;
    private int losses;
    private double lossStartSec;
    private double longestLossSec;

    private long stamp1;
    private long stamp2;
    private double lastPadSec = Double.NaN;
    private long padUpdates;
    private int idleStretches;

    /** {@code idleGapSec}: a gap between gamepad packets longer than this (s) is the driver resting. */
    public DsLinkStats(double idleGapSec) {
        this.idleGapSec = idleGapSec;
    }

    /** Counting starts now (PLAY); the gamepad timestamps now are the baseline, not an update. */
    public void start(double nowSec, boolean peerUp, long gamepad1Stamp, long gamepad2Stamp) {
        started = true;
        startSec = nowSec;
        lastSec = nowSec;
        up = peerUp;
        upSec = 0;
        losses = 0;
        lossStartSec = nowSec;
        longestLossSec = 0;
        stamp1 = gamepad1Stamp;
        stamp2 = gamepad2Stamp;
        lastPadSec = Double.NaN;
        padUpdates = 0;
        idleStretches = 0;
        padGapsMs.reset();
    }

    /** One look at both signals (each loop). Ignored before {@link #start}. */
    public void sample(double nowSec, boolean peerUp, long gamepad1Stamp, long gamepad2Stamp) {
        if (!started || nowSec < lastSec) {
            return;
        }
        if (up) {
            upSec += nowSec - lastSec;
        }
        if (up && !peerUp) {
            losses++;
            lossStartSec = nowSec;
        } else if (!up && peerUp) {
            longestLossSec = Math.max(longestLossSec, nowSec - lossStartSec);
        }
        up = peerUp;
        lastSec = nowSec;

        if (gamepad1Stamp != stamp1 || gamepad2Stamp != stamp2) {
            stamp1 = gamepad1Stamp;
            stamp2 = gamepad2Stamp;
            padUpdates++;
            if (!Double.isNaN(lastPadSec)) {
                double gap = nowSec - lastPadSec;
                if (gap > idleGapSec) {
                    idleStretches++;
                } else {
                    padGapsMs.add(gap * MS_PER_SEC);
                }
            }
            lastPadSec = nowSec;
        }
    }

    /** True if the DS was connected at the last sample. */
    public boolean up() {
        return up;
    }

    /** Times the DS link was lost (connected, then not). */
    public int losses() {
        return losses;
    }

    /** Longest loss (s), including one still open now. */
    public double longestLossSec(double nowSec) {
        return !up && started ? Math.max(longestLossSec, nowSec - lossStartSec) : longestLossSec;
    }

    /** Share of the counted time with the DS connected (0-1); 1 before any time passed. */
    public double upFraction() {
        double total = lastSec - startSec;
        return total <= 0 ? (up ? 1.0 : 0.0) : upSec / total;
    }

    /** Gamepad packets seen (either gamepad). */
    public long padUpdates() {
        return padUpdates;
    }

    /** Gaps longer than idleGapSec (driver resting). */
    public int idleStretches() {
        return idleStretches;
    }

    /** The timed gamepad gaps (ms), driver-resting gaps left out. */
    public LoopTimes padGapsMs() {
        return padGapsMs;
    }

    /** "" if the link was never lost, else "lost 1x (longest 2.10 s)" (for the verdict). */
    public String problem(double nowSec) {
        return losses == 0 ? "" : String.format(Locale.ROOT, "lost %dx (longest %.2f s)", losses, longestLossSec(nowSec));
    }

    /** One log part: "peer up 100.00%, lost 0x, pads 523 updates, gaps med ... (n 500), 3 idle stretches". */
    public String describe(double nowSec) {
        return String.format(Locale.ROOT, "peer %s %.2f%%, lost %dx (longest %.2f s), pads %d updates, gaps %s,"
                        + " %d idle stretches (> %.1f s)", up ? "up" : "DOWN", upFraction() * 100.0, losses, longestLossSec(nowSec),
                padUpdates, padGapsMs.describe(), idleStretches, idleGapSec);
    }
}
