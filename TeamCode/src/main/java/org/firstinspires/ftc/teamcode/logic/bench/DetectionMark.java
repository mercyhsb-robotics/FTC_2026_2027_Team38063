package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.Locale;

/**
 * One distance mark of the Python pipeline bench (FL-CP-2): over a few frames, how often each kind of target was found and how
 * big the biggest one was (px), so the detection range can be written down. Kinds: POLLEN, NECTAR_RED, NECTAR_BLUE, SIGN_RED,
 * SIGN_BLUE. Only good frames (LlPythonUnpacker.Frame.ok()) count. Plain Java; one thread.
 */
public final class DetectionMark {
    /** Derived: the kinds of target: 3 ball classes, then 2 sign colors. */
    public static final int KINDS = 5;
    /** Derived: index of SIGN_RED in the kinds (the first sign). */
    private static final int FIRST_SIGN_KIND = 3;
    /** Short names for the screen, in kind order. */
    private static final String[] SHORT = {"P", "R", "B", "Sr", "Sb"};

    /** Tape distance, camera lens to the target (m). */
    public final double distanceM;
    private int frames;
    private final int[] seen = new int[KINDS];
    private final int[] most = new int[KINDS];
    private final MeanStd[] wPx = new MeanStd[KINDS];
    private final MeanStd[] hPx = new MeanStd[KINDS];
    private final MeanStd[] txDeg = new MeanStd[KINDS];
    private final MeanStd[] tyDeg = new MeanStd[KINDS];

    public DetectionMark(double distanceM) {
        this.distanceM = distanceM;
        for (int k = 0; k < KINDS; k++) {
            wPx[k] = new MeanStd();
            hPx[k] = new MeanStd();
            txDeg[k] = new MeanStd();
            tyDeg[k] = new MeanStd();
        }
    }

    /** Adds one frame; a frame with a problem is ignored. */
    public void add(LlPythonUnpacker.Frame f) {
        if (f == null || !f.ok()) {
            return;
        }
        frames++;
        for (int k = 0; k < KINDS; k++) {
            int n;
            double w;
            double h;
            double tx;
            double ty;
            if (k < FIRST_SIGN_KIND) {
                int cls = k + 1;   // ball class ids are 1, 2, 3
                LlPythonUnpacker.Ball b = f.biggest(cls);
                n = f.count(cls);
                if (b == null) {
                    continue;
                }
                w = b.wPx;
                h = b.hPx;
                tx = b.txDeg;
                ty = b.tyDeg;
            } else {
                int color = k - FIRST_SIGN_KIND + 1;   // sign color ids are 1, 2
                LlPythonUnpacker.Sign s = f.biggestSign(color);
                n = f.signCount(color);
                if (s == null) {
                    continue;
                }
                w = s.wPx;
                h = s.hPx;
                tx = s.txDeg;
                ty = s.tyDeg;
            }
            seen[k]++;
            most[k] = Math.max(most[k], n);
            wPx[k].add(w);
            hPx[k].add(h);
            txDeg[k].add(tx);
            tyDeg[k].add(ty);
        }
    }

    /** Good frames added. */
    public int frames() {
        return frames;
    }

    /** Frames in which this kind was found. */
    public int seen(int kind) {
        return seen[kind];
    }

    /** Mean width of the biggest one of this kind (px); NaN if never found. */
    public double meanWidthPx(int kind) {
        return wPx[kind].mean();
    }

    /** "POLLEN", ..., "SIGN_BLUE". */
    public static String kindName(int kind) {
        return kind < FIRST_SIGN_KIND ? LlPythonUnpacker.className(kind + 1) : LlPythonUnpacker.signName(kind - FIRST_SIGN_KIND + 1);
    }

    /** Log line of one kind: "2.0 m POLLEN seen 28/30 w 23.1 sd 0.8 h 22.0 px tx -1.2 ty -5.3 deg most 1" or "... seen 0/30". */
    public String line(int kind) {
        String head = String.format(Locale.ROOT, "%.1f m %s seen %d/%d", distanceM, kindName(kind), seen[kind], frames);
        if (seen[kind] == 0) {
            return head;
        }
        return head + String.format(Locale.ROOT, " w %.1f sd %.1f h %.1f px tx %.1f ty %.1f deg most %d", wPx[kind].mean(), wPx[kind].std(),
                hPx[kind].mean(), txDeg[kind].mean(), tyDeg[kind].mean(), most[kind]);
    }

    /** Screen line: "2 m: P 28 w23  R 30 w30  B 0  Sr 12 w27  Sb 0  /30". */
    public String shortText() {
        StringBuilder sb = new StringBuilder(String.format(Locale.ROOT, "%.0f m:", distanceM));
        for (int k = 0; k < KINDS; k++) {
            sb.append(' ').append(SHORT[k]).append(' ').append(seen[k]);
            if (seen[k] > 0) {
                sb.append(String.format(Locale.ROOT, " w%.0f", wPx[k].mean()));
            }
            sb.append(' ');
        }
        return sb.append("/").append(frames).toString();
    }
}
