package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Reads the packed {@code llpython} array of the rear-camera SnapScript ({@code limelight/snapscript/biobuzz_rear_balls.py}),
 * layout version 1, always {@link #LENGTH} = 98 doubles, zero-padded:
 * {@code [version, nBall, 12 x (class, txDeg, tyDeg, wPx, hPx, countEst), nSign, 4 x (color, txDeg, tyDeg, wPx, hPx),
 * flowerColoredPx, flowerBlobs, procMs]}. Checks the version, the length and every count and id before it trusts a number.
 * Also reads the script's length-cap test answer (0, 1, 2, ...). Plain Java; never throws.
 */
public final class LlPythonUnpacker {
    /** FIXED (script): layout version this reader knows. */
    public static final int VERSION = 1;
    /** FIXED (script): most balls in one array, and the numbers per ball. */
    public static final int MAX_BALLS = 12;
    public static final int BALL_FIELDS = 6;
    /** FIXED (script): most signs in one array, and the numbers per sign. */
    public static final int MAX_SIGNS = 4;
    public static final int SIGN_FIELDS = 5;
    /** Derived: index of nBall, of the first ball, of nSign, of the first sign, and of the three tail numbers. */
    public static final int N_BALL = 1;
    public static final int FIRST_BALL = N_BALL + 1;
    public static final int N_SIGN = FIRST_BALL + MAX_BALLS * BALL_FIELDS;
    public static final int FIRST_SIGN = N_SIGN + 1;
    public static final int FLOWER_PX = FIRST_SIGN + MAX_SIGNS * SIGN_FIELDS;
    public static final int FLOWER_BLOBS = FLOWER_PX + 1;
    public static final int PROC_MS = FLOWER_BLOBS + 1;
    /** Derived: 1 + 1 + 72 + 1 + 20 + 3 = 98 doubles. */
    public static final int LENGTH = PROC_MS + 1;

    /** FIXED (script): ball class ids. */
    public static final int POLLEN = 1;
    public static final int NECTAR_RED = 2;
    public static final int NECTAR_BLUE = 3;
    /** FIXED (script): sign color ids. */
    public static final int SIGN_RED = 1;
    public static final int SIGN_BLUE = 2;
    /** FIXED (script): llrobot index of the length-cap test (the FLOWER box corners are 0 to 3). */
    public static final int LENGTH_TEST_INPUT = 4;
    /** FIXED (script): place of each number inside one ball or sign: id, tx, ty, w, h, then countEst (balls only). */
    private static final int AT_ID = 0;
    private static final int AT_TX = 1;
    private static final int AT_TY = 2;
    private static final int AT_W = 3;
    private static final int AT_H = 4;
    private static final int AT_COUNT = 5;
    /** Derived: the inputs the bench sends (Limelight3A.updatePythonInputs takes 1 to 32; the 8-number form). */
    public static final int INPUTS = 8;

    private LlPythonUnpacker() {
    }

    /** One ball blob, as the script saw it. */
    public static final class Ball {
        /** POLLEN, NECTAR_RED or NECTAR_BLUE. */
        public final int cls;
        public final double txDeg;
        public final double tyDeg;
        public final double wPx;
        public final double hPx;
        /** Balls in the blob (touching balls make one blob). */
        public final int countEst;

        Ball(int cls, double txDeg, double tyDeg, double wPx, double hPx, int countEst) {
            this.cls = cls;
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
            this.wPx = wPx;
            this.hPx = hPx;
            this.countEst = countEst;
        }

        /** "POLLEN tx -3.1 ty -8.0 w 23 h 22 x1" for the log and the screen. */
        public String describe() {
            return String.format(Locale.ROOT, "%s tx %.1f ty %.1f w %.0f h %.0f x%d", className(cls), txDeg, tyDeg, wPx, hPx, countEst);
        }
    }

    /** One ROBOT SIGN rectangle. */
    public static final class Sign {
        /** SIGN_RED or SIGN_BLUE. */
        public final int color;
        public final double txDeg;
        public final double tyDeg;
        public final double wPx;
        public final double hPx;

        Sign(int color, double txDeg, double tyDeg, double wPx, double hPx) {
            this.color = color;
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
            this.wPx = wPx;
            this.hPx = hPx;
        }

        /** "SIGN_RED tx 4.0 ty 1.0 w 27 h 12". */
        public String describe() {
            return String.format(Locale.ROOT, "%s tx %.1f ty %.1f w %.0f h %.0f", signName(color), txDeg, tyDeg, wPx, hPx);
        }
    }

    /** One unpacked array: {@link #problem} is "" when it is good; the rest is empty or 0 when it is not. */
    public static final class Frame {
        public final String problem;
        public final List<Ball> balls;
        public final List<Sign> signs;
        public final double flowerColoredPx;
        public final double flowerBlobs;
        /** Time the script spent on this picture (ms). */
        public final double procMs;

        Frame(String problem, List<Ball> balls, List<Sign> signs, double flowerColoredPx, double flowerBlobs, double procMs) {
            this.problem = problem;
            this.balls = Collections.unmodifiableList(balls);
            this.signs = Collections.unmodifiableList(signs);
            this.flowerColoredPx = flowerColoredPx;
            this.flowerBlobs = flowerBlobs;
            this.procMs = procMs;
        }

        public boolean ok() {
            return problem.isEmpty();
        }

        /** Balls of one class. */
        public int count(int cls) {
            int n = 0;
            for (Ball b : balls) {
                if (b.cls == cls) {
                    n++;
                }
            }
            return n;
        }

        /** Signs of one color. */
        public int signCount(int color) {
            int n = 0;
            for (Sign s : signs) {
                if (s.color == color) {
                    n++;
                }
            }
            return n;
        }

        /** The biggest (nearest) ball of one class, null if none (the script sends the biggest first). */
        public Ball biggest(int cls) {
            for (Ball b : balls) {
                if (b.cls == cls) {
                    return b;
                }
            }
            return null;
        }

        /** The biggest sign of one color, null if none. */
        public Sign biggestSign(int color) {
            for (Sign s : signs) {
                if (s.color == color) {
                    return s;
                }
            }
            return null;
        }
    }

    private static Frame bad(String why) {
        return new Frame(why, new ArrayList<Ball>(), new ArrayList<Sign>(), 0, 0, Double.NaN);
    }

    /**
     * Unpacks one array. Problems: no array, too short, extra numbers that are not 0 (padding is allowed), wrong version, a count
     * out of range, an unknown class or color id, a number that is not finite.
     */
    public static Frame unpack(double[] a) {
        if (a == null || a.length == 0) {
            return bad("no array");
        }
        if (a.length < LENGTH) {
            return bad(String.format(Locale.ROOT, "length %d (want %d)", a.length, LENGTH));
        }
        for (int i = 0; i < a.length; i++) {
            if (Double.isNaN(a[i]) || Double.isInfinite(a[i])) {
                return bad("not a number at " + i);
            }
            if (i >= LENGTH && a[i] != 0) {
                return bad(String.format(Locale.ROOT, "length %d (want %d)", a.length, LENGTH));
            }
        }
        if (a[0] != VERSION) {
            return bad(String.format(Locale.ROOT, "version %s (want %d)", text(a[0]), VERSION));
        }
        int nBall = (int) a[N_BALL];
        if (nBall != a[N_BALL] || nBall < 0 || nBall > MAX_BALLS) {
            return bad("nBall " + text(a[N_BALL]));
        }
        int nSign = (int) a[N_SIGN];
        if (nSign != a[N_SIGN] || nSign < 0 || nSign > MAX_SIGNS) {
            return bad("nSign " + text(a[N_SIGN]));
        }
        List<Ball> balls = new ArrayList<Ball>();
        for (int i = 0; i < nBall; i++) {
            int k = FIRST_BALL + i * BALL_FIELDS + AT_ID;
            int cls = (int) a[k];
            if (cls != a[k] || cls < POLLEN || cls > NECTAR_BLUE) {
                return bad("ball " + i + " class " + text(a[k]));
            }
            balls.add(new Ball(cls, a[k + AT_TX], a[k + AT_TY], a[k + AT_W], a[k + AT_H], (int) Math.round(a[k + AT_COUNT])));
        }
        List<Sign> signs = new ArrayList<Sign>();
        for (int i = 0; i < nSign; i++) {
            int k = FIRST_SIGN + i * SIGN_FIELDS + AT_ID;
            int color = (int) a[k];
            if (color != a[k] || color < SIGN_RED || color > SIGN_BLUE) {
                return bad("sign " + i + " color " + text(a[k]));
            }
            signs.add(new Sign(color, a[k + AT_TX], a[k + AT_TY], a[k + AT_W], a[k + AT_H]));
        }
        return new Frame("", balls, signs, a[FLOWER_PX], a[FLOWER_BLOBS], a[PROC_MS]);
    }

    /** The 8 inputs the bench sends: the FLOWER box corners (deg; all 0 = whole picture) and the length-cap test (0 = off). */
    public static double[] inputs(double tx0Deg, double ty0Deg, double tx1Deg, double ty1Deg, int lengthTest) {
        double[] in = new double[INPUTS];
        in[0] = tx0Deg;
        in[1] = ty0Deg;
        in[2] = tx1Deg;
        in[3] = ty1Deg;
        in[LENGTH_TEST_INPUT] = Math.max(0, lengthTest);
        return in;
    }

    /**
     * Length-cap test answer: how many leading numbers equal their index (0, 1, 2, ...). The SDK's getPythonOutput() pads with 0
     * to 32, so a ramp of 8 reads 8 there too. A normal array starts with the version (1), so it reads 0.
     */
    public static int rampLength(double[] a) {
        if (a == null) {
            return 0;
        }
        int n = 0;
        while (n < a.length && a[n] == n) {
            n++;
        }
        return n;
    }

    /** True if the whole array is the length-cap test answer (every number equals its index; an empty array is not). */
    public static boolean isRamp(double[] a) {
        return a != null && a.length > 0 && rampLength(a) == a.length;
    }

    /** "POLLEN", "NECTAR_RED", "NECTAR_BLUE" or "class n". */
    public static String className(int cls) {
        switch (cls) {
            case POLLEN:
                return "POLLEN";
            case NECTAR_RED:
                return "NECTAR_RED";
            case NECTAR_BLUE:
                return "NECTAR_BLUE";
            default:
                return "class " + cls;
        }
    }

    /** "SIGN_RED", "SIGN_BLUE" or "sign n". */
    public static String signName(int color) {
        switch (color) {
            case SIGN_RED:
                return "SIGN_RED";
            case SIGN_BLUE:
                return "SIGN_BLUE";
            default:
                return "sign " + color;
        }
    }

    private static String text(double v) {
        return v == Math.rint(v) && Math.abs(v) < Integer.MAX_VALUE ? String.valueOf((long) v) : String.valueOf(v);
    }
}
