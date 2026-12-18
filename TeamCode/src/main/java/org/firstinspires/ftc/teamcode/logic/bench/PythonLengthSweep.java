package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The llpython length-cap sweep of the Python pipeline bench (FL-CP-2). For each asked length N the bench sets the SnapScript's
 * length-cap test input to N, and the script answers with exactly N numbers 0, 1, 2, ... Then every new frame is offered here:
 * the full array from the camera's /results JSON ({@code PythonOut}) and the ramp length of the SDK's getPythonOutput(). A step
 * is decided by a frame of exactly N numbers, or by {@code confirm} frames in a row of the same shorter ramp (a cap). The first
 * {@code skip} frames after the request are ignored, since they may still be from the length asked before. Plain Java; one thread.
 */
public final class PythonLengthSweep {
    private final int[] lengths;
    private final int skip;
    private final int confirm;
    private final int[] jsonLen;    // -1 = no answer (timeout)
    private final int[] sdkLen;
    private int step;
    // The step being watched.
    private int toSkip;
    private int sameLen = -1;
    private int sameCount;

    /** {@code lengths}: the N asked, in order; {@code skip}: frames ignored after each request; {@code confirm}: frames for a cap. */
    public PythonLengthSweep(int[] lengths, int skip, int confirm) {
        this.lengths = lengths.clone();
        this.skip = Math.max(0, skip);
        this.confirm = Math.max(1, confirm);
        this.jsonLen = new int[lengths.length];
        this.sdkLen = new int[lengths.length];
        begin();
    }

    public boolean done() {
        return step >= lengths.length;
    }

    /** Step now (0-based); equals {@link #steps()} when done. */
    public int step() {
        return step;
    }

    public int steps() {
        return lengths.length;
    }

    /** The length asked in this step; 0 when done. */
    public int asked() {
        return done() ? 0 : lengths[step];
    }

    /** Starts watching the step again (call once the request has gone out). */
    public void begin() {
        toSkip = skip;
        sameLen = -1;
        sameCount = 0;
    }

    /**
     * One new frame: {@code pythonOut} from the /results JSON (null if missing) and the SDK's getPythonOutput() ramp length.
     * Returns true when it decides the step (then the next step is current).
     */
    public boolean offer(double[] pythonOut, int sdkRampLen) {
        if (done()) {
            return false;
        }
        if (toSkip > 0) {
            toSkip--;
            return false;
        }
        if (!LlPythonUnpacker.isRamp(pythonOut)) {
            sameLen = -1;
            sameCount = 0;
            return false;
        }
        int len = pythonOut.length;
        if (len == lengths[step]) {
            return record(len, sdkRampLen);
        }
        if (len == sameLen) {
            sameCount++;
        } else {
            sameLen = len;
            sameCount = 1;
        }
        return sameCount >= confirm && record(len, sdkRampLen);
    }

    /** The step got no answer in time. */
    public void timeout() {
        if (!done()) {
            jsonLen[step] = -1;
            sdkLen[step] = -1;
            step++;
            begin();
        }
    }

    private boolean record(int len, int sdk) {
        jsonLen[step] = len;
        sdkLen[step] = sdk;
        step++;
        begin();
        return true;
    }

    /** "N 98: json 98, sdk 32" or "N 256: NO ANSWER" for step i (decided steps only). */
    public String line(int i) {
        if (jsonLen[i] < 0) {
            return "N " + lengths[i] + ": NO ANSWER";
        }
        return String.format(Locale.ROOT, "N %d: json %d, sdk %d%s", lengths[i], jsonLen[i], sdkLen[i], jsonLen[i] < lengths[i] ? " CUT" : "");
    }

    /** Longest array that came through whole in the JSON; 0 if none. */
    public int longestJson() {
        int best = 0;
        for (int i = 0; i < step; i++) {
            best = Math.max(best, jsonLen[i]);
        }
        return best;
    }

    /** Longest ramp the SDK's getPythonOutput() gave; 0 if none. */
    public int longestSdk() {
        int best = 0;
        for (int i = 0; i < step; i++) {
            best = Math.max(best, sdkLen[i]);
        }
        return best;
    }

    /** "no cap up to 512", "cap 64", plus "; no answer at 256" for steps that timed out. Only decided steps count. */
    public String capText() {
        String cap = "";
        int answeredMax = 0;
        List<String> missing = new ArrayList<String>();
        for (int i = 0; i < step; i++) {
            if (jsonLen[i] < 0) {
                missing.add(String.valueOf(lengths[i]));
            } else if (jsonLen[i] < lengths[i] && cap.isEmpty()) {
                cap = "cap " + jsonLen[i];
            } else if (jsonLen[i] == lengths[i]) {
                answeredMax = Math.max(answeredMax, lengths[i]);
            }
        }
        if (cap.isEmpty()) {
            cap = answeredMax > 0 ? "no cap up to " + answeredMax : "no answer";
        }
        if (!missing.isEmpty() && answeredMax > 0) {
            StringBuilder sb = new StringBuilder();
            for (String m : missing) {
                sb.append(sb.length() == 0 ? "" : ", ").append(m);
            }
            cap += "; no answer at " + sb;
        }
        return cap;
    }

    /** "" if an array of {@code need} numbers came through whole in the JSON; else why not ("cap 64 < 98", "no answer"). */
    public String problem(int need) {
        if (longestJson() >= need) {
            return "";
        }
        String cap = capText();
        return cap.startsWith("cap ") ? cap.split(";")[0] + " < " + need : cap.split(";")[0];
    }
}
