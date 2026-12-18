package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The results grid of the rear tag check (FL-CP-5): slant ranges (rows, m) x angles off the tag normal (columns, deg), one
 * {@link PoseRecord} per mark (the latest one wins). Gives the summary table for the log and the PASS hint "XY sigma at or below
 * the limit at the hint slant". The straight-on 1/2/3 m check is the same grid with one 0 deg column. Plain Java; not
 * thread-safe (the caller locks it).
 */
public final class PoseGrid {
    /** Two ranges or angles closer than this are the same mark. */
    private static final double SAME = 1e-6;

    private final double[] rangesM;
    private final double[] anglesDeg;
    private final PoseRecord[][] cells;

    public PoseGrid(double[] rangesM, double[] anglesDeg) {
        this.rangesM = rangesM.clone();
        this.anglesDeg = anglesDeg.clone();
        this.cells = new PoseRecord[rangesM.length][anglesDeg.length];
    }

    public int rows() {
        return rangesM.length;
    }

    public int columns() {
        return anglesDeg.length;
    }

    public double rangeM(int row) {
        return rangesM[row];
    }

    public double angleDeg(int column) {
        return anglesDeg[column];
    }

    /** Stores a record in its mark (replacing an earlier one); false if its range or angle is not on the grid. */
    public boolean put(PoseRecord r) {
        int i = index(rangesM, r.tapeM);
        int j = index(anglesDeg, r.angleDeg);
        if (i < 0 || j < 0) {
            return false;
        }
        cells[i][j] = r;
        return true;
    }

    /** The record of a mark; null if not recorded yet. */
    public PoseRecord get(int row, int column) {
        return cells[row][column];
    }

    /** Marks recorded with at least one frame. */
    public int recorded() {
        int n = 0;
        for (PoseRecord[] row : cells) {
            for (PoseRecord r : row) {
                n += r != null && r.frames() > 0 ? 1 : 0;
            }
        }
        return n;
    }

    /** Marks on the grid. */
    public int size() {
        return rangesM.length * anglesDeg.length;
    }

    /**
     * The summary table: a header, then one line per slant range with each angle's XY sigma (mm, and its source), tag px
     * (long/short), slant error vs the tape (mm) and the tag IDs seen. "-" = not recorded, "no tag" = recorded without frames.
     */
    public List<String> table() {
        List<String> out = new ArrayList<String>();
        StringBuilder head = new StringBuilder("slant");
        for (double a : anglesDeg) {
            head.append(String.format(Locale.ROOT, " | %.0f deg: XY sigma, px long/short, slant err, ids", a));
        }
        out.add(head.toString());
        for (int i = 0; i < rangesM.length; i++) {
            StringBuilder row = new StringBuilder(String.format(Locale.ROOT, "%.1f m", rangesM[i]));
            for (int j = 0; j < anglesDeg.length; j++) {
                row.append(" | ").append(cell(cells[i][j]));
            }
            out.add(row.toString());
        }
        return out;
    }

    private static String cell(PoseRecord r) {
        if (r == null) {
            return "-";
        }
        if (r.frames() == 0) {
            return "no tag";
        }
        return String.format(Locale.ROOT, "%s, %.0f/%.0f px, %+.0f mm, ids %s", mm(r.xySigmaMm(), r.xySource()), r.pxLong(), r.pxShort(),
                r.distanceErrorMm(), r.idsSeen());
    }

    private static String mm(double v, String source) {
        return Double.isNaN(v) ? "XY none" : String.format(Locale.ROOT, "%.0f mm %s", v, source);
    }

    /**
     * The PASS hint at one slant range: "PASS hint: ..." when every recorded angle there has an XY sigma at or below
     * {@code maxXySigmaMm}, "FAIL hint: ..." naming the worst one, or "hint: ..." when nothing is recorded there yet.
     */
    public String hint(double slantM, double maxXySigmaMm) {
        int i = index(rangesM, slantM);
        if (i < 0) {
            return String.format(Locale.ROOT, "hint: %.1f m is not on the grid", slantM);
        }
        double worst = Double.NaN;
        double worstAngle = Double.NaN;
        int have = 0;
        for (int j = 0; j < anglesDeg.length; j++) {
            PoseRecord r = cells[i][j];
            double xy = r == null ? Double.NaN : r.xySigmaMm();
            if (Double.isNaN(xy)) {
                continue;
            }
            have++;
            if (Double.isNaN(worst) || xy > worst) {
                worst = xy;
                worstAngle = anglesDeg[j];
            }
        }
        if (have == 0) {
            return String.format(Locale.ROOT, "hint: no %.1f m mark with an XY sigma yet", slantM);
        }
        String where = String.format(Locale.ROOT, "%.1f m (worst %.0f mm at %.0f deg, %d of %d angles)", slantM, worst, worstAngle, have,
                anglesDeg.length);
        return worst <= maxXySigmaMm ? String.format(Locale.ROOT, "PASS hint: XY sigma <= %.0f mm at %s", maxXySigmaMm, where)
                : String.format(Locale.ROOT, "FAIL hint: XY sigma > %.0f mm at %s", maxXySigmaMm, where);
    }

    private static int index(double[] values, double v) {
        for (int i = 0; i < values.length; i++) {
            if (Math.abs(values[i] - v) < SAME) {
                return i;
            }
        }
        return -1;
    }
}
