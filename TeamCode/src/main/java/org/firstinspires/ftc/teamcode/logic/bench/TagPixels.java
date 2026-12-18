package org.firstinspires.ftc.teamcode.logic.bench;

/**
 * Size of an AprilTag in the picture (px) for the rear tag check (FL-CP-5). Best from the tag's 4 corners (the Limelight's "pts"):
 * the long side and the short side, each the mean of two opposite edges; the short side is the foreshortened one at an angle. Without
 * corners, an estimate from ta (the tag's share of the picture, %) and the picture size: both sides = sqrt(area). Plain Java.
 */
public final class TagPixels {
    /** Corners of a tag. */
    private static final int CORNERS = 4;
    /** ta is a percentage of the picture. */
    private static final double PERCENT = 100.0;

    private TagPixels() {
    }

    /**
     * {long side, short side} (px) of a tag from its 4 corners in order around the tag; null if there are not exactly 4.
     *
     * @param xs corner x (px)
     * @param ys corner y (px), same length as xs
     */
    public static double[] fromCorners(double[] xs, double[] ys) {
        if (xs == null || ys == null || xs.length != CORNERS || ys.length != CORNERS) {
            return null;
        }
        double[] e = new double[CORNERS];
        for (int i = 0; i < CORNERS; i++) {
            int j = (i + 1) % CORNERS;
            e[i] = Math.hypot(xs[j] - xs[i], ys[j] - ys[i]);
        }
        double a = (e[0] + e[2]) / 2;
        double b = (e[1] + e[3]) / 2;
        return new double[]{Math.max(a, b), Math.min(a, b)};
    }

    /**
     * Side of a square tag (px) estimated from ta: sqrt(ta / 100 x width x height). NaN for no area or no picture size.
     *
     * @param taPercent the tag's share of the picture (%, 0-100)
     */
    public static double fromArea(double taPercent, int widthPx, int heightPx) {
        if (Double.isNaN(taPercent) || taPercent <= 0 || widthPx <= 0 || heightPx <= 0) {
            return Double.NaN;
        }
        return Math.sqrt(taPercent / PERCENT * widthPx * heightPx);
    }
}
