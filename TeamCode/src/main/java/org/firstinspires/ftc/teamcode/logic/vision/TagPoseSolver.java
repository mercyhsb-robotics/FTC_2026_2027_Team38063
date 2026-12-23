package org.firstinspires.ftc.teamcode.logic.vision;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Turns one camera image's AprilTags into robot poses on the field: one {@link Fix} per HIVE cell in view (any alliance, UP or DOWN). 2+
 * tags of a cell also measure the heading; one tag needs a heading hint. Field and robot frame: inches, radians.
 */
public final class TagPoseSolver {

    private static final int MIN_TAGS_TO_MEASURE_HEADING = 2;
    /** Tag points closer than this give no direction. */
    private static final double EPS = 1e-9;

    /** The settings; defaults come from {@code AutoAimSettings}. */
    public static final class Config {
        /** Tags of one cell needed to measure the heading (at least two). */
        public int minTagsForHeading;
        /** Largest RMS fit error (in). */
        public double maxResidualIn;
        /** The robot may be this far outside the field (in). */
        public double fieldMarginIn;
        /** Tags farther than this from the robot center (in) are not used. */
        public double maxTagRangeIn;
        /** The mean tag height must be this close (in) to the UP or DOWN row. */
        public double tagHeightToleranceIn;

        public static Config fromConstants() {
            Config c = new Config();
            c.minTagsForHeading = AutoAimSettings.Positioning.MIN_TAGS_FOR_HEADING;
            c.maxResidualIn = AutoAimSettings.Positioning.TAG_FIT_MAX_RESIDUAL_IN;
            c.fieldMarginIn = AutoAimSettings.Positioning.FIELD_MARGIN_IN;
            c.maxTagRangeIn = AutoAimSettings.Tags.TAG_MAX_RANGE_IN;
            c.tagHeightToleranceIn = AutoAimSettings.Tags.TAG_HEIGHT_TOLERANCE_IN;
            return c;
        }
    }

    public static final class Fix {
        public final CellSpec cell;
        /** True if the tags were on the DOWN row. */
        public final boolean down;
        public final int tagCount;
        /** True if the heading was measured from the tags; false if it is the hint. */
        public final boolean hasHeading;
        public final Pose2 robot;
        /** RMS distance (in) between the tags as seen and the field map. */
        public final double residualIn;
        /** Distance (in) from the robot center to the nearest tag. */
        public final double rangeIn;
        /** Distance (in) between the outermost tags used: a short span gives a shaky heading. */
        public final double spanIn;

        // Middle of the used tags: robot frame and field (in).
        private final double tagsForwardIn;
        private final double tagsLeftIn;
        private final double tagsFieldX;
        private final double tagsFieldY;

        Fix(CellSpec cell, boolean down, int tagCount, boolean hasHeading, double headingRad, double residualIn, double rangeIn,
            double tagsForwardIn, double tagsLeftIn, double tagsFieldX, double tagsFieldY, double spanIn) {
            this.spanIn = spanIn;
            this.cell = cell;
            this.down = down;
            this.tagCount = tagCount;
            this.hasHeading = hasHeading;
            this.residualIn = residualIn;
            this.rangeIn = rangeIn;
            this.tagsForwardIn = tagsForwardIn;
            this.tagsLeftIn = tagsLeftIn;
            this.tagsFieldX = tagsFieldX;
            this.tagsFieldY = tagsFieldY;
            this.robot = atHeading(headingRad);
        }

        /** The robot pose these tags give at field heading {@code headingRad}. */
        public Pose2 atHeading(double headingRad) {
            double c = Math.cos(headingRad);
            double s = Math.sin(headingRad);
            return new Pose2(tagsFieldX - (tagsForwardIn * c - tagsLeftIn * s),
                    tagsFieldY - (tagsForwardIn * s + tagsLeftIn * c), headingRad);
        }

        @Override
        public String toString() {
            return cell + (down ? " DOWN, " : " UP, ") + tagCount + " tags" + (hasHeading ? "" : " (hint heading)") + ": "
                    + robot + String.format(" fit %.2f in, nearest %.0f in", residualIn, rangeIn);
        }
    }

    private final FieldModel field;
    private final Config cfg;

    public TagPoseSolver(FieldModel field, Config cfg) {
        this.field = field;
        this.cfg = cfg;
    }

    /**
     * Fits every cell with usable tags. {@code headingHintRad}: field heading for cells with too few tags to measure it (NaN = skip
     * those).
     */
    public List<Fix> solve(List<TagObservation> tags, double headingHintRad) {
        List<Fix> fixes = new ArrayList<Fix>();
        for (Alliance a : Alliance.values()) {
            for (Side s : Side.values()) {
                CellSpec cell = field.cell(a, s);
                List<TagObservation> group = usableTagsOf(cell, tags);
                if (!group.isEmpty()) {
                    Fix f = fit(cell, group, headingHintRad);
                    if (f != null) {
                        fixes.add(f);
                    }
                }
            }
        }
        return fixes;
    }

    /** Best fix: measured heading first, then most tags, then smallest fit error; null if there is none. */
    public static Fix best(List<Fix> fixes) {
        if (fixes == null) {
            return null;
        }
        Fix best = null;
        for (Fix f : fixes) {
            if (best == null || better(f, best)) {
                best = f;
            }
        }
        return best;
    }

    private static boolean better(Fix a, Fix b) {
        if (a.hasHeading != b.hasHeading) {
            return a.hasHeading;
        }
        if (a.tagCount != b.tagCount) {
            return a.tagCount > b.tagCount;
        }
        return a.residualIn < b.residualIn;
    }

    /** The cell's tags with a real 3D position and in range, each ID once. */
    private List<TagObservation> usableTagsOf(CellSpec cell, List<TagObservation> tags) {
        List<TagObservation> group = new ArrayList<TagObservation>();
        for (TagObservation t : tags) {
            if (!cell.ownsTag(t.id) || !t.hasPosition || !isFinite(t.forwardIn) || !isFinite(t.leftIn)
                    || !isFinite(t.heightIn) || hasId(group, t.id)) {
                continue;
            }
            if (t.horizontalRangeIn() > cfg.maxTagRangeIn) {
                continue;
            }
            group.add(t);
        }
        return group;
    }

    /** Fits one cell's tags to the field map; null if the fit is not usable. */
    private Fix fit(CellSpec cell, List<TagObservation> group, double headingHintRad) {
        int n = group.size();

        // UP or DOWN: the row whose height is nearer.
        double meanZ = 0.0;
        for (TagObservation t : group) {
            meanZ += t.heightIn;
        }
        meanZ /= n;
        double upErr = Math.abs(meanZ - cell.tagRowZ);
        double downErr = Math.abs(meanZ - cell.downTagRowZ);
        if (Math.min(upErr, downErr) > cfg.tagHeightToleranceIn) {
            return null;
        }
        boolean down = downErr < upErr;
        // The cell turns about an axle along x: a tag keeps its x, only the row's y changes.
        double rowY = down ? cell.downTagRowY : cell.tagRowY;

        // Middle of the tags, and the nearest one.
        double cf = 0.0;
        double cl = 0.0;
        double cx = 0.0;
        double nearest = Double.POSITIVE_INFINITY;
        double minX = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY;
        for (TagObservation t : group) {
            double tagX = cell.tagFieldX(cell.tagIndex(t.id));
            minX = Math.min(minX, tagX);
            maxX = Math.max(maxX, tagX);
            cf += t.forwardIn;
            cl += t.leftIn;
            cx += tagX;
            nearest = Math.min(nearest, t.horizontalRangeIn());
        }
        cf /= n;
        cl /= n;
        cx /= n;

        // Heading from 2+ tags: the turn that best lays the tags as seen onto the map (2D rigid fit; all tags of a row have the same y).
        boolean measured = false;
        double heading = headingHintRad;
        if (n >= Math.max(MIN_TAGS_TO_MEASURE_HEADING, cfg.minTagsForHeading)) {
            double sumF = 0.0;
            double sumL = 0.0;
            for (TagObservation t : group) {
                double bx = cell.tagFieldX(cell.tagIndex(t.id)) - cx;
                sumF += (t.forwardIn - cf) * bx;
                sumL += (t.leftIn - cl) * bx;
            }
            if (Math.hypot(sumF, sumL) > EPS) {
                heading = Math.atan2(-sumL, sumF);
                measured = true;
            }
        }
        if (!measured && Double.isNaN(headingHintRad)) {
            return null;
        }

        // Fit error: how far each tag lands from its map spot (RMS, in).
        double c = Math.cos(heading);
        double s = Math.sin(heading);
        double sumSq = 0.0;
        for (TagObservation t : group) {
            double af = t.forwardIn - cf;
            double al = t.leftIn - cl;
            double ex = af * c - al * s - (cell.tagFieldX(cell.tagIndex(t.id)) - cx);
            double ey = af * s + al * c;
            sumSq += ex * ex + ey * ey;
        }
        double residual = Math.sqrt(sumSq / n);
        if (residual > cfg.maxResidualIn) {
            return null;
        }

        Fix fix = new Fix(cell, down, n, measured, heading, residual, nearest, cf, cl, cx, rowY, maxX - minX);
        if (!insideField(fix.robot)) {
            return null;
        }
        return fix;
    }

    private boolean insideField(Pose2 p) {
        double lo = -cfg.fieldMarginIn;
        double hi = field.size() + cfg.fieldMarginIn;
        return p.x >= lo && p.x <= hi && p.y >= lo && p.y <= hi;
    }

    private static boolean hasId(List<TagObservation> group, int id) {
        for (TagObservation t : group) {
            if (t.id == id) {
                return true;
            }
        }
        return false;
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
