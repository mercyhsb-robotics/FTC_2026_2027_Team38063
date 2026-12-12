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
 * Turns one camera image's AprilTags into robot poses on the field: one {@link Fix} per HIVE cell in view (any alliance, UP or DOWN).
 * Two or more tags of a cell also measure the heading (the line through them); one tag needs the heading from somewhere else (a hint).
 * Field frame and robot frame as in {@link Pose2}: inches and radians. Pure Java (no FTC SDK).
 */
public final class TagPoseSolver {

    /** A heading needs at least two points: one point can be turned any way. */
    private static final int MIN_TAGS_TO_MEASURE_HEADING = 2;
    /** Below this the tag points sit on top of each other and give no direction. */
    private static final double EPS = 1e-9;

    /** The settings; defaults come from {@code AutoAimSettings}. */
    public static final class Config {
        /** At least this many tags of one cell to measure the heading (never fewer than two are used). */
        public int minTagsForHeading;
        /** A cell's fit with an RMS error above this (in) is thrown away. */
        public double maxResidualIn;
        /** A robot position more than this far outside the field (in) is thrown away. */
        public double fieldMarginIn;
        /** Tags farther than this from the robot center (horizontal in) are not used. */
        public double maxTagRangeIn;
        /** The cell's mean tag height must be this close (in) to its UP or DOWN row, else the cell is skipped. */
        public double tagHeightToleranceIn;

        /** The values from {@code AutoAimSettings}. */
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

    /** One cell's sighting turned into a robot pose on the field. */
    public static final class Fix {
        /** The cell whose tags were used. */
        public final CellSpec cell;
        /** True if the tags were on the DOWN row (decided by their height). */
        public final boolean down;
        /** How many of the cell's tags were used. */
        public final int tagCount;
        /** True if the heading was measured from the tags; false if it is the hint. */
        public final boolean hasHeading;
        /** Field pose of the robot (in, rad); heading = measured one, or the hint. */
        public final Pose2 robot;
        /** RMS distance (in) between the tags as seen and the field map after the fit (0 for one tag). */
        public final double residualIn;
        /** Horizontal distance (in) from the robot center to the nearest tag used. */
        public final double rangeIn;
        /** How far apart (in, along the row) the outermost tags used are: a short span gives a shaky heading. */
        public final double spanIn;

        // Middle of the used tags: robot frame (forward, left) and field (x, y), in inches. Used by atHeading.
        private final double tagsForwardIn;
        private final double tagsLeftIn;
        private final double tagsFieldX;
        private final double tagsFieldY;

        Fix(CellSpec cell, boolean down, int tagCount, boolean hasHeading, double headingRad, double residualIn, double rangeIn,
            double tagsForwardIn, double tagsLeftIn, double tagsFieldX, double tagsFieldY) {
            this(cell, down, tagCount, hasHeading, headingRad, residualIn, rangeIn, tagsForwardIn, tagsLeftIn, tagsFieldX, tagsFieldY,
                    Double.POSITIVE_INFINITY);
        }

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

        /**
         * The robot pose these tags give if the robot's field heading is {@code headingRad}. Only the position changes with it:
         * the robot sits where the tags' middle, seen at that heading, lands on the map.
         */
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
    // Why the last solve dropped a cell (for the driver's screen); empty if none was dropped.
    private String lastSkip = "";

    public TagPoseSolver(FieldModel field, Config cfg) {
        this.field = field;
        this.cfg = cfg;
    }

    /**
     * Groups the tags that have a 3D position by cell (both alliances), picks UP or DOWN by their height and fits each cell.
     * {@code headingHintRad} = field heading for cells with too few tags to measure it (NaN = skip those cells).
     * Drops tags farther than maxTagRangeIn, and fits with too big an error or a robot outside the field (+ margin).
     */
    public List<Fix> solve(List<TagObservation> tags, double headingHintRad) {
        lastSkip = "";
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

    /** Best fix: measured heading first, then most tags, then smallest fit error. Null if there is none. */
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

    /** Why the last {@link #solve} dropped a cell, for the screen; empty if it dropped none. */
    public String lastSkipReason() {
        return lastSkip;
    }

    /** True if fix {@code a} should be used before fix {@code b}. */
    private static boolean better(Fix a, Fix b) {
        if (a.hasHeading != b.hasHeading) {
            return a.hasHeading;
        }
        if (a.tagCount != b.tagCount) {
            return a.tagCount > b.tagCount;
        }
        return a.residualIn < b.residualIn;
    }

    /** The cell's tags with a real 3D position and in range; a tag ID seen twice is used once. */
    private List<TagObservation> usableTagsOf(CellSpec cell, List<TagObservation> tags) {
        List<TagObservation> group = new ArrayList<TagObservation>();
        for (TagObservation t : tags) {
            if (!cell.ownsTag(t.id) || !t.hasPosition || !isFinite(t.forwardIn) || !isFinite(t.leftIn)
                    || !isFinite(t.heightIn) || hasId(group, t.id)) {
                continue;
            }
            if (t.horizontalRangeIn() > cfg.maxTagRangeIn) {
                lastSkip = cell + ": tag " + t.id + " too far";
                continue;
            }
            group.add(t);
        }
        return group;
    }

    /** Fits one cell's tags to the field map; null if the fit is not usable. */
    private Fix fit(CellSpec cell, List<TagObservation> group, double headingHintRad) {
        int n = group.size();

        // UP or DOWN: the row whose height is nearer the mean measured height.
        double meanZ = 0.0;
        for (TagObservation t : group) {
            meanZ += t.heightIn;
        }
        meanZ /= n;
        double upErr = Math.abs(meanZ - cell.tagRowZ);
        double downErr = Math.abs(meanZ - cell.downTagRowZ);
        if (Math.min(upErr, downErr) > cfg.tagHeightToleranceIn) {
            lastSkip = cell + String.format(": tag height %.0f in fits neither row", meanZ);
            return null;
        }
        boolean down = downErr < upErr;
        // The cell turns about an axle along x, so a tag keeps its x; only the row's y changes.
        double rowY = down ? cell.downTagRowY : cell.tagRowY;

        // Middle of the tags: robot frame (forward, left) and field (x, y). Nearest tag for the range.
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
            cx += cell.tagFieldX(cell.tagIndex(t.id));
            nearest = Math.min(nearest, t.horizontalRangeIn());
        }
        cf /= n;
        cl /= n;
        cx /= n;

        // Heading from 2+ tags: the turn that best lays the tags as seen onto the map (2D rigid fit).
        // The row's tags all have the same field y, so each map point is just its x offset bx from the middle.
        // The sums below give field +x as seen by the robot (forward, left) = (cos h, -sin h).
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
            lastSkip = cell + ": " + n + " tag(s), heading unknown";
            return null;
        }

        // Fit error: how far each tag lands from its map spot with this heading (RMS, in).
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
            lastSkip = cell + String.format(": tags fit the map badly (%.1f in)", residual);
            return null;
        }

        Fix fix = new Fix(cell, down, n, measured, heading, residual, nearest, cf, cl, cx, rowY, maxX - minX);
        if (!insideField(fix.robot)) {
            lastSkip = cell + ": robot would be outside the field " + fix.robot;
            return null;
        }
        return fix;
    }

    /** True if the pose is on the field or less than the margin outside it. */
    private boolean insideField(Pose2 p) {
        double lo = -cfg.fieldMarginIn;
        double hi = field.size() + cfg.fieldMarginIn;
        return p.x >= lo && p.x <= hi && p.y >= lo && p.y <= hi;
    }

    /** True if a tag with this ID is already in the list. */
    private static boolean hasId(List<TagObservation> group, int id) {
        for (TagObservation t : group) {
            if (t.id == id) {
                return true;
            }
        }
        return false;
    }

    /** True for a real number (not NaN, not infinite). */
    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
