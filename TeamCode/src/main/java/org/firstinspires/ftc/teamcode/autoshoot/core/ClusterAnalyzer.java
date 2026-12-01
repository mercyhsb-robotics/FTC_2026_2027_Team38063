package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Turns one frame's AprilTags into a {@link ClusterView} per HIVE cell: UP or DOWN, range to the aim point, turn needed, implied position.
 * UP/DOWN uses the tag ID order along tx (deg right of image center) and, with 3D positions, the tag height.
 */
public final class ClusterAnalyzer {

    /** Numbers the analyzer needs from outside the field model. */
    public static final class Config {
        /** Ball exit position: inches forward of the robot's rotation center (negative: shooter fires out the back). */
        public double launchForwardIn;
        /** Ball exit position: inches left of the robot's center line (negative = right). */
        public double launchLeftIn;
        /** Largest distance of the tag height from the UP or DOWN row before the cluster is not trusted, in inches. */
        public double tagHeightToleranceIn;
        /** Tag ID order is used only if the tags are at least this far apart, in degrees of tx. */
        public double orderMinTxSpanDeg;

        /** The values from {@code BioBuzzConstants}. */
        public static Config fromConstants() {
            Config c = new Config();
            c.launchForwardIn = BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
            c.launchLeftIn = BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN;
            c.tagHeightToleranceIn = BioBuzzConstants.Vision.TAG_HEIGHT_TOLERANCE_IN;
            c.orderMinTxSpanDeg = BioBuzzConstants.Vision.ORDER_MIN_TX_SPAN_DEG;
            return c;
        }
    }

    private final FieldModel field;
    private final Config cfg;

    public ClusterAnalyzer(FieldModel field, Config cfg) {
        this.field = field;
        this.cfg = cfg;
    }

    /**
     * Groups the frame's tags by cell and analyzes each group; call once per loop.
     *
     * @param own the alliance we shoot into (the other alliance's tags are ignored)
     * @param robotHeadingRad robot heading from odometry, radians, counter-clockwise from +x
     * @return one view per cell of {@code own} that has a tag in the frame
     */
    public List<ClusterView> analyze(Alliance own, double robotHeadingRad, List<TagObservation> tags) {
        // One bucket of tags per side of our HIVE; other tags are skipped.
        List<List<TagObservation>> bySide = new ArrayList<List<TagObservation>>();
        for (int i = 0; i < Side.values().length; i++) {
            bySide.add(new ArrayList<TagObservation>());
        }
        for (TagObservation t : tags) {
            CellSpec cell = field.cellForTag(t.id);
            if (cell != null && cell.alliance == own) {
                bySide.get(cell.side.ordinal()).add(t);
            }
        }
        List<ClusterView> views = new ArrayList<ClusterView>();
        for (Side side : Side.values()) {
            List<TagObservation> group = bySide.get(side.ordinal());
            if (!group.isEmpty()) {
                views.add(analyzeCell(field.cell(own, side), robotHeadingRad, group));
            }
        }
        return views;
    }

    /**
     * Like {@link #analyze} but for the cells of BOTH alliances: the position fix can use any HIVE cell that is UP, red or blue,
     * so odometry is corrected on both sides of the field whatever the alliance. Shooting still uses {@link #analyze} (own cells only).
     */
    public List<ClusterView> analyzeBothAlliances(double robotHeadingRad, List<TagObservation> tags) {
        List<ClusterView> views = new ArrayList<ClusterView>();
        for (Alliance a : Alliance.values()) {
            views.addAll(analyze(a, robotHeadingRad, tags));
        }
        return views;
    }

    /** Analyzes ONE cell: UP/DOWN first, then (only if UP) range, aim and implied position. */
    private ClusterView analyzeCell(CellSpec cell, double heading, List<TagObservation> group) {
        ClusterView.Orientation orientation = orientationOf(cell, group);

        // Average as (sin, cos): angles sit near +/-PI (camera looks out the back), where a plain average of +179 and -179 deg gives 0,
        // not 180.
        double meanAzimuthSin = 0.0;
        double meanAzimuthCos = 0.0;
        for (TagObservation t : group) {
            meanAzimuthSin += Math.sin(t.azimuthRad);
            meanAzimuthCos += Math.cos(t.azimuthRad);
        }
        double meanAzimuth = Math.atan2(meanAzimuthSin, meanAzimuthCos);

        // Range and position need a 3D position for every tag ("Full 3D" pipeline).
        boolean allPositioned = true;
        for (TagObservation t : group) {
            allPositioned &= t.hasPosition;
        }

        if (orientation == ClusterView.Orientation.UP && allPositioned) {
            double cosH = Math.cos(heading);
            double sinH = Math.sin(heading);
            // Field +x direction in the robot frame (forward, left).
            double exF = cosH;
            double exL = -sinH;
            // Tag-row center, robot frame (cf = forward, cl = left): average of (tag position - its sticker offset), so any tags work.
            double cf = 0.0;
            double cl = 0.0;
            for (TagObservation t : group) {
                double s = cell.tagXSign * cell.tagOffsetAlongSticker(cell.tagIndex(t.id));
                cf += t.forwardIn - s * exF;
                cl += t.leftIn - s * exL;
            }
            cf /= group.size();
            cl /= group.size();

            // Tag-row center to aim point, in the robot frame.
            double dOx = cell.originX - cell.axisX;
            double dOy = cell.originY - cell.tagRowY;
            double aimF = cf + (dOx * cosH + dOy * sinH);
            double aimL = cl + (-dOx * sinH + dOy * cosH);

            // Measured from the ball exit. The shooter fires out the back (PI in the robot frame), so aimError = bearing - PI;
            // positive = turn counter-clockwise.
            double vf = aimF - cfg.launchForwardIn;
            double vl = aimL - cfg.launchLeftIn;
            double range = Math.hypot(vf, vl);
            double aimError = Angles.error(Math.PI, Math.atan2(vl, vf));

            double impliedX = cell.axisX - (cf * cosH - cl * sinH);
            double impliedY = cell.tagRowY - (cf * sinH + cl * cosH);
            return new ClusterView(cell, group.size(), orientation, true, cf, cl, range,
                    aimError, true, impliedX, impliedY);
        }

        // No 3D position, or not UP: only a bearing, and only if UP (never aim at a DOWN or unknown cell).
        double aimError = Angles.error(Math.PI, meanAzimuth);
        boolean bearingUsable = orientation == ClusterView.Orientation.UP;
        return new ClusterView(cell, group.size(), orientation, false, Double.NaN, Double.NaN, Double.NaN,
                bearingUsable ? aimError : Double.NaN, bearingUsable, Double.NaN, Double.NaN);
    }

    /** Decides UP / DOWN / UNKNOWN from two clues: tag ID order and tag height. */
    private ClusterView.Orientation orientationOf(CellSpec cell, List<TagObservation> group) {
        // Clue 1: left-to-right order of the tag IDs (needs two tags far enough apart in tx).
        ClusterView.Orientation byOrder = ClusterView.Orientation.UNKNOWN;
        if (group.size() >= 2) {
            double meanIdx = 0.0;
            double meanTx = 0.0;
            double minTx = Double.POSITIVE_INFINITY;
            double maxTx = Double.NEGATIVE_INFINITY;
            for (TagObservation t : group) {
                meanIdx += cell.tagIndex(t.id);
                meanTx += t.txDeg;
                minTx = Math.min(minTx, t.txDeg);
                maxTx = Math.max(maxTx, t.txDeg);
            }
            meanIdx /= group.size();
            meanTx /= group.size();
            if (maxTx - minTx >= cfg.orderMinTxSpanDeg) {
                // slope > 0: tx rises with the tag index = IDs run left to right = UP; slope < 0 = DOWN.
                double slope = 0.0;
                for (TagObservation t : group) {
                    slope += (cell.tagIndex(t.id) - meanIdx) * (t.txDeg - meanTx);
                }
                if (slope > 0.0) {
                    byOrder = ClusterView.Orientation.UP;
                } else if (slope < 0.0) {
                    byOrder = ClusterView.Orientation.DOWN;
                }
            }
        }

        // Clue 2: tag height (needs 3D positions). The UP row is about 50 in high, the DOWN row about 36 in.
        ClusterView.Orientation byHeight = ClusterView.Orientation.UNKNOWN;
        boolean heights = true;
        double meanZ = 0.0;
        for (TagObservation t : group) {
            heights &= t.hasPosition;
            meanZ += t.heightIn;
        }
        boolean heightImplausible = false;
        if (heights) {
            meanZ /= group.size();
            double upErr = Math.abs(meanZ - cell.tagRowZ);
            double downErr = Math.abs(meanZ - cell.downTagRowZ);
            if (Math.min(upErr, downErr) <= cfg.tagHeightToleranceIn) {
                byHeight = upErr < downErr ? ClusterView.Orientation.UP : ClusterView.Orientation.DOWN;
            } else {
                heightImplausible = true;     // fits neither row: bad reading
            }
        }

        // Combine: a height that fits neither row = UNKNOWN; one clue = use it; two clues must agree, else UNKNOWN.
        if (heightImplausible) {
            return ClusterView.Orientation.UNKNOWN;
        }
        if (byOrder == ClusterView.Orientation.UNKNOWN) {
            return byHeight;
        }
        if (byHeight == ClusterView.Orientation.UNKNOWN || byHeight == byOrder) {
            return byOrder;
        }
        return ClusterView.Orientation.UNKNOWN;
    }
}
