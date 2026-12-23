package org.firstinspires.ftc.teamcode.logic.vision;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/** Turns one frame's AprilTags into a {@link ClusterView} per HIVE cell: UP or DOWN, range, turn needed, implied position. */
public final class ClusterAnalyzer {

    public static final class Config {
        /** Ball exit: in forward of the rotation center (negative = behind) and left of the center line. */
        public double launchForwardIn;
        public double launchLeftIn;
        /** The tags must be within this (in) of the UP or the DOWN row height. */
        public double tagHeightToleranceIn;
        /** Tag ID order counts only if the tags are at least this far apart (deg of tx). */
        public double orderMinTxSpanDeg;

        public static Config fromConstants() {
            Config c = new Config();
            c.launchForwardIn = BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
            c.launchLeftIn = BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN;
            c.tagHeightToleranceIn = AutoAimSettings.Tags.TAG_HEIGHT_TOLERANCE_IN;
            c.orderMinTxSpanDeg = AutoAimSettings.Tags.ORDER_MIN_TX_SPAN_DEG;
            return c;
        }
    }

    private final FieldModel field;
    private final Config cfg;

    public ClusterAnalyzer(FieldModel field, Config cfg) {
        this.field = field;
        this.cfg = cfg;
    }

    /** One view per cell of {@code own} that has a tag in the frame. {@code robotHeadingRad}: from the odometry. */
    public List<ClusterView> analyze(Alliance own, double robotHeadingRad, List<TagObservation> tags) {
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

    private ClusterView analyzeCell(CellSpec cell, double heading, List<TagObservation> group) {
        ClusterView.Orientation orientation = orientationOf(cell, group);

        boolean allPositioned = true;
        for (TagObservation t : group) {
            allPositioned &= t.hasPosition;
        }

        if (orientation == ClusterView.Orientation.UP && allPositioned) {
            double cosH = Math.cos(heading);
            double sinH = Math.sin(heading);
            // Field +x direction in the robot frame.
            double exF = cosH;
            double exL = -sinH;
            // Tag-row center in the robot frame: the average of (tag position - its place on the row), so any tags work.
            double cf = 0.0;
            double cl = 0.0;
            for (TagObservation t : group) {
                double s = cell.tagXSign * cell.tagOffsetAlongSticker(cell.tagIndex(t.id));
                cf += t.forwardIn - s * exF;
                cl += t.leftIn - s * exL;
            }
            cf /= group.size();
            cl /= group.size();

            double dOx = cell.originX - cell.axisX;
            double dOy = cell.originY - cell.tagRowY;
            double aimF = cf + (dOx * cosH + dOy * sinH);
            double aimL = cl + (-dOx * sinH + dOy * cosH);

            // Measured from the ball exit. The shooter fires out the back, so aimError = bearing - PI; + = turn counter-clockwise.
            double vf = aimF - cfg.launchForwardIn;
            double vl = aimL - cfg.launchLeftIn;
            double range = Math.hypot(vf, vl);
            double aimError = Angles.error(Math.PI, Math.atan2(vl, vf));

            double impliedX = cell.axisX - (cf * cosH - cl * sinH);
            double impliedY = cell.tagRowY - (cf * sinH + cl * cosH);
            return new ClusterView(cell, group.size(), orientation, true, cf, cl, range,
                    aimError, true, impliedX, impliedY);
        }

        // Only a bearing, and only if UP. Averaged as (sin, cos): the angles sit near +/-PI, where +179 and -179 deg average to 0.
        double meanAzimuthSin = 0.0;
        double meanAzimuthCos = 0.0;
        for (TagObservation t : group) {
            meanAzimuthSin += Math.sin(t.azimuthRad);
            meanAzimuthCos += Math.cos(t.azimuthRad);
        }
        double aimError = Angles.error(Math.PI, Math.atan2(meanAzimuthSin, meanAzimuthCos));
        boolean bearingUsable = orientation == ClusterView.Orientation.UP;
        return new ClusterView(cell, group.size(), orientation, false, Double.NaN, Double.NaN, Double.NaN,
                bearingUsable ? aimError : Double.NaN, bearingUsable, Double.NaN, Double.NaN);
    }

    /** UP / DOWN / UNKNOWN from two clues that must not disagree: tag ID order and tag height. */
    private ClusterView.Orientation orientationOf(CellSpec cell, List<TagObservation> group) {
        // Clue 1: left-to-right order of the tag IDs.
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
                // IDs run left to right = UP, right to left = DOWN.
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

        // Clue 2: tag height (needs 3D positions).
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
                heightImplausible = true;
            }
        }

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
