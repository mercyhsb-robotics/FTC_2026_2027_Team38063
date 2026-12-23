package org.firstinspires.ftc.teamcode.logic.field;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * The parts of the HIVE below a given height, seen from above: two foot bars and four leg stubs ({@link ConvexPolygon}).
 * A low robot can drive in the lane between the feet, so the plain box {@link FieldModel#hiveFrame()} is too big.
 */
public final class HiveSolid {
    private final List<ConvexPolygon> pieces;
    private final double center;

    private HiveSolid(double center, List<ConvexPolygon> pieces) {
        this.center = center;
        this.pieces = Collections.unmodifiableList(pieces);
    }

    /** The solid below {@code heightIn} (the robot's height, in) for a HIVE centered on the field; taller robot, longer leg stubs. */
    public static HiveSolid of(double fieldCenter, double heightIn) {
        List<ConvexPolygon> pieces = new ArrayList<ConvexPolygon>();
        double halfWidth = FieldGeometry.HIVE_FRAME_WIDTH_X_IN / 2.0;
        double halfDepth = FieldGeometry.HIVE_FRAME_DEPTH_Y_IN / 2.0;
        double innerHalfGap = FieldGeometry.HIVE_FOOT_BAR_INNER_HALF_GAP_IN;
        // two foot bars: left and right of the center
        for (int sideX = -1; sideX <= 1; sideX += 2) {
            double inner = fieldCenter + sideX * innerHalfGap;
            double outer = fieldCenter + sideX * halfWidth;
            pieces.add(ConvexPolygon.of(new Rect(inner, outer, fieldCenter - halfDepth, fieldCenter + halfDepth)));
        }
        // four leg stubs: each leg starts on a bar and leans toward the center
        double climb = heightIn - FieldGeometry.HIVE_LEG_FOOT_Z_IN;
        if (climb > 0.0) {
            double r = FieldGeometry.HIVE_LEG_HALF_WIDTH_IN;
            for (int sideX = -1; sideX <= 1; sideX += 2) {
                for (int sideY = -1; sideY <= 1; sideY += 2) {
                    double footX = fieldCenter + sideX * FieldGeometry.HIVE_LEG_FOOT_HALF_SPAN_X_IN;
                    double footY = fieldCenter + sideY * FieldGeometry.HIVE_LEG_FOOT_HALF_SPAN_Y_IN;
                    double topX = footX - sideX * FieldGeometry.HIVE_LEG_LEAN_X_PER_Z * climb;
                    double topY = footY - sideY * FieldGeometry.HIVE_LEG_LEAN_Y_PER_Z * climb;
                    List<Point2> corners = new ArrayList<Point2>();
                    for (int cx = -1; cx <= 1; cx += 2) {
                        for (int cy = -1; cy <= 1; cy += 2) {
                            corners.add(new Point2(footX + cx * r, footY + cy * r));
                            corners.add(new Point2(topX + cx * r, topY + cy * r));
                        }
                    }
                    pieces.add(ConvexPolygon.hull(corners));
                }
            }
        }
        return new HiveSolid(fieldCenter, pieces);
    }

    /** Every solid piece seen from above: two foot bars first, then four leg stubs (none if the robot is lower than a leg's foot). */
    public List<ConvexPolygon> pieces() {
        return pieces;
    }

    /** Gap from a robot footprint to the nearest piece, in inches: positive = clear, 0 = touching, negative = overlap depth. */
    public double signedGap(Footprint footprint) {
        ConvexPolygon robot = footprint.asPolygon();
        double best = Double.POSITIVE_INFINITY;
        for (ConvexPolygon p : pieces) {
            best = Math.min(best, robot.signedGap(p));
        }
        return best;
    }

    /** The narrowest lane, as {min x, max x} (between the leg stub tips): a robot that fits here fits the whole lane. */
    public double[] narrowestLane() {
        double left = Double.NEGATIVE_INFINITY;
        double right = Double.POSITIVE_INFINITY;
        for (ConvexPolygon p : pieces) {
            Rect b = p.bounds();
            if (b.maxX <= center) {
                left = Math.max(left, b.maxX);
            } else {
                right = Math.min(right, b.minX);
            }
        }
        return new double[] {left, right};
    }
}
