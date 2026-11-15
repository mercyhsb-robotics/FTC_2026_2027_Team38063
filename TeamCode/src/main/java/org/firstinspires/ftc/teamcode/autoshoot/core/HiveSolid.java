package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * The parts of the HIVE below a given height, seen from above: two foot bars and four leg stubs ({@link ConvexPolygon}).
 * A low robot can drive in the lane between the feet, so the plain box {@link FieldModel#hiveFrame()} is too big.
 */
public final class HiveSolid {
    private final double heightIn;
    private final List<ConvexPolygon> pieces;
    private final Rect envelope;
    private final double center;

    private HiveSolid(double center, double heightIn, List<ConvexPolygon> pieces, Rect envelope) {
        this.center = center;
        this.heightIn = heightIn;
        this.pieces = Collections.unmodifiableList(pieces);
        this.envelope = envelope;
    }

    /**
     * The solid below {@code heightIn} for a HIVE frame centered on the field center (a taller robot gets longer leg stubs).
     *
     * @param fieldCenter the field center on both axes, in inches
     * @param heightIn    the robot's height in inches: HIVE parts higher than this do not count
     */
    public static HiveSolid of(double fieldCenter, double heightIn) {
        List<ConvexPolygon> pieces = new ArrayList<ConvexPolygon>();
        double halfWidth = BioBuzzConstants.Field.HIVE_FRAME_WIDTH_X_IN / 2.0;
        double halfDepth = BioBuzzConstants.Field.HIVE_FRAME_DEPTH_Y_IN / 2.0;
        double innerHalfGap = BioBuzzConstants.Field.HIVE_FOOT_BAR_INNER_HALF_GAP_IN;
        // two foot bars: left and right of the center
        for (int sideX = -1; sideX <= 1; sideX += 2) {
            double inner = fieldCenter + sideX * innerHalfGap;
            double outer = fieldCenter + sideX * halfWidth;
            pieces.add(ConvexPolygon.of(new Rect(inner, outer, fieldCenter - halfDepth, fieldCenter + halfDepth)));
        }
        // four leg stubs: each leg starts on a bar and leans toward the center
        double climb = heightIn - BioBuzzConstants.Field.HIVE_LEG_FOOT_Z_IN;
        if (climb > 0.0) {
            double r = BioBuzzConstants.Field.HIVE_LEG_HALF_WIDTH_IN;
            for (int sideX = -1; sideX <= 1; sideX += 2) {
                for (int sideY = -1; sideY <= 1; sideY += 2) {
                    double footX = fieldCenter + sideX * BioBuzzConstants.Field.HIVE_LEG_FOOT_HALF_SPAN_X_IN;
                    double footY = fieldCenter + sideY * BioBuzzConstants.Field.HIVE_LEG_FOOT_HALF_SPAN_Y_IN;
                    double topX = footX - sideX * BioBuzzConstants.Field.HIVE_LEG_LEAN_X_PER_Z * climb;
                    double topY = footY - sideY * BioBuzzConstants.Field.HIVE_LEG_LEAN_Y_PER_Z * climb;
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
        Rect envelope = pieces.get(0).bounds();
        double minX = envelope.minX;
        double maxX = envelope.maxX;
        double minY = envelope.minY;
        double maxY = envelope.maxY;
        for (ConvexPolygon p : pieces) {
            Rect b = p.bounds();
            minX = Math.min(minX, b.minX);
            maxX = Math.max(maxX, b.maxX);
            minY = Math.min(minY, b.minY);
            maxY = Math.max(maxY, b.maxY);
        }
        return new HiveSolid(fieldCenter, heightIn, pieces, new Rect(minX, maxX, minY, maxY));
    }

    /** The robot height this solid is for, in inches. */
    public double heightIn() {
        return heightIn;
    }

    /** Every solid piece seen from above: two foot bars first, then four leg stubs (none if the robot is lower than a leg's foot). */
    public List<ConvexPolygon> pieces() {
        return pieces;
    }

    /** The box around all pieces (for the real HIVE, the footprint of the two foot bars). */
    public Rect envelope() {
        return envelope;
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

    /** Open floor in row {@code y} as {min x, max x}, between the nearest solid on each side; null outside the frame. */
    public double[] laneAtRow(double y) {
        double left = Double.NEGATIVE_INFINITY;
        double right = Double.POSITIVE_INFINITY;
        boolean inside = false;
        for (ConvexPolygon p : pieces) {
            double[] range = p.xRangeAt(y);
            if (range == null) {
                continue;
            }
            inside = true;
            if (p.bounds().maxX <= center) {
                left = Math.max(left, range[1]);
            } else {
                right = Math.min(right, range[0]);
            }
        }
        return inside ? new double[] {left, right} : null;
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

    /** The solid turned half a turn about the field center (the same solid; kept so a test can prove it). */
    public List<ConvexPolygon> halfTurnedPieces() {
        List<ConvexPolygon> out = new ArrayList<ConvexPolygon>();
        for (ConvexPolygon p : pieces) {
            out.add(p.rotated180(center, center));
        }
        return out;
    }
}
