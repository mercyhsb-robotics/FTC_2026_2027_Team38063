package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/** The field as one alliance sees it. Constants are for RED; BLUE is the half turn. */
public final class AllianceField {
    private final FieldModel model;
    private final Alliance alliance;
    private final double size;
    private final double center;
    private final List<Rect> plates;

    public AllianceField(FieldModel model, Alliance alliance) {
        this.model = model;
        this.alliance = alliance;
        this.size = model.size();
        this.center = model.center();
        List<Rect> built = new ArrayList<Rect>();
        for (int i = 0; i < FieldGeometry.FLOWER_CENTERS_IN.length; i++) {
            built.add(alongWallBox(flowerWallPoint(i), flowerInward(i), FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0,
                    FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN));
        }
        this.plates = Collections.unmodifiableList(built);
    }

    public Alliance alliance() {
        return alliance;
    }

    public FieldModel model() {
        return model;
    }

    public Rect fieldRect() {
        return model.fieldRect();
    }

    public Rect hiveFrame() {
        return model.hiveFrame();
    }

    /** The HIVE frame plus the keep-out margin; the gap under the frame counts as solid. */
    public Rect hiveKeepOut() {
        return model.hiveFrame().inflate(AutoPlanning.Checker.HIVE_KEEPOUT_MARGIN_IN);
    }

    /** The four FLOWER plates (no margin), in FLOWER_CENTERS_IN order. */
    public List<Rect> flowerPlates() {
        return plates;
    }

    public Rect flowerPlate(int index) {
        return plates.get(index);
    }

    /** A FLOWER plate plus the keep-out margin. */
    public Rect flowerKeepOut(int index) {
        return plates.get(index).inflate(AutoPlanning.Checker.FLOWER_KEEPOUT_MARGIN_IN);
    }

    /** A FLOWER's wall bracket, 11.44 to 11.84 in above the tile. */
    public Rect flowerBracket(int index) {
        return alongWallBox(flowerWallPoint(index), flowerInward(index), FieldGeometry.FLOWER_BRACKET_ALONG_WALL_IN / 2.0,
                FieldGeometry.FLOWER_BRACKET_PROTRUSION_IN);
    }

    public Point2 flowerCenter(int index) {
        double[] c = FieldGeometry.FLOWER_CENTERS_IN[index];
        return new Point2(c[0], c[1]);
    }

    /** Unit vector from the FLOWER's wall into the field. */
    public Point2 flowerInward(int index) {
        Point2 c = flowerCenter(index);
        double toLeft = c.x;
        double toRight = size - c.x;
        double toAudience = c.y;
        double toRear = size - c.y;
        double nearest = Math.min(Math.min(toLeft, toRight), Math.min(toAudience, toRear));
        if (nearest == toLeft) {
            return new Point2(1.0, 0.0);
        }
        if (nearest == toRight) {
            return new Point2(-1.0, 0.0);
        }
        if (nearest == toAudience) {
            return new Point2(0.0, 1.0);
        }
        return new Point2(0.0, -1.0);
    }

    /** The wall point straight behind the FLOWER's POLLEN stack. */
    public Point2 flowerWallPoint(int index) {
        Point2 c = flowerCenter(index);
        Point2 n = flowerInward(index);
        double out = FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN;
        return new Point2(c.x - n.x * out, c.y - n.y * out);
    }

    /** Distance (in) of a point from the FLOWER's wall. */
    public double flowerWallDistance(int index, Point2 p) {
        Point2 w = flowerWallPoint(index);
        Point2 n = flowerInward(index);
        return (p.x - w.x) * n.x + (p.y - w.y) * n.y;
    }

    /** Signed distance (in) along the wall from the FLOWER's center line. */
    public double flowerLateral(int index, Point2 p) {
        Point2 c = flowerCenter(index);
        Point2 n = flowerInward(index);
        return (p.x - c.x) * -n.y + (p.y - c.y) * n.x;
    }

    /** Heading (rad) facing the FLOWER's wall squarely. */
    public double flowerFacingHeading(int index) {
        Point2 n = flowerInward(index);
        return Math.atan2(-n.y, -n.x);
    }

    /** Field pose from inches out from the FLOWER's wall, inches along it (+ = CCW) and a heading (rad) from inward. */
    public Pose2 flowerPose(int index, double depthIn, double alongIn, double wallHeadingRad) {
        Point2 n = flowerInward(index);
        Point2 w = flowerWallPoint(index);
        double x = w.x + n.x * depthIn - n.y * alongIn;
        double y = w.y + n.y * depthIn + n.x * alongIn;
        return new Pose2(x, y, Math.atan2(n.y, n.x) + wallHeadingRad);
    }

    private static Rect alongWallBox(Point2 wall, Point2 n, double half, double depth) {
        // n points into the field; (-n.y, n.x) runs along the wall
        double ax = wall.x - n.y * half;
        double ay = wall.y + n.x * half;
        double bx = wall.x + n.x * depth + n.y * half;
        double by = wall.y + n.y * depth - n.x * half;
        return new Rect(ax, bx, ay, by);
    }

    public boolean isOwnFlower(int index) {
        return isOwnSide(flowerCenter(index).x);
    }

    public Rect ownHalf() {
        return alliance == Alliance.RED ? new Rect(0, center, 0, size) : new Rect(center, size, 0, size);
    }

    /** Our half, cut back from the center line by the margin (in). */
    public Rect ownHalf(double lineMarginIn) {
        return alliance == Alliance.RED ? new Rect(0, center - lineMarginIn, 0, size) : new Rect(center + lineMarginIn, size, 0, size);
    }

    public boolean isOwnSide(double x) {
        return alliance == Alliance.RED ? x <= center + 1e-9 : x >= center - 1e-9;
    }

    /** Inches past the center line into the opponent half (negative on our side). */
    public double pastCenterLine(double x) {
        return alliance == Alliance.RED ? x - center : center - x;
    }

    /** Inches the robot outline reaches into the opponent half. */
    public double bodyPastCenterLine(Footprint fp) {
        Rect b = fp.bounds();
        return alliance == Alliance.RED ? b.maxX - center : center - b.minX;
    }

    public Rect loadingZone(Alliance a) {
        Rect red = new Rect(FieldGeometry.RED_LOADING_ZONE_X_MIN_IN, FieldGeometry.RED_LOADING_ZONE_X_MAX_IN,
                FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN, FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN);
        return a == Alliance.RED ? red : red.rotated180(center, center);
    }

    public Rect garden(Alliance a) {
        Rect red = new Rect(FieldGeometry.RED_GARDEN_X_MIN_IN, FieldGeometry.RED_GARDEN_X_MAX_IN,
                FieldGeometry.RED_GARDEN_Y_MIN_IN, FieldGeometry.RED_GARDEN_Y_MAX_IN);
        return a == Alliance.RED ? red : red.rotated180(center, center);
    }

    /** The 4 GARDEN POLLEN at match start. */
    public List<Point2> gardenPollen(Alliance a) {
        List<Point2> out = new ArrayList<Point2>();
        for (double x : FieldGeometry.RED_GARDEN_POLLEN_X_IN) {
            Point2 red = new Point2(x, FieldGeometry.RED_GARDEN_POLLEN_Y_IN);
            out.add(a == Alliance.RED ? red : new Point2(size - red.x, size - red.y));
        }
        return Collections.unmodifiableList(out);
    }

    public Rect ownLoadingZone() {
        return loadingZone(alliance);
    }

    public Rect ownGarden() {
        return garden(alliance);
    }

    /** The middle of our GARDEN POLLEN line. */
    public Point2 ownGardenPollenCenter() {
        List<Point2> p = gardenPollen(alliance);
        double sx = 0;
        double sy = 0;
        for (Point2 q : p) {
            sx += q.x;
            sy += q.y;
        }
        return new Point2(sx / p.size(), sy / p.size());
    }

    public CellSpec cell(Side side) {
        return model.cell(alliance, side);
    }

    public Side initialUpSide() {
        return model.initialUpSide(alliance);
    }

    /** Plan view footprint of a cell. */
    public Rect cellPlan(Alliance a, Side side, boolean up) {
        if (a == Alliance.BLUE) {
            // the half turn of the opposite red cell
            return cellPlan(Alliance.RED, side.opposite(), up).rotated180(center, center);
        }
        double near = up ? FieldGeometry.UP_CELL_PLAN_OUT_NEAR_IN : FieldGeometry.DOWN_CELL_PLAN_OUT_NEAR_IN;
        double far = up ? FieldGeometry.UP_CELL_PLAN_OUT_FAR_IN : FieldGeometry.DOWN_CELL_PLAN_OUT_FAR_IN;
        double axis = FieldGeometry.RED_HIVE_AXIS_X_IN;
        double half = FieldGeometry.CELL_PLAN_WIDTH_X_IN / 2.0;
        double y0 = center + side.ySign() * near;
        double y1 = center + side.ySign() * far;
        return new Rect(axis - half, axis + half, y0, y1);
    }

    /** Where POLLEN lands when the cell on this side tips down (G409). */
    public Rect spillZone(Alliance a, Side side) {
        if (a == Alliance.BLUE) {
            return spillZone(Alliance.RED, side.opposite()).rotated180(center, center);
        }
        double margin = GameRules.TIP_SPILL_MARGIN_IN;
        double axis = FieldGeometry.RED_HIVE_AXIS_X_IN;
        double half = FieldGeometry.CELL_PLAN_WIDTH_X_IN / 2.0;
        double nearOut = FieldGeometry.UP_CELL_PLAN_OUT_NEAR_IN - margin;
        double farOut = GameRules.TIP_SPILL_REACH_IN;
        return new Rect(axis - half - margin, axis + half + margin, center + side.ySign() * nearOut, center + side.ySign() * farOut);
    }

    /** The FLOWER within the matching radius of the point, or -1. */
    public int nearestFlower(Point2 p) {
        int best = -1;
        double bestDist = AutoPlanning.Checker.INTAKE_TARGET_MATCH_RADIUS_IN;
        for (int i = 0; i < FieldGeometry.FLOWER_CENTERS_IN.length; i++) {
            double d = flowerCenter(i).distanceTo(p);
            if (d <= bestDist) {
                bestDist = d;
                best = i;
            }
        }
        return best;
    }

    /** The alliance whose GARDEN is within the matching radius, or null. */
    public Alliance nearestGarden(Point2 p) {
        Alliance best = null;
        double bestDist = AutoPlanning.Checker.INTAKE_TARGET_MATCH_RADIUS_IN;
        for (Alliance a : Alliance.values()) {
            Rect g = garden(a);
            double dx = Math.max(Math.max(g.minX - p.x, 0.0), p.x - g.maxX);
            double dy = Math.max(Math.max(g.minY - p.y, 0.0), p.y - g.maxY);
            double d = Math.hypot(dx, dy);
            if (d <= bestDist) {
                bestDist = d;
                best = a;
            }
        }
        return best;
    }

    public Pose2 nominalShootPose(Side side) {
        return RouteShotGeometry.nominalPose(cell(side));
    }
}
