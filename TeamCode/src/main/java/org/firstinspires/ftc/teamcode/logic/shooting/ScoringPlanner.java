package org.firstinspires.ftc.teamcode.logic.shooting;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.PriorityQueue;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.AutoShoot;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings.Positioning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.driving.PathPlanner;
import org.firstinspires.ftc.teamcode.logic.driving.RouteSweep;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;

/**
 * Finds the closest pose to shoot into a given UP cell: shooter (robot back) aimed at the opening, in a cone in front of it, in range of
 * the shot table, clear of the walls, HIVE and FLOWERS, and with a safe road to it.
 */
public final class ScoringPlanner {
    /** Passes of the aim in {@link #standAt} (the ball exit moves as the robot turns). */
    private static final int AIM_PASSES = 10;

    /** What to search (in, deg). Costs are in inches of driving. */
    public static final class Config {
        /** Ball exit from the rotation center: forward (negative = toward the back), left. */
        public double launchForwardIn, launchLeftIn;
        /** Where the robot's edges lie around its center of rotation. */
        public RobotShape robot;
        /** Ranges to try, from the ball exit to the aim point, and the preferred one. */
        public double rangeMinIn, rangeMaxIn, rangeStepIn, preferredRangeIn;
        /** Half-angle of the shooting cone around the opening's center line. */
        public double coneHalfAngleDeg;
        /** Cost per inch off the preferred range, and per degree off the opening's center line. */
        public double rangeCostPerIn, azimuthCostPerDeg;
        /** The route check forgives this much squeeze, for rounding. */
        public double sweepToleranceIn;
        /** The most degrees per inch of driving a turn squeezed into a route may ask of the robot. */
        public double maxTurnDegPerIn;
        /** Where the whole robot must stay; null = the whole field. AUTO: our half (G402). */
        public Rect area;

        /** The whole cone and the whole shot table, less RANGE_MARGIN_IN at each end. */
        public static Config fromConstants(ShotTable table) {
            Config c = new Config();
            c.launchForwardIn = BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
            c.launchLeftIn = BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN;
            c.robot = RobotShape.fromConstants();
            c.rangeMinIn = table.minRange() + BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
            c.rangeMaxIn = table.maxRange() - BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
            c.rangeStepIn = AutoShoot.SHOOT_RANGE_STEP_IN;
            c.preferredRangeIn = AutoShoot.PREFERRED_RANGE_IN;
            c.coneHalfAngleDeg = AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG;
            c.rangeCostPerIn = AutoShoot.PLAN_RANGE_COST_IN_PER_IN;
            c.azimuthCostPerDeg = AutoShoot.PLAN_AZIMUTH_COST_IN_PER_DEG;
            c.sweepToleranceIn = AutoShoot.PATH_SWEEP_TOLERANCE_IN;
            c.maxTurnDegPerIn = AutoShoot.PATH_MAX_TURN_DEG_PER_IN;
            return c;
        }

        /** TeleOp auto-aim: only an arc at the preferred range, at most ARC_RANGE_BAND_IN closer or farther. */
        public static Config scoringArc(ShotTable table) {
            Config c = fromConstants(table);
            double arc = Math.max(c.rangeMinIn, Math.min(c.rangeMaxIn, AutoShoot.PREFERRED_RANGE_IN));
            double step = Positioning.ARC_RANGE_STEP_IN;
            // whole steps from the arc, so the arc itself is one of the ranges tried
            int below = (int) Math.floor(Math.min(Positioning.ARC_RANGE_BAND_IN, arc - c.rangeMinIn) / step + 1e-9);
            int above = (int) Math.floor(Math.min(Positioning.ARC_RANGE_BAND_IN, c.rangeMaxIn - arc) / step + 1e-9);
            c.rangeMinIn = arc - below * step;
            c.rangeMaxIn = arc + above * step;
            c.rangeStepIn = step;
            c.rangeCostPerIn = Positioning.ARC_RANGE_COST_IN_PER_IN;
            c.preferredRangeIn = arc;
            c.coneHalfAngleDeg = Positioning.ARC_HALF_ANGLE_DEG;
            c.azimuthCostPerDeg = 0.0;
            return c;
        }
    }

    /** Whether the search found a usable pose. */
    public enum Status { OK, NO_FEASIBLE_POSE }

    /** The planner's answer; only {@link #ok}, status and cell mean anything if there is no feasible pose. */
    public static final class Solution {
        public final Status status;
        public final CellSpec cell;
        /** Where to stand and which way to face; null if not OK. */
        public final Pose2 pose;
        /** Distance from the ball exit to the aim point at that pose, in inches. */
        public final double rangeIn;
        /** Angle around the aim point from the opening's center line, in degrees (counter-clockwise positive). */
        public final double azimuthDeg;
        /** Length of the driving route, in inches. */
        public final double travelIn;
        /** The score the search minimized, in "inches of driving". */
        public final double cost;
        /** Points to drive through, ending at the pose (the start is not included). Each is {x, y} in inches. */
        public final List<double[]> waypoints;
        /** The turn window the route was checked with; see {@link Route}. */
        public final double turnHoldIn, turnSettleIn;

        private Solution(CellSpec cell) {
            this(Status.NO_FEASIBLE_POSE, cell, null, 0.0, 0.0, Double.POSITIVE_INFINITY,
                    new Route(new ArrayList<double[]>(), 0.0, 0.0, 0.0));
        }

        private Solution(Status status, CellSpec cell, Pose2 pose, double rangeIn, double azimuthDeg, double cost, Route route) {
            this.status = status;
            this.cell = cell;
            this.pose = pose;
            this.rangeIn = rangeIn;
            this.azimuthDeg = azimuthDeg;
            this.travelIn = route.travelIn;
            this.cost = cost;
            this.waypoints = route.waypoints;
            this.turnHoldIn = route.turnHoldIn;
            this.turnSettleIn = route.turnSettleIn;
        }

        public boolean ok() {
            return status == Status.OK;
        }

        @Override
        public String toString() {
            return ok() ? String.format("%s -> %s range %.1f in, azimuth %.1f deg, travel %.1f in",
                    cell, pose, rangeIn, azimuthDeg, travelIn) : status + " for " + cell;
        }
    }

    /** A wall-checked road, with the turn window it was checked with (the drive has to use the same). */
    public static final class Route {
        /** Points to drive through, ending at the target (the start is not included). Each is {x, y} in inches. */
        public final List<double[]> waypoints;
        /** Length of the road, in inches. */
        public final double travelIn;
        /** Keep the starting heading for this many inches before turning (0 = turn at once). */
        public final double turnHoldIn;
        /** Be finished turning this many inches before the road ends. */
        public final double turnSettleIn;

        private Route(List<double[]> waypoints, double travelIn, double turnHoldIn, double turnSettleIn) {
            this.waypoints = waypoints;
            this.travelIn = travelIn;
            this.turnHoldIn = turnHoldIn;
            this.turnSettleIn = turnSettleIn;
        }

        Route(Pose2 start, List<double[]> waypoints, double turnHoldIn, double turnSettleIn) {
            this(waypoints, PathPlanner.length(start.x, start.y, waypoints), turnHoldIn, turnSettleIn);
        }
    }

    private final Config cfg;
    /** Route finder for the robot as a dot (keep-outs grown by its size). */
    private final PathPlanner travel;
    /** Keep-outs and bounds for standing: the real footprint is tested. */
    private final List<Rect> standingObstacles;
    private final Rect standingBounds;
    /** Wall check of a whole route with the real footprint, and the repairs if it fails. */
    private final RouteSweep sweep;
    private final RouteRepair repair;

    public ScoringPlanner(FieldModel field, Config cfg) {
        this.cfg = cfg;
        Rect room = field.fieldRect();
        if (cfg.area != null) {
            room = new Rect(Math.max(room.minX, cfg.area.minX), Math.min(room.maxX, cfg.area.maxX),
                    Math.max(room.minY, cfg.area.minY), Math.min(room.maxY, cfg.area.maxY));
        }
        double margin = AutoShoot.KEEPOUT_MARGIN_IN;
        double clearance = AutoShoot.WALL_CLEARANCE_IN;
        RouteSweep.Settings settings = RouteSweep.Settings.fromConstants();
        settings.toleranceIn = cfg.sweepToleranceIn;
        sweep = new RouteSweep(room, clearance, field.hardObstacles(), margin, cfg.robot, settings);
        // Reach = radius of the smallest circle around the robot. Obstacles grow by it (the robot may turn while driving); the field
        // shrinks only by the nearest edge, so every pose flush against a wall stays reachable. The route check catches squeezes.
        double reach = sweep.reachIn();
        List<Rect> drivingObstacles = grown(field.hardObstacles(), reach + margin);
        travel = new PathPlanner(room.inflate(-(cfg.robot.smallestExtentIn() + clearance)), drivingObstacles);
        standingObstacles = grown(field.hardObstacles(), margin);
        standingBounds = room.inflate(-clearance);
        Rect turnSafeBounds = room.inflate(-(reach + clearance));
        repair = new RouteRepair(sweep, new PathPlanner(turnSafeBounds, drivingObstacles), turnSafeBounds, field.center(), cfg.maxTurnDegPerIn);
    }

    /** A copy of {@code boxes}, each grown by {@code byIn} inches on every side. */
    private static List<Rect> grown(List<Rect> boxes, double byIn) {
        List<Rect> out = new ArrayList<Rect>();
        for (Rect o : boxes) {
            out.add(o.inflate(byIn));
        }
        return out;
    }

    public Config config() {
        return cfg;
    }

    /** True if HOLD may take the robot there without touching anything: turning on the spot first, or moving and turning at once. */
    public boolean holdIsSafe(Pose2 from, Pose2 to) {
        // no leg is long enough, so this profile is a HOLD: RouteSweep checks it as a spin plus a move
        HeadingProfile together = HeadingProfile.buildWithMinLeg(from, straightTo(to), to.heading, 0.0, 0.0, Double.POSITIVE_INFINITY);
        return spinIsSafe(from, to.heading) && sweep.isSafe(together);
    }

    /**
     * True if a straight DRIVE leg keeps the wall clearance and margins: turning evenly as it drives and, if {@code constant}, also
     * turning on the spot first and then driving at that heading.
     */
    public boolean legIsSafe(Pose2 from, Pose2 to, boolean constant) {
        if (!sweep.isSafe(HeadingProfile.build(from, straightTo(to), to.heading))) {
            return false;
        }
        return !constant || (spinIsSafe(from, to.heading)
                && sweep.isSafe(HeadingProfile.build(from.withHeading(to.heading), straightTo(to), to.heading)));
    }

    private boolean spinIsSafe(Pose2 at, double toHeading) {
        return sweep.isSafe(HeadingProfile.build(at, Collections.<double[]>emptyList(), toHeading));
    }

    private static List<double[]> straightTo(Pose2 to) {
        return Collections.singletonList(new double[]{to.x, to.y});
    }

    /** True if the robot, standing at this pose, is inside the field and clear of the fixed obstacles. */
    public boolean standingPoseFree(Pose2 pose) {
        Rect box = ShotGeometry.footprint(pose, cfg.robot);
        if (box.minX < standingBounds.minX || box.maxX > standingBounds.maxX
                || box.minY < standingBounds.minY || box.maxY > standingBounds.maxY) {
            return false;
        }
        for (Rect o : standingObstacles) {
            if (box.overlaps(o)) {
                return false;
            }
        }
        return true;
    }

    /** One spot to shoot from. {@code cost} starts as the least it can cost (a straight road), then with its road once planned. */
    private static final class Candidate implements Comparable<Candidate> {
        final int order;
        final Pose2 pose;
        final double rangeIn, azimuthRad, extraCost;
        double cost;
        List<double[]> waypoints;

        Candidate(int order, Pose2 pose, double rangeIn, double azimuthRad, double extraCost, double straightIn) {
            this.order = order;
            this.pose = pose;
            this.rangeIn = rangeIn;
            this.azimuthRad = azimuthRad;
            this.extraCost = extraCost;
            this.cost = straightIn + extraCost;
        }

        @Override
        public int compareTo(Candidate o) {
            int byCost = Double.compare(cost, o.cost);
            return byCost != 0 ? byCost : Integer.compare(order, o.order);
        }
    }

    /**
     * The cheapest feasible shooting pose for the cell, or a Solution with status NO_FEASIBLE_POSE. Looks at the cheapest candidates
     * first and stops once no other can win, so the slow road and wall checks run on few of them.
     */
    public Solution solve(Pose2 robot, CellSpec cell) {
        PriorityQueue<Candidate> queue = candidates(robot, cell);
        Solution best = null;
        int bestOrder = 0;
        while (!queue.isEmpty()) {
            Candidate c = queue.poll();
            if (best != null && c.cost > best.cost + 1e-9) {
                break;              // sorted: the rest cost more
            }
            if (c.waypoints == null) {
                if (standingPoseFree(c.pose)) {
                    c.waypoints = travel.plan(robot.x, robot.y, c.pose.x, c.pose.y);
                }
                if (c.waypoints != null) {
                    c.cost = PathPlanner.length(robot.x, robot.y, c.waypoints) + c.extraCost;
                    queue.add(c);   // back in line with its real road
                }
                continue;
            }
            Route route = repair.makeSafe(robot, c.pose, c.waypoints);
            if (route == null) {
                continue;
            }
            double cost = route.travelIn + c.extraCost;
            // on a tie the earliest candidate (nearest the center line) wins
            if (best == null || cost < best.cost - 1e-9 || (cost <= best.cost + 1e-9 && c.order < bestOrder)) {
                best = new Solution(Status.OK, cell, c.pose, c.rangeIn, Math.toDegrees(c.azimuthRad), cost, route);
                bestOrder = c.order;
            }
        }
        return best == null ? new Solution(cell) : best;
    }

    /** Every range and angle in front of the cell, from the center line outward. */
    private PriorityQueue<Candidate> candidates(Pose2 robot, CellSpec cell) {
        PriorityQueue<Candidate> out = new PriorityQueue<Candidate>();
        int coneSteps = (int) Math.floor(cfg.coneHalfAngleDeg / AutoShoot.SHOOT_CONE_STEP_DEG + 1e-9);
        for (double r = cfg.rangeMinIn; r <= cfg.rangeMaxIn + 1e-9; r += cfg.rangeStepIn) {
            out.add(candidate(robot, cell, r, 0.0, out.size()));
            for (int k = 1; k <= coneSteps; k++) {
                double az = Math.toRadians(AutoShoot.SHOOT_CONE_STEP_DEG * k);
                out.add(candidate(robot, cell, r, -az, out.size()));
                out.add(candidate(robot, cell, r, az, out.size()));
            }
        }
        return out;
    }

    /** Ball exit {@code rangeIn} from the aim point, {@code azimuthRad} off the opening's center line. */
    private Candidate candidate(Pose2 robot, CellSpec cell, double rangeIn, double azimuthRad, int order) {
        double dir = cell.facingHeading + azimuthRad;
        double lx = cell.originX + rangeIn * Math.cos(dir);
        double ly = cell.originY + rangeIn * Math.sin(dir);
        Pose2 pose = ShotGeometry.poseForLaunchPoint(lx, ly, cell.originX, cell.originY, cfg.launchForwardIn, cfg.launchLeftIn);
        double extraCost = AutoShoot.PLAN_ROTATION_COST_IN_PER_DEG * Math.toDegrees(Angles.distance(robot.heading, pose.heading))
                + cfg.rangeCostPerIn * Math.abs(rangeIn - cfg.preferredRangeIn)
                + cfg.azimuthCostPerDeg * Math.toDegrees(Math.abs(azimuthRad));
        return new Candidate(order, pose, rangeIn, azimuthRad, extraCost, robot.distanceTo(pose));
    }

    /**
     * AUTO: the answer for a route's own shooting pose (the route checked it). Same spot; the back turned onto the aim point if HOLD can
     * turn it there safely, else the route's heading.
     */
    public Solution standAt(Pose2 robot, CellSpec cell, Pose2 stand) {
        Pose2 aimed = stand;
        for (int i = 0; i < AIM_PASSES; i++) {
            aimed = stand.withHeading(ShotGeometry.aimHeading(aimed, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY));
        }
        Pose2 pose = holdIsSafe(stand, aimed) ? aimed : stand;
        double rangeIn = ShotGeometry.rangeTo(pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
        double azimuthDeg = Math.toDegrees(ShotGeometry.azimuthOffAxis(pose, cfg.launchForwardIn, cfg.launchLeftIn, cell));
        Route route = new Route(robot, straightTo(pose), 0.0, 0.0);
        return new Solution(Status.OK, cell, pose, rangeIn, azimuthDeg, route.travelIn, route);
    }

    /** True if this range (in) is inside the band the planner searches. */
    public boolean inBand(double rangeIn) {
        return rangeIn >= cfg.rangeMinIn - 1e-6 && rangeIn <= cfg.rangeMaxIn + 1e-6;
    }

    /** The same safe road {@link #solve} uses, but to any pose; null if the target does not fit there or no safe road exists. */
    public Route routeTo(Pose2 robot, Pose2 target) {
        if (!standingPoseFree(target)) {
            return null;
        }
        List<double[]> waypoints = travel.plan(robot.x, robot.y, target.x, target.y);
        return waypoints == null ? null : repair.makeSafe(robot, target, waypoints);
    }
}
