package org.firstinspires.ftc.teamcode.hardware;

import java.util.List;

import com.pedropathing.api.Paths;
import com.pedropathing.config.ConfigVar;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;
import org.firstinspires.ftc.teamcode.logic.run.DriveCommand;

/**
 * The only class that talks to Pedro Pathing. It owns the drive motors: never write drive power from another class.
 * Inches, radians, odometry frame. AUTO moves carry speed limits ({@link LegMotion}); TeleOp moves never do.
 */
public final class PedroDrive {
    /** Re-issue a hold only if the target moved more than this (in, rad); re-issuing resets Pedro. */
    private static final double HOLD_REISSUE_IN = 0.05;
    private static final double HOLD_REISSUE_RAD = Math.toRadians(0.25);

    // What we last told the follower (NONE = nothing, or the pose was just reset).
    private enum Applied { NONE, MANUAL, FOLLOW, HOLD, LEG }

    private final Follower follower;
    private Applied applied = Applied.NONE;
    // The command being run (only the one matching `applied`); lists and legs are compared by identity.
    private List<double[]> activeRoute;
    private DrivePath activeLeg;
    private Pose2 lastHold;
    // Pedro's max velocity setting (in/s), or null: then AUTO moves have no speed limits.
    private ConfigVar<Double> maxVelocity;
    // The speed limit of the AUTO move being driven (null = none), and the path length after each of its pieces (in).
    private LegLimits limits;
    private double[] lengthAfterIn;
    // False = draw nothing on the laptop (BioBuzzRobot draws the field pose itself).
    private boolean dashboard = true;

    public PedroDrive(Follower follower) {
        this.follower = follower;
        LegLimits.revertLeftover();       // an auto that stopped mid-move must not leave its limits for this OpMode
    }

    /** AUTO only: lets each move set Pedro's max velocity (in/s) for its top speed, gentle start and stop. Returns this. */
    public PedroDrive withAutoLimits(ConfigVar<Double> maxVelocityConstraint) {
        this.maxVelocity = maxVelocityConstraint;
        return this;
    }

    /** Puts back Pedro's max velocity if an AUTO stopped in the middle of a move. Call before Pedro is used (Constants.create does). */
    public static void releaseAutoLimits() {
        LegLimits.revertLeftover();
    }

    /** Draw nothing on the laptop dashboard. Returns this. */
    public PedroDrive withoutDashboard() {
        this.dashboard = false;
        return this;
    }

    /** Runs the localizer and the motors. Call once per loop, first. */
    public void update() {
        if (limits != null) {
            limits.update(System.nanoTime(), remainingOnPathIn());   // ramps up by the clock, slows down by the distance left
        }
        follower.update();
        if (dashboard) {
            // 0 tags: odometry only. No extra hub read.
            Velocity v = follower.velocity();
            DashboardHooks.pose(pose(), v.vx, v.vy, v.omega, 0);
        }
    }

    /** Odometry pose: inches and radians, heading in (-PI, PI]. */
    public Pose2 pose() {
        Pose p = follower.pose();
        return new Pose2(p.x(), p.y(), p.heading());
    }

    /** in/s */
    public double speedInPerSec() {
        return Math.hypot(follower.velocity().vx, follower.velocity().vy);
    }

    /** in/s along odometry x */
    public double vxInPerSec() {
        return follower.velocity().vx;
    }

    /** in/s along odometry y */
    public double vyInPerSec() {
        return follower.velocity().vy;
    }

    /** rad/s (callers only use its size) */
    public double omegaRadPerSec() {
        return follower.velocity().omega;
    }

    /** Tells odometry the real pose (in, rad). */
    public void setPose(Pose2 pose) {
        follower.setPose(new Pose(pose.x, pose.y, pose.heading));
        applied = Applied.NONE;
    }

    /** Robot-centric power, each -1..1: forward +, strafe + = LEFT, turn + = counter-clockwise. */
    public void manualPower(double forward, double strafe, double turn) {
        // Pedro's motors KEEP their last power on NaN, so a NaN would turn "stop" into "keep turning".
        follower.manual(finiteOrZero(forward), finiteOrZero(strafe), finiteOrZero(turn));
        remember(Applied.MANUAL, null, null, null);
    }

    /** 0 for NaN or infinite, else the value. */
    private static double finiteOrZero(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? 0.0 : v;
    }

    /** Holds a pose. Re-issued only when the target moves (re-issuing resets Pedro). */
    private void hold(Pose2 target) {
        boolean same = applied == Applied.HOLD && lastHold != null
                && lastHold.distanceTo(target) <= HOLD_REISSUE_IN
                && Angles.distance(lastHold.heading, target.heading) <= HOLD_REISSUE_RAD
                && follower.holding();
        if (same) {
            return;
        }
        follower.hold(new Pose(target.x, target.y, target.heading));
        if (dashboard) {
            DashboardHooks.target(target);
        }
        remember(Applied.HOLD, null, null, target);
    }

    /**
     * Follows {@code {x, y}} waypoints (in, last = destination), ending at {@code endHeadingRad}. Keeps the start heading for the
     * first {@code turnHoldIn} in, done turning by the last {@code turnSettleIn} in. {@code motion} (AUTO, may be null) limits speed.
     */
    private void follow(List<double[]> waypoints, double endHeadingRad, double turnHoldIn, double turnSettleIn, LegMotion motion) {
        // same list = already driving it
        if (applied == Applied.FOLLOW && waypoints == activeRoute) {
            return;
        }
        Pose2 start = pose();
        if (waypoints.isEmpty()) {
            hold(new Pose2(start.x, start.y, endHeadingRad));
            return;
        }
        Path path = buildPath(start, waypoints, endHeadingRad, turnHoldIn, turnSettleIn);
        double[] last = waypoints.get(waypoints.size() - 1);
        if (path == null) {
            hold(new Pose2(last[0], last[1], endHeadingRad));
            return;
        }
        double[] first = waypoints.get(0);
        follower.follow(withLimits(path, motion, Math.atan2(first[1] - start.y, first[0] - start.x)));
        if (dashboard) {
            DashboardHooks.route(start, waypoints);
            DashboardHooks.target(new Pose2(last[0], last[1], endHeadingRad));
        }
        remember(Applied.FOLLOW, waypoints, null, null);
    }

    /**
     * Follows one DRIVE leg as one Pedro path. {@code motion} = top speed, start and stop limits; null = a cap at
     * {@code speedFraction} (0-1] of the cruise speed.
     */
    private void followLeg(DrivePath leg, double speedFraction, LegMotion motion) {
        if (applied == Applied.LEG && leg == activeLeg) {
            return;
        }
        if (leg.length() < AutoAimSettings.AutoShoot.PATH_MIN_LEG_IN) {
            hold(leg.end());                     // Pedro cannot follow a zero-length leg
            return;
        }
        LegMotion m = motion;
        if (m == null && speedFraction < 1.0) {
            double a = BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2;
            m = new LegMotion(BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC * speedFraction, a, a, false, false);
        }
        follower.follow(withLimits(legPath(leg), m, leg.directionAt(0.0)));
        if (dashboard) {
            DashboardHooks.leg(leg);
            DashboardHooks.target(leg.end());
        }
        remember(Applied.LEG, null, leg, null);
    }

    /** Applies a route runner command: hold a pose, drive through waypoints, or follow a DRIVE leg. */
    public void apply(DriveCommand command) {
        switch (command.kind) {
            case WAYPOINTS:
                follow(command.waypoints, command.pose.heading, command.turnHoldIn, command.turnSettleIn, command.motion);
                break;
            case LEG:
                followLeg(command.leg, command.speedFraction, command.motion);
                break;
            case ROBOT:
                // no odometry needed: camera aim, or 0, 0, 0 when odometry is bad
                manualPower(command.forward, command.strafe, command.turn);
                break;
            case HOLD:
            default:
                hold(command.pose);
                break;
        }
    }

    /** Applies what the controller asked for this loop. */
    public void apply(AutoShootController.Outputs out, double manualForward, double manualStrafe, double manualTurn) {
        switch (out.driveMode) {
            case FOLLOW:
                follow(out.waypoints, out.holdPose.heading, out.turnHoldIn, out.turnSettleIn, null);
                break;
            case HOLD:
                hold(out.holdPose);
                break;
            case ROBOT:
                manualPower(out.cmdForward, out.cmdStrafe, out.cmdTurn);
                break;
            case MANUAL:
            default:
                manualPower(manualForward, manualStrafe, manualTurn);
                break;
        }
    }

    /** Stops the drive and sends zero power to the motors. */
    public void stop() {
        follower.stop();
        // update() writes the motor power: send the zero now
        follower.update();
        remember(Applied.NONE, null, null, null);
    }

    /** Adds the AUTO speed limits of one move to its path. {@code startDirection} (rad) is for the speed already had along it. */
    private Path withLimits(Path path, LegMotion motion, double startDirection) {
        limits = null;
        lengthAfterIn = null;
        if (motion == null || maxVelocity == null) {
            return path;
        }
        List<PathSegment> pieces = path.getSegments();
        double[] after = new double[pieces.size()];
        double total = 0.0;
        for (int i = pieces.size() - 1; i >= 0; i--) {
            after[i] = total;
            total += pieces.get(i).curve.length();
        }
        Velocity v = follower.velocity();
        double along = v.vx * Math.cos(startDirection) + v.vy * Math.sin(startDirection);
        lengthAfterIn = after;
        limits = new LegLimits(maxVelocity, motion, along, BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC, total);
        return path.with(limits);
    }

    /** Distance left (in) on the whole path: the rest of this piece plus the pieces after it. */
    private double remainingOnPathIn() {
        try {
            // Never follower.currentCurve(): Pedro 3.0.1 throws there once the last piece is done.
            PathSegment segment = follower.currentSegment();
            Curve piece = segment == null ? null : segment.curve;
            int i = follower.pathIndex();
            if (piece == null || lengthAfterIn == null || i < 0 || i >= lengthAfterIn.length) {
                return 0.0;
            }
            double guess = Math.max(0.0, Math.min(1.0, follower.parametricCompletion()));
            double t = Math.max(0.0, Math.min(1.0, piece.closestParameter(follower.pose().toVector2D(), guess)));
            return piece.remainingDistance(t) + lengthAfterIn[i];
        } catch (RuntimeException e) {
            return 0.0;   // never stop the OpMode; 0 = at the end, so slow down
        }
    }

    private void remember(Applied mode, List<double[]> route, DrivePath leg, Pose2 holdPose) {
        if (mode != Applied.FOLLOW && mode != Applied.LEG) {
            limits = null;                // Pedro already put the old value back
            lengthAfterIn = null;
        }
        applied = mode;
        activeRoute = route;
        activeLeg = leg;
        lastHold = holdPose;
    }

    /** The Pedro path of a DRIVE leg: a line (two control points) or a Bezier curve (more). Package-private for tests. */
    static Path legPath(DrivePath leg) {
        List<Point2> control = leg.controlPoints();
        Pose[] points = new Pose[control.size()];
        for (int i = 0; i < points.length; i++) {
            points[i] = new Pose(control.get(i).x, control.get(i).y, 0.0);
        }
        Path path = points.length == 2 ? Paths.line(points[0], points[1]) : Paths.curve(points);
        Pose2 start = leg.start();
        Pose2 end = leg.end();
        if (leg.plan().steersHeading()) {
            // rotation targets or point-towards zones
            final DrivePath planned = leg;
            return path.heading((curve, t) -> planned.headingAt(curve.pathCompletion(t) * planned.length()));
        }
        switch (leg.mode()) {
            case TANGENT:
                return path.tangent();
            case REVERSE_TANGENT:
                return path.reverseTangent();
            case CONSTANT:
                return path.constant(end.heading);
            case FACE_POINT: {
                Interpolator face = Interpolator.facingPoint(new Pose(leg.facePoint().x, leg.facePoint().y, 0.0));
                return path.heading(leg.facesWithBack() ? face.reverse() : face);
            }
            case LINEAR:
            default: {
                // turns the planned way even near 180 deg (Pedro's linear() always goes the short way)
                final double from = start.heading;
                final double turn = leg.linearTurnRadians();
                return path.heading((curve, t) -> Angle.normalize(from + turn * DrivePath.linearTurnShare(curve.pathCompletion(t))));
            }
        }
    }

    /** Builds one Pedro path from {@code start} through the waypoints, ending along {@code endHeading}; null if nothing to follow. */
    private static Path buildPath(Pose2 start, List<double[]> waypoints, double endHeading,
                                  double turnHoldIn, double turnSettleIn) {
        HeadingProfile profile = HeadingProfile.build(start, waypoints, endHeading, turnHoldIn, turnSettleIn);
        if (profile.isEmpty()) {
            return null;
        }
        Path[] legs = new Path[profile.vertexCount() - 1];
        for (int i = 0; i < legs.length; i++) {
            Pose a = new Pose(profile.x(i), profile.y(i), profile.headingAtVertex(i));
            Pose b = new Pose(profile.x(i + 1), profile.y(i + 1), profile.headingAtVertex(i + 1));
            legs[i] = Paths.line(a, b).linear(a.heading(), b.heading());
        }
        return legs.length == 1 ? legs[0] : Paths.path(legs);
    }
}
