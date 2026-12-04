package org.firstinspires.ftc.teamcode.hardware;

import java.util.List;

import com.pedropathing.api.Paths;
import com.pedropathing.config.ConfigVar;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.run.DriveCommand;

/**
 * The only class that talks to Pedro Pathing (the path library). It owns the drive motors: never write drive power from another class.
 * Units: inches, radians, odometry frame (the field frame, except in BioBuzzRobot, which keeps the field pose apart).
 * {@link #apply} picks robot-centric power, waypoints, one DRIVE leg, or holding one pose.
 */
public final class PedroDrive {
    /** Re-issue a hold only if the target moved more than this (in, rad); re-issuing resets Pedro. */
    private static final double HOLD_REISSUE_IN = 0.05;
    private static final double HOLD_REISSUE_RAD = Math.toRadians(0.25);

    // What we last told the follower (NONE = nothing yet, or the pose was just reset).
    private enum Applied { NONE, MANUAL, FOLLOW, HOLD, LEG }

    private final Follower follower;
    private Applied applied = Applied.NONE;
    // The command being run: only the one that matches `applied` is set. Lists and legs are compared by identity.
    private List<double[]> activeRoute;
    private DrivePath activeLeg;
    private Pose2 lastHold;
    // Pedro's max path speed setting, or null: then a slow leg runs at full speed.
    private ConfigVar<Double> pathSpeedLimit;
    // False = draw nothing on the laptop dashboard (BioBuzzRobot draws the FIELD pose itself; this class only knows odometry).
    private boolean dashboard = true;

    public PedroDrive(Follower follower) {
        this.follower = follower;
    }

    /** Sets Pedro's path speed cap so a slow DRIVE leg gets its speed fraction (without it: full speed). Returns this. */
    public PedroDrive withPathSpeedLimit(ConfigVar<Double> maxPathSpeed) {
        this.pathSpeedLimit = maxPathSpeed;
        return this;
    }

    /** Stops this class drawing the odometry pose, targets and routes on the dashboard (the OpMode draws field poses). Returns this. */
    public PedroDrive withoutDashboard() {
        this.dashboard = false;
        return this;
    }

    /** Runs the localizer and the motors. Call once per loop, first. */
    public void update() {
        follower.update();
        if (dashboard) {
            // Robot and its speed (in/s, rad/s; same frame as the pose) on the laptop dashboard's field. No extra hub read.
            // 0 tags: this is odometry only, never corrected by the camera, so it is never drawn as a tag fix.
            Velocity v = follower.velocity();
            DashboardHooks.pose(pose(), v.vx, v.vy, v.omega, 0);
        }
    }

    /** Odometry pose: inches and radians, heading in (-PI, PI]. */
    public Pose2 pose() {
        Pose p = follower.pose();
        // Pose2 wraps Pedro's heading [0, 2*PI) into (-PI, PI].
        return new Pose2(p.x(), p.y(), p.heading());
    }

    /** Translation speed in inches per second. */
    public double speedInPerSec() {
        return Math.hypot(follower.velocity().vx, follower.velocity().vy);
    }

    /** Speed along the odometry x axis, inches per second (no hub read). */
    public double vxInPerSec() {
        return follower.velocity().vx;
    }

    /** Speed along the odometry y axis, inches per second (no hub read). */
    public double vyInPerSec() {
        return follower.velocity().vy;
    }

    /** Turn rate in radians per second (callers only use its size). */
    public double omegaRadPerSec() {
        return follower.velocity().omega;
    }

    /** Tells odometry the real pose (inches and radians). Used at the start (BioBuzzRobot: only at PLAY). */
    public void setPose(Pose2 pose) {
        follower.setPose(new Pose(pose.x, pose.y, pose.heading));
        applied = Applied.NONE;
    }

    /** Robot-centric drive: +forward, +strafe LEFT, +turn counter-clockwise, each -1..1 (fraction of full power). */
    private void manual(double forward, double strafe, double turn) {
        follower.manual(forward, strafe, turn);
        remember(Applied.MANUAL, null, null, null);
    }

    /** Holds a pose. Re-issued only when the target moves (re-issuing resets Pedro). */
    private void hold(Pose2 target) {
        // Same hold as before? Target barely moved and the follower still holds.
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
     * Follows {@code {x, y}} waypoints (in, last = destination), ending at {@code endHeadingRad}. The same list object again does
     * nothing. Keeps the start heading for the first {@code turnHoldIn} in, finishes turning by the last {@code turnSettleIn} in.
     */
    private void follow(List<double[]> waypoints, double endHeadingRad, double turnHoldIn, double turnSettleIn) {
        // Same list object = route already being driven: do nothing, so the path is not rebuilt every loop.
        if (applied == Applied.FOLLOW && waypoints == activeRoute) {
            return;
        }
        Pose2 start = pose();
        if (waypoints.isEmpty()) {
            hold(new Pose2(start.x, start.y, endHeadingRad));
            return;
        }
        Path path = buildPath(start, waypoints, endHeadingRad, turnHoldIn, turnSettleIn);
        if (path == null) {
            double[] last = waypoints.get(waypoints.size() - 1);
            hold(new Pose2(last[0], last[1], endHeadingRad));
            return;
        }
        follower.follow(path);
        if (dashboard) {
            DashboardHooks.route(start, waypoints);
        }
        remember(Applied.FOLLOW, waypoints, null, null);
    }

    /**
     * Follows one DRIVE leg ({@link DrivePath}) as one Pedro path. Calls with the same leg do nothing.
     * @param speedFraction fraction (0, 1] of {@code Auto.CRUISE_SPEED_IN_PER_SEC}; below 1 needs {@link #withPathSpeedLimit}
     */
    private void followLeg(DrivePath leg, double speedFraction) {
        if (applied == Applied.LEG && leg == activeLeg) {
            return;
        }
        if (leg.length() < AutoAimSettings.AutoShoot.PATH_MIN_LEG_IN) {
            hold(leg.end());                     // zero-length leg: Pedro cannot follow it
            return;
        }
        Path path = legPath(leg);
        if (speedFraction < 1.0 && pathSpeedLimit != null) {
            path = path.with(pathSpeedLimit.at(BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC * speedFraction));
        }
        follower.follow(path);
        if (dashboard) {
            DashboardHooks.leg(leg);
        }
        remember(Applied.LEG, null, leg, null);
    }

    /** Applies a route runner command: hold a pose, drive through waypoints, or follow a DRIVE leg. */
    public void apply(DriveCommand command) {
        switch (command.kind) {
            case WAYPOINTS:
                follow(command.waypoints, command.pose.heading, command.turnHoldIn, command.turnSettleIn);
                break;
            case LEG:
                followLeg(command.leg, command.speedFraction);
                break;
            case ROBOT:
                // Robot-centric power, no odometry needed: the camera steers a volley's aim, or 0, 0, 0 when the odometry is bad.
                manual(command.forward, command.strafe, command.turn);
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
                follow(out.waypoints, out.holdPose.heading, out.turnHoldIn, out.turnSettleIn);
                break;
            case HOLD:
                hold(out.holdPose);
                break;
            case ROBOT:
                // The camera steers: robot-centric power (forward +, strafe + = left, turn + = counter-clockwise).
                manual(out.cmdForward, out.cmdStrafe, out.cmdTurn);
                break;
            case MANUAL:
            default:
                // Manual is also the fallback for an unexpected mode.
                manual(manualForward, manualStrafe, manualTurn);
                break;
        }
    }

    /** Stops the drive and sends zero power to the motors. */
    public void stop() {
        follower.stop();
        // update() writes the motor power, so call it once more to send the zero now.
        follower.update();
        remember(Applied.NONE, null, null, null);
    }

    // Records the command just sent to the follower.
    private void remember(Applied mode, List<double[]> route, DrivePath leg, Pose2 holdPose) {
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
            default:
                // Heading turns evenly the SHORT way from the start heading to the end heading
                return path.linear(start.heading, start.heading + Angles.error(start.heading, end.heading));
        }
    }

    /** Builds one Pedro path from {@code start} through the waypoints, ending along {@code endHeading}; null if nothing to follow. */
    private static Path buildPath(Pose2 start, List<double[]> waypoints, double endHeading,
                                  double turnHoldIn, double turnSettleIn) {
        HeadingProfile profile = HeadingProfile.build(start, waypoints, endHeading, turnHoldIn, turnSettleIn);
        if (profile.isEmpty()) {
            return null;
        }
        // One straight leg per pair of corners; Pedro blends the heading along each leg.
        Path[] legs = new Path[profile.vertexCount() - 1];
        for (int i = 0; i < legs.length; i++) {
            Pose a = new Pose(profile.x(i), profile.y(i), profile.headingAtVertex(i));
            Pose b = new Pose(profile.x(i + 1), profile.y(i + 1), profile.headingAtVertex(i + 1));
            legs[i] = Paths.line(a, b).linear(a.heading(), b.heading());
        }
        return legs.length == 1 ? legs[0] : Paths.path(legs);
    }
}
