package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.BruteForceFootprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.geometry.WallStarts;

/**
 * Closed-loop wall safety: the real controller and planner drive a simulated robot to a shooting pose; every tick its real, off-center
 * outline is checked against the walls, the HIVE frame and the FLOWER plates.
 */
public class AutoShootWallSafetySimTest {
    private static final AutoShootController.State DONE = AutoShootController.State.DONE;
    private static final AutoShootController.State FAULT = AutoShootController.State.FAULT;
    private static final AutoShootController.State ALIGN = AutoShootController.State.ALIGN;

    /** {@link ShootWorld} with a drive that follows routes as PedroDrive does, and a wall check on every tick. */
    private static final class Sim extends ShootWorld {
        /** Robot edges around the center of rotation (not centered). */
        final RobotShape robot = plannerCfg.robot;
        boolean usedTurnWindow;
        /** Ticks on which part of the robot was through a wall, the HIVE frame or a FLOWER plate, and the first of them. */
        int clipTicks;
        String firstClip;
        /** Smallest gap between the robot and any wall during the run (in; negative = through the wall). */
        double worstWallGapIn = Double.POSITIVE_INFINITY;

        // the follower
        private List<double[]> activeRoute;
        private HeadingProfile profile;
        private double along;
        private double pathSpeed;

        /** The last stretch of a route is driven at this many in/s per inch still to go. */
        static final double SLOW_DOWN_PER_SEC = 4.0;
        /** How fast the route speed follows the wanted speed (s). */
        static final double SPEED_LAG_SEC = 0.12;
        /** Heading turn rate per radian of error (rad/s per rad), and its maximum (rad/s). */
        static final double HEADING_GAIN = 10.0;
        static final double MAX_TURN = 6.0;

        /** Robot at {@code start} (field pose), camera servo off; {@code checkRoutes} false switches off the planner's wall-safety check. */
        Sim(Alliance alliance, Pose2 start, boolean checkRoutes) {
            this(alliance, start, checkRoutes, AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG);
        }

        /** The same with the planner's shooting cone set to {@code coneHalfAngleDeg} (deg each side). */
        Sim(Alliance alliance, Pose2 start, boolean checkRoutes, double coneHalfAngleDeg) {
            super(alliance, start, false, planner(checkRoutes, coneHalfAngleDeg));
            ctrlCfg.cameraServo = false;
            step();                                    // one loop with the button up, as before START
        }

        private static ScoringPlanner.Config planner(boolean checkRoutes, double coneHalfAngleDeg) {
            ScoringPlanner.Config c = ScoringPlanner.Config.fromConstants(ShotTable.fromConstants());
            if (!checkRoutes) {
                c.sweepToleranceIn = 1.0e6;          // every route passes
            }
            c.coneHalfAngleDeg = coneHalfAngleDeg;
            return c;
        }

        @Override
        public void step() {
            super.step();
            usedTurnWindow |= last.driveMode == AutoShootController.DriveMode.FOLLOW && (last.turnHoldIn > 0.0 || last.turnSettleIn > 0.0);
            checkWalls();
        }

        /** Puts the robot at {@code p}, standing still. */
        void moveTo(Pose2 p) {
            x = p.x;
            y = p.y;
            heading = p.heading;
            vx = 0.0;
            vy = 0.0;
            omega = 0.0;
            teleported();
        }

        /** Follows the route the way PedroDrive does, or holds a pose; any other mode stops the robot. */
        @Override
        public void applyDrive(AutoShootController.Outputs out) {
            if (out.driveMode == AutoShootController.DriveMode.FOLLOW && out.holdPose != null) {
                follow(out);
            } else if (out.driveMode == AutoShootController.DriveMode.HOLD && out.holdPose != null) {
                hold(out.holdPose);
            } else {
                activeRoute = null;
                vx *= 0.8;
                vy *= 0.8;
                omega *= 0.8;
                x += vx * DT;
                y += vy * DT;
                heading = Angles.normalize(heading + omega * DT);
            }
        }

        /** FOLLOW: the same list object = the same route; a new list = a new route, built from where the robot is NOW. */
        private void follow(AutoShootController.Outputs out) {
            if (out.waypoints != activeRoute) {
                activeRoute = out.waypoints;
                profile = HeadingProfile.build(pose(), out.waypoints, out.holdPose.heading, out.turnHoldIn, out.turnSettleIn);
                along = 0.0;
                pathSpeed = Math.hypot(vx, vy);
            }
            if (profile.isEmpty()) {
                hold(out.holdPose);
                return;
            }
            double remaining = profile.length() - along;
            double wanted = Math.min(MAX_SPEED, SLOW_DOWN_PER_SEC * remaining);
            pathSpeed += (wanted - pathSpeed) * Math.min(1.0, DT / SPEED_LAG_SEC);
            along = Math.min(profile.length(), along + pathSpeed * DT);
            Pose2 on = profile.poseAt(along);
            vx = (on.x - x) / DT;
            vy = (on.y - y) / DT;
            x = on.x;
            y = on.y;
            // The heading chases the one the route asks for at this place.
            omega = Math.max(-MAX_TURN, Math.min(MAX_TURN, HEADING_GAIN * Angles.error(heading, on.heading)));
            heading = Angles.normalize(heading + omega * DT);
        }

        /** HOLD: pull toward the pose (speed changes gradually) and turn toward its heading. */
        private void hold(Pose2 target) {
            activeRoute = null;
            double dx = target.x - x;
            double dy = target.y - y;
            double dist = Math.hypot(dx, dy);
            double speed = Math.min(20.0, 5.0 * dist);
            double tvx = dist > 1e-6 ? speed * dx / dist : 0.0;
            double tvy = dist > 1e-6 ? speed * dy / dist : 0.0;
            double a = Math.min(1.0, DT / 0.12);
            vx += (tvx - vx) * a;
            vy += (tvy - vy) * a;
            omega = Math.max(-MAX_TURN, Math.min(MAX_TURN, HEADING_GAIN * Angles.error(heading, target.heading)));
            x += vx * DT;
            y += vy * DT;
            heading = Angles.normalize(heading + omega * DT);
        }

        /** Checks the robot's real rectangle against the walls, HIVE frame and FLOWER plates (independent code). */
        void checkWalls() {
            Pose2 p = pose();
            Rect fieldRect = field.fieldRect();
            double gap = Double.POSITIVE_INFINITY;
            for (double[] c : BruteForceFootprint.corners(p, robot)) {
                gap = Math.min(gap, Math.min(Math.min(c[0] - fieldRect.minX, fieldRect.maxX - c[0]),
                        Math.min(c[1] - fieldRect.minY, fieldRect.maxY - c[1])));
            }
            worstWallGapIn = Math.min(worstWallGapIn, gap);
            String what = null;
            if (gap < -1e-6) {
                what = String.format("wall, %.2f in through it", -gap);
            } else {
                for (Rect o : field.hardObstacles()) {
                    if (BruteForceFootprint.overlaps(p, robot, o, AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN)) {
                        what = "obstacle " + o;
                        break;
                    }
                }
            }
            if (what != null) {
                clipTicks++;
                if (firstClip == null) {
                    firstClip = String.format("t=%.2f s at %s: %s", t, p, what);
                }
            }
        }
    }

    /** A RED start against a wall, as {wall, along, headingDeg} (see {@link WallStarts}), touching the wall. */
    private static final double[][] STARTS = {
            {0, 60, 90},      // audience wall below the HIVE axis, facing away: 180 deg flip
            {0, 20, 180},     // audience wall, sideways
            {0, 30, 0},       // audience wall, sideways the other way
            {2, 25, 0},       // red wall, facing the field
            {2, 100, 180},    // red wall, back to the field
            {1, 60, 90},      // rear wall, front toward the wall: a long drive around the HIVE
            {1, 100, -45},    // rear wall at a diagonal
            {3, 80, 90},      // far wall (blue side), sideways
            {0, 57.92, 15},   // at the shooting spot (0.4 in from a candidate pose): no route legs, turn 105 deg
            {0, 57.92, 90},   // same, facing the field: 180 deg turn, back at the wall
    };

    /** The start for a row of {@link #STARTS} for the given alliance (BLUE gets the half-turn image). */
    private static Pose2 startFor(FieldModel field, Alliance alliance, double[] row) {
        Pose2 red = WallStarts.againstWall(field, RobotShape.fromConstants(), (int) row[0], row[1], row[2], 0.0);
        Pose2 own = alliance.fromRed(red, field.size());
        // A start inside a FLOWER plate or the HIVE would be the test's own mistake.
        for (Rect o : field.hardObstacles()) {
            assertFalse("the test start overlaps " + o + ": " + own,
                    BruteForceFootprint.overlaps(own, RobotShape.fromConstants(), o, 0.0));
        }
        return own;
    }

    /** Each of the 10 starts against a wall (STARTS) and both alliances, 20 runs. */
    @Test
    public void everyWallStartDrivesOutAndShootsWithoutEverClipping() {
        List<String> problems = new ArrayList<String>();
        boolean flipUsedAWindow = false;
        for (Alliance alliance : Alliance.values()) {
            for (int i = 0; i < STARTS.length; i++) {
                Sim s = new Sim(alliance, startFor(new FieldModel(), alliance, STARTS[i]), true);
                s.shoot(40.0);
                String name = alliance + " start " + i;
                if (s.clipTicks > 0) {
                    problems.add(name + " clipped on " + s.clipTicks + " ticks, first " + s.firstClip);
                }
                if (s.controller.state() != DONE || s.shotsFired != 4 || s.shotsAtDownCell != 0) {
                    problems.add(name + " ended " + s.controller.state() + " after " + s.shotsFired + " shots, "
                            + (s.last == null ? "" : s.last.message));
                }
            }
            // Fixed 45 deg cone: at the shipped 50 deg the planner picks a spot whose flip needs no turn window.
            Sim flip = new Sim(alliance, startFor(new FieldModel(), alliance, STARTS[0]), true, 45.0);
            flip.shoot(40.0);
            if (flip.clipTicks > 0 || flip.controller.state() != DONE || flip.shotsFired != 4) {
                problems.add(alliance + " flip (45 deg cone) clipped on " + flip.clipTicks + " ticks, ended " + flip.controller.state());
            }
            flipUsedAWindow |= flip.usedTurnWindow;
        }
        assertTrue("problems: " + problems, problems.isEmpty());
        assertTrue("the flip never used a turn window", flipUsedAWindow);
    }

    /** The first start (180 deg flip against the audience wall) with the planner's wall-safety check switched off. */
    @Test
    public void withoutTheCheckTheFlipAgainstTheWallClipsTheWall() {
        Sim s = new Sim(Alliance.RED, startFor(new FieldModel(), Alliance.RED, STARTS[0]), false);
        s.shoot(40.0);
        assertTrue("clip ticks " + s.clipTicks, s.clipTicks > 1);
        assertTrue("worst gap " + s.worstWallGapIn, s.worstWallGapIn < -1.0);
    }

    /** RED robot at the TeleOp default start. */
    @Test
    public void aShoveAgainstTheWallIsRecoveredWithoutClipping() {
        assertShoveRecovered(AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG, false);
        assertShoveRecovered(45.0, true);
    }

    /** The shove test with this planner cone (deg each side); {@code needsWindow} = the recovery must use a turn window. */
    private static void assertShoveRecovered(double coneHalfAngleDeg, boolean needsWindow) {
        FieldModel field = new FieldModel();
        Pose2 start = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG);
        Sim s = new Sim(Alliance.RED, start, true, coneHalfAngleDeg);
        s.held = true;
        // Run until the robot has arrived and is aligning.
        while (s.t < 20.0 && s.controller.state() != ALIGN) {
            s.step();
        }
        assertEquals(ALIGN, s.controller.state());
        // The shove: 30 in along the wall, pressed against it, facing the field.
        Pose2 shoved = WallStarts.againstWall(field, s.robot, 0, start.x - 30.0, 90.0, 0.0);
        s.moveTo(shoved);
        s.shoot(40.0);
        assertNull(coneHalfAngleDeg + " deg cone, clipped: " + s.firstClip, s.firstClip);
        assertEquals(coneHalfAngleDeg + " deg cone", DONE, s.controller.state());
        assertEquals(coneHalfAngleDeg + " deg cone", 4, s.shotsFired);
        if (needsWindow) {
            assertTrue("the recovery used a turn window", s.usedTurnWindow);
        }
        assertFalse(s.visited.contains(FAULT));
    }

    /** RED robot 1 in off the TeleOp default start (its wedge tips 1 in off the wall) aligns, then is TURNED 90 deg on the spot. */
    @Test
    public void aRobotThatIsOnlyTurnedAtTheShootingSpotIsReplannedNotSpunAgainstTheWall() {
        Pose2 start = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN + 1.0, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG);
        Sim replans = turnedAtTheShootingSpot(start, AutoAimSettings.AutoShoot.REAPPROACH_HEADING_DEG);
        assertNull("clipped: " + replans.firstClip, replans.firstClip);
        replans.assertDone();
        assertEquals(4, replans.shotsFired);
        assertFalse(replans.visited.contains(FAULT));

        Sim spins = turnedAtTheShootingSpot(start, 1.0e9);
        assertTrue("without the trigger the spin clips the wall: " + spins.clipTicks, spins.clipTicks > 0);
        assertTrue("worst gap " + spins.worstWallGapIn, spins.worstWallGapIn < -1.0);
    }

    /** Runs the default start to ALIGN, turns the robot 90 deg without moving it, and runs on. */
    private static Sim turnedAtTheShootingSpot(Pose2 start, double reapproachHeadingDeg) {
        Sim s = new Sim(Alliance.RED, start, true);
        s.ctrlCfg.reapproachHeadingDeg = reapproachHeadingDeg;
        s.held = true;
        while (s.t < 20.0 && s.controller.state() != ALIGN) {
            s.step();
        }
        assertEquals(ALIGN, s.controller.state());
        s.moveTo(new Pose2(s.x, s.y, Angles.normalize(s.heading + Math.toRadians(90.0))));
        s.shoot(40.0);
        return s;
    }
}
