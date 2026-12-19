package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.BruteForceFootprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/**
 * Closed-loop test of the park assist: a simulated robot starts in many places and the REAL {@link ParkAssist} and {@link ScoringPlanner}
 * drive it. Every tick (20 ms) its outline is checked against the walls, HIVE and FLOWER plates. "Clip" = the outline goes through one.
 */
public class ParkAssistSimTest {

    /** The simulated world, with the real assist and planner wired as in the TeleOp. */
    private static final class Sim {
        final FieldModel field;
        final ParkAssist assist;
        final RobotShape robot = RobotShape.fromConstants();

        // robot state: x, y in in; heading in rad; vx, vy in in/s; omega in rad/s; t in s
        double x, y, heading, vx, vy, omega, t;
        // driver inputs
        boolean held;
        boolean other;
        boolean trusted = true;
        double stick;
        // last assist output and every state seen
        ParkAssist.Outputs last;
        final List<ParkAssist.State> seen = new ArrayList<ParkAssist.State>();

        // per-tick wall checks
        int clipTicks;
        String firstClip;
        double topSpeedInS;

        // follower state (copy of what PedroDrive does)
        private List<double[]> activeRoute;
        private HeadingProfile profile;
        private double along;
        private double pathSpeed;

        static final double DT = 0.02;
        static final double MAX_SPEED = 32.0;
        static final double SLOW_DOWN_PER_SEC = 4.0;
        static final double SPEED_LAG_SEC = 0.12;
        static final double HEADING_GAIN = 10.0;
        static final double MAX_OMEGA = 6.0;

        Sim(Alliance alliance, Pose2 start) {
            this(alliance, start, new FieldModel());
        }

        Sim(Alliance alliance, Pose2 start, FieldModel field) {
            this.field = field;
            ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
            this.assist = new ParkAssist(alliance, field, planner, ParkAssist.Config.fromConstants());
            this.x = start.x;
            this.y = start.y;
            this.heading = start.heading;
            step();                       // one loop with the button up, as before START
        }

        Pose2 pose() {
            return new Pose2(x, y, heading);
        }

        /** One 20 ms tick: decide, move, then check the robot against the walls. */
        void step() {
            t += DT;
            ParkAssist.Inputs in = new ParkAssist.Inputs();
            in.nowSec = t;
            in.parkHeld = held;
            in.otherFeatureActive = other;
            in.pose = pose();
            in.speedInS = Math.hypot(vx, vy);
            in.poseTrusted = trusted;
            in.stickMagnitude = stick;
            last = assist.update(in);
            // every Driver Station line fits the Driver Hub; the full text is the detail (match log)
            assertTrue(last.message, last.message.length() <= org.firstinspires.ftc.teamcode.logic.text.ScreenText.MAX);
            assertFalse(last.detail, last.detail.isEmpty());
            if (seen.isEmpty() || seen.get(seen.size() - 1) != last.state) {
                seen.add(last.state);
            }
            applyDrive(last);
            topSpeedInS = Math.max(topSpeedInS, Math.hypot(vx, vy));
            checkWalls();
        }

        private void applyDrive(ParkAssist.Outputs out) {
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

        /** FOLLOW: the same list object is the same road; a new list is a new road from the current pose. */
        private void follow(ParkAssist.Outputs out) {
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
            omega = Math.max(-MAX_OMEGA, Math.min(MAX_OMEGA, HEADING_GAIN * Angles.error(heading, on.heading)));
            heading = Angles.normalize(heading + omega * DT);
        }

        /** HOLD: pull toward the pose and turn toward its heading. */
        private void hold(Pose2 target) {
            activeRoute = null;
            double dx = target.x - x;
            double dy = target.y - y;
            double dist = Math.hypot(dx, dy);
            double speed = Math.min(20.0, 5.0 * dist);
            double tvx = dist > 1e-6 ? speed * dx / dist : 0.0;
            double tvy = dist > 1e-6 ? speed * dy / dist : 0.0;
            double a = Math.min(1.0, DT / SPEED_LAG_SEC);
            vx += (tvx - vx) * a;
            vy += (tvy - vy) * a;
            omega = Math.max(-MAX_OMEGA, Math.min(MAX_OMEGA, HEADING_GAIN * Angles.error(heading, target.heading)));
            x += vx * DT;
            y += vy * DT;
            heading = Angles.normalize(heading + omega * DT);
        }

        /** Checks the robot's real outline against the walls, the HIVE frame and the FLOWER plates (independent code). */
        void checkWalls() {
            Pose2 p = pose();
            Rect fieldRect = field.fieldRect();
            double gap = Double.POSITIVE_INFINITY;
            for (double[] c : BruteForceFootprint.corners(p, robot)) {
                gap = Math.min(gap, Math.min(Math.min(c[0] - fieldRect.minX, fieldRect.maxX - c[0]),
                        Math.min(c[1] - fieldRect.minY, fieldRect.maxY - c[1])));
            }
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

        /** Runs up to {@code seconds} of simulated time, stopping early when the state is PARKED or FAULT. */
        void runUntilParkedOrFault(double seconds) {
            double end = t + seconds;
            while (t < end) {
                step();
                if (assist.state() == ParkAssist.State.PARKED || assist.state() == ParkAssist.State.FAULT) {
                    return;
                }
            }
        }

        /** Runs exactly this many simulated seconds. */
        void run(double seconds) {
            double end = t + seconds;
            while (t < end) {
                step();
            }
        }

        /** How far the robot's real outline reaches into its own zone, in inches (production measure). */
        double overlapIn() {
            Rect clipped = Footprint.of(pose()).clippedBounds(assist.zone());
            return clipped == null ? 0.0 : Math.min(clipped.maxX - clipped.minX, clipped.maxY - clipped.minY);
        }

        /** True if the real outline touches the own zone at all, judged by the independent checker. */
        boolean partlyInZone() {
            return BruteForceFootprint.overlaps(pose(), robot, assist.zone(), 0.0);
        }
    }

    /** Front and rear edge distances (in) from the center of rotation, for starts with an edge on a wall. */
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;

    /** RED start poses {x in inches, y in inches, heading in degrees}. */
    private static final double[][] STARTS = {
            {58.924, FRONT, -90.0},    // TeleOp default start: front on the audience wall under the HIVE axis
            {30.0, 30.0, 0.0},         // open floor, own half
            {35.0, 38.0, 135.0},       // near the red FLOWER and the HIVE corner, facing away from the zone
            {100.0, 110.0, 180.0},     // other half, behind the blue side, facing the zone
            {110.0, 30.0, 90.0},       // other half, audience side: long way round the HIVE
            {60.0, 125.0, 0.0},        // near the rear wall above the HIVE, facing away
            {70.674, 100.0, 0.0},      // right above the HIVE frame, inside its keep-out ring
            {12.0, 105.0, 0.0},        // already inside the zone
            {REAR, 60.0, 0.0},         // back on the red wall, 35 in below the zone
            {20.0, FRONT, -90.0},      // front on the audience wall, on the far side of the red FLOWER
            {130.0, 35.0, 0.0},        // inside the OTHER alliance's zone
            {70.674, 125.0, -90.0},    // near the rear wall facing it
    };

    private static Pose2 startFor(Alliance alliance, double[] row) {
        return alliance.fromRed(Pose2.ofDegrees(row[0], row[1], row[2]), new FieldModel().size());
    }

    /**
     * Situation: 12 start poses, both alliances, button held.
     * Expected: ends PARKED in the own zone, never clips anything, never exceeds the follower's top speed.
     */
    @Test
    public void fromEveryStartBothAlliancesParkInTheOwnZoneWithoutClipping() {
        List<String> problems = new ArrayList<String>();
        for (Alliance alliance : Alliance.values()) {
            for (int i = 0; i < STARTS.length; i++) {
                Pose2 start = startFor(alliance, STARTS[i]);
                Sim s = new Sim(alliance, start);
                String name = alliance + " start " + i + " " + start;
                s.held = true;
                s.step();
                s.runUntilParkedOrFault(40.0);
                if (s.assist.state() != ParkAssist.State.PARKED) {
                    problems.add(name + " ended " + s.assist.state() + " " + s.last.message);
                    continue;
                }
                s.run(3.0);
                if (s.assist.state() != ParkAssist.State.PARKED) {
                    problems.add(name + " did not stay parked: " + s.assist.state() + " " + s.last.message);
                }
                if (!s.partlyInZone() || s.overlapIn() < AutoPlanning.Checker.PARK_MIN_OVERLAP_IN) {
                    problems.add(name + " is not in its zone: overlap " + s.overlapIn() + " at " + s.pose());
                }
                if (s.clipTicks > 0) {
                    problems.add(name + " clipped on " + s.clipTicks + " ticks, first " + s.firstClip);
                }
                if (s.topSpeedInS > Sim.MAX_SPEED + 1e-6) {
                    problems.add(name + " went faster than the shooting follower: " + s.topSpeedInS);
                }
            }
        }
        assertTrue("problems: " + problems, problems.isEmpty());
    }

    /**
     * Situation: default start, button held until Parked.
     * Expected: messages "Parking: driving to the LOADING ZONE", then "Parked: release the button".
     */
    @Test
    public void theScreenSaysParkingThenParked() {
        Sim s = new Sim(Alliance.RED, startFor(Alliance.RED, STARTS[0]));
        s.held = true;
        s.step();
        assertEquals("Parking: driving to the LOADING ZONE", s.last.message);
        s.runUntilParkedOrFault(40.0);
        assertEquals("Parked: release the button", s.last.message);
        assertEquals(ParkAssist.State.PARKED, s.last.state);
        assertTrue(s.seen.toString(), s.seen.contains(ParkAssist.State.DRIVING));
        assertEquals(AutoShootController.Cue.NONE, new Sim(Alliance.RED, startFor(Alliance.RED, STARTS[1])).last.cue);
    }

    /**
     * Situation: button released while driving, and while parked.
     * Expected: that same loop gives MANUAL drive and state IDLE; the robot coasts to a stop.
     */
    @Test
    public void releasingTheButtonHandsControlBackInTheSameLoop() {
        Sim s = new Sim(Alliance.RED, startFor(Alliance.RED, STARTS[3]));
        s.held = true;
        s.run(1.0);
        assertEquals(ParkAssist.State.DRIVING, s.assist.state());
        s.held = false;
        s.step();
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        assertEquals(ParkAssist.State.IDLE, s.last.state);
        assertEquals(ParkAssist.Fault.NONE, s.last.fault);
        s.run(2.0);
        assertTrue("it coasted to a stop: " + Math.hypot(s.vx, s.vy), Math.hypot(s.vx, s.vy) < 0.5);

        s.held = true;
        s.step();                                  // a fresh press parks again
        assertEquals(ParkAssist.State.DRIVING, s.assist.state());
        s.runUntilParkedOrFault(40.0);
        assertEquals(ParkAssist.State.PARKED, s.assist.state());
        s.held = false;
        s.step();
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        assertEquals(ParkAssist.State.IDLE, s.last.state);
    }

    /**
     * Situation: no trusted pose (odometry not set), button pressed.
     * Expected: FAULT with NO_POSE, manual drive, a fix-it message and cue; the robot does not move.
     */
    @Test
    public void withoutATrustedPoseItRefusesAndTheRobotDoesNotMove() {
        Sim s = new Sim(Alliance.RED, startFor(Alliance.RED, STARTS[1]));
        s.trusted = false;
        s.held = true;
        s.step();
        assertEquals(ParkAssist.State.FAULT, s.last.state);
        assertEquals(ParkAssist.Fault.NO_POSE, s.last.fault);
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        assertEquals(AutoShootController.Cue.FAULT, s.last.cue);
        assertEquals("Park refused: position unknown", s.last.message);
        assertTrue(s.last.detail, s.last.detail.startsWith("Park refused: the robot does not know where it is"));
        s.run(3.0);
        assertEquals(30.0, s.x, 1e-9);
        assertEquals(30.0, s.y, 1e-9);
        assertEquals(ParkAssist.State.FAULT, s.assist.state());
    }

    /**
     * Situation: every place near the zone is blocked (huge FLOWER plates).
     * Expected: NO_SAFE_ROUTE with a message, sticks handed back, robot does not move.
     */
    @Test
    public void whenNoSafeRouteExistsItRefusesWithAReason() {
        FieldModel.Params p = new FieldModel.Params();
        p.flowerDepth = 200.0;
        p.flowerAlongWall = 400.0;
        Sim s = new Sim(Alliance.RED, startFor(Alliance.RED, STARTS[1]), new FieldModel(p));
        s.held = true;
        s.step();
        assertEquals(ParkAssist.State.FAULT, s.last.state);
        assertEquals(ParkAssist.Fault.NO_SAFE_ROUTE, s.last.fault);
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        assertTrue(s.last.message, s.last.message.contains("no safe route"));
        assertNull(s.assist.plan());
    }

    /**
     * Situation: driver pushes the left stick fully past the override time.
     * Expected: FAULT with DRIVER_OVERRIDE and manual drive; a shorter push changes nothing.
     */
    @Test
    public void aHardStickPushCancelsItButABriefBumpDoesNot() {
        Sim s = new Sim(Alliance.RED, startFor(Alliance.RED, STARTS[3]));
        s.held = true;
        s.run(0.5);
        assertEquals(ParkAssist.State.DRIVING, s.assist.state());
        s.stick = 1.0;
        s.step();                                  // a bump of one loop
        s.stick = 0.0;
        s.run(0.2);
        assertEquals("a one-loop bump must not cancel", ParkAssist.State.DRIVING, s.assist.state());

        s.stick = 1.0;
        s.run(AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_SEC + 0.1);
        assertEquals(ParkAssist.State.FAULT, s.assist.state());
        assertEquals(ParkAssist.Fault.DRIVER_OVERRIDE, s.last.fault);
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        assertTrue(s.last.message, s.last.message.startsWith("Park cancelled"));
        s.stick = 0.0;
        s.run(1.0);
        assertEquals("it stays cancelled until the button is released", ParkAssist.State.FAULT, s.assist.state());

        s.held = false;
        s.step();
        assertEquals(ParkAssist.State.IDLE, s.assist.state());
        s.held = true;
        s.step();
        assertEquals(ParkAssist.State.DRIVING, s.assist.state());
    }

    /**
     * Situation: park button held while shoot, a jam button or auto-shoot is active.
     * Expected: IDLE, manual drive, priority message; a running drive stops in that same loop; a restart needs release and a new press.
     */
    @Test
    public void shootingAndJamClearingHavePriorityAndNeedAFreshPress() {
        Sim s = new Sim(Alliance.RED, startFor(Alliance.RED, STARTS[3]));
        s.other = true;
        s.held = true;
        s.step();
        assertEquals(ParkAssist.State.IDLE, s.last.state);
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        assertEquals("Park off: shoot/jam has priority", s.last.message);
        assertTrue(s.last.detail, s.last.detail.startsWith("Park off: the shoot or jam-clearing button has priority"));
        s.other = false;
        s.run(1.0);
        assertEquals("still held from before: no start", ParkAssist.State.IDLE, s.assist.state());

        s.held = false;
        s.step();
        s.held = true;
        s.step();
        assertEquals(ParkAssist.State.DRIVING, s.assist.state());
        s.run(0.5);
        s.other = true;                            // the shoot button goes down while parking
        s.step();
        assertEquals(ParkAssist.State.IDLE, s.last.state);
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        s.other = false;
        s.run(0.5);
        assertEquals(ParkAssist.State.IDLE, s.assist.state());
    }

    /**
     * Situation: the priority rule as the TeleOp calls it.
     * Expected: true if shoot, a jam button or auto-shoot is active; false only when none is.
     */
    @Test
    public void thePriorityRuleCoversEveryOtherFeature() {
        assertFalse(ParkAssist.otherFeatureActive(false, false, false));
        assertTrue(ParkAssist.otherFeatureActive(true, false, false));
        assertTrue(ParkAssist.otherFeatureActive(false, true, false));
        assertTrue(ParkAssist.otherFeatureActive(false, false, true));
    }

    /** Situation: park button already down on the first loop (held through INIT). Expected: nothing starts, however long it is held. */
    @Test
    public void aButtonHeldFromTheFirstLoopNeverStarts() {
        FieldModel field = new FieldModel();
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        ParkAssist assist = new ParkAssist(Alliance.RED, field, planner, ParkAssist.Config.fromConstants());
        for (int i = 1; i <= 100; i++) {
            ParkAssist.Inputs in = new ParkAssist.Inputs();
            in.nowSec = i * 0.02;
            in.parkHeld = true;
            in.pose = new Pose2(40.0, 40.0, 0.0);
            in.poseTrusted = true;
            ParkAssist.Outputs out = assist.update(in);
            assertEquals(ParkAssist.State.IDLE, out.state);
            assertEquals(AutoShootController.DriveMode.MANUAL, out.driveMode);
        }
    }

    /**
     * Situation: parked, nudged 3 in, then shoved 24 in away (clear of the HIVE frame).
     * Expected: nudge: still PARKED at the same spot; shove: new road, ends PARKED, nothing clipped.
     */
    @Test
    public void aShoveWhileParkedIsFoughtOrReplanned() {
        Sim s = new Sim(Alliance.RED, startFor(Alliance.RED, STARTS[1]));
        s.held = true;
        s.step();
        s.runUntilParkedOrFault(40.0);
        assertEquals(ParkAssist.State.PARKED, s.assist.state());
        Pose2 spot = s.assist.plan().pose;

        s.y += 3.0;
        s.run(2.0);
        assertEquals(ParkAssist.State.PARKED, s.assist.state());
        assertSame(spot, s.assist.plan().pose);
        assertTrue("pulled back to the spot: " + s.pose(), s.pose().distanceTo(spot) < 1.0);

        s.x += 24.0;
        s.y -= 5.0;
        s.vx = 0.0;
        s.vy = 0.0;
        s.run(0.1);
        assertEquals("the shove far out of the zone starts a new plan", ParkAssist.State.DRIVING, s.assist.state());
        s.runUntilParkedOrFault(40.0);
        assertEquals(ParkAssist.State.PARKED, s.assist.state());
        assertTrue(s.partlyInZone());
        assertEquals("no clip: " + s.firstClip, 0, s.clipTicks);
    }

    /**
     * Situation: outputs of a drive turned into the drive class command.
     * Expected: same mode, same waypoint list INSTANCE, turn window and hold pose.
     */
    @Test
    public void theDriveCommandIsTheOneHoldToShootUses() {
        Sim s = new Sim(Alliance.RED, startFor(Alliance.RED, STARTS[3]));
        s.held = true;
        s.step();
        ParkAssist.Outputs out = s.last;
        assertEquals(AutoShootController.DriveMode.FOLLOW, out.driveMode);
        AutoShootController.Outputs drive = out.toDriveCommand();
        assertEquals(out.driveMode, drive.driveMode);
        assertSame(out.waypoints, drive.waypoints);
        assertEquals(out.turnHoldIn, drive.turnHoldIn, 0.0);
        assertEquals(out.turnSettleIn, drive.turnSettleIn, 0.0);
        assertSame(out.holdPose, drive.holdPose);
        // the same list on the next loop, so the drive does not rebuild its path
        s.step();
        assertSame(out.waypoints, s.last.waypoints);
        assertNotNull(s.last.holdPose);
        assertFalse(out.waypoints.isEmpty());
    }
}
