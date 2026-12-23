package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** One immutable AUTO step in the RED frame. Create steps with AutoRoute.builder. */
public abstract class Step {
    private final StepKind kind;
    private final String note;

    Step(StepKind kind, String note) {
        this.kind = kind;
        this.note = note == null ? "" : note;
    }

    public final StepKind kind() {
        return kind;
    }

    public final String note() {
        return note;
    }

    public abstract Step withNote(String note);

    /** The half-turn image about the field center (red <-> blue). */
    abstract Step halfTurn(double fieldSize);

    public abstract String describe();

    private static String fmt(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    private static String fmt(Pose2 p) {
        return String.format(Locale.ROOT, "(%.1f, %.1f, %.0f deg)", p.x, p.y, p.headingDegrees());
    }

    private static Pose2 rotate(Pose2 p, double size) {
        return Alliance.BLUE.fromRed(p, size);
    }

    private static Point2 rotate(Point2 p, double size) {
        return p.fromRed(Alliance.BLUE, size);
    }

    /** Where the robot is placed before the match (G304). */
    public static final class Start extends Step {
        private final Pose2 pose;

        public Start(Pose2 pose, String note) {
            super(StepKind.START, note);
            if (pose == null) {
                throw new IllegalArgumentException("start pose must not be null");
            }
            this.pose = pose;
        }

        public Pose2 pose() {
            return pose;
        }

        @Override
        public Step withNote(String note) {
            return new Start(pose, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            return new Start(rotate(pose, fieldSize), note());
        }

        @Override
        public String describe() {
            return "START at " + fmt(pose);
        }
    }

    /** Follow a path to the target (line or Bezier curve); via points pull it but are not passed through. */
    public static final class Drive extends Step {
        private final List<Point2> via;
        private final Pose2 target;
        private final HeadingMode mode;
        private final Point2 facePoint;
        private final boolean faceWithBack;
        private final double speedFraction;
        private final String label;
        private final boolean wallContact;
        private final boolean allowUnderHive;
        private final LegStop stop;
        private final PathPlan plan;

        /** A leg without PathPlanner extras. */
        public Drive(List<Point2> via, Pose2 target, HeadingMode mode, Point2 facePoint, boolean faceWithBack,
                     double speedFraction, String label, boolean wallContact, boolean allowUnderHive, LegStop stop, String note) {
            this(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, stop, PathPlan.NONE, note);
        }

        public Drive(List<Point2> via, Pose2 target, HeadingMode mode, Point2 facePoint, boolean faceWithBack,
                     double speedFraction, String label, boolean wallContact, boolean allowUnderHive, LegStop stop, PathPlan plan,
                     String note) {
            super(StepKind.DRIVE, note);
            if (target == null || mode == null) {
                throw new IllegalArgumentException("a DRIVE needs a target pose and a heading mode");
            }
            if (mode == HeadingMode.FACE_POINT && facePoint == null) {
                throw new IllegalArgumentException("FACE_POINT needs the point to face");
            }
            if (!(speedFraction > 0.0 && speedFraction <= 1.0)) {
                throw new IllegalArgumentException("speed fraction must be in (0, 1], got " + speedFraction);
            }
            this.via = Collections.unmodifiableList(new ArrayList<Point2>(via));
            this.target = target;
            this.mode = mode;
            this.facePoint = facePoint;
            this.faceWithBack = faceWithBack;
            this.speedFraction = speedFraction;
            this.label = label;
            this.wallContact = wallContact;
            this.allowUnderHive = allowUnderHive;
            this.stop = stop;
            this.plan = plan;
        }

        /** PathPlanner extras of the leg. */
        public PathPlan plan() {
            return plan;
        }

        public Drive withPlan(PathPlan newPlan) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, stop, newPlan, note());
        }

        /** Bezier control points (empty = straight line). */
        public List<Point2> via() {
            return via;
        }

        /** Where the leg ends; the heading is used only by LINEAR and CONSTANT. */
        public Pose2 target() {
            return target;
        }

        public HeadingMode mode() {
            return mode;
        }

        /** FACE_POINT only, else null. */
        public Point2 facePoint() {
            return facePoint;
        }

        /** FACE_POINT only: the back (shooter) points at the point. */
        public boolean faceWithBack() {
            return faceWithBack;
        }

        /** Fraction (0, 1] of cruise speed. */
        public double speedFraction() {
            return speedFraction;
        }

        public String label() {
            return label;
        }

        /** The leg touches a wall on purpose (a note only). */
        public boolean isWallContact() {
            return wallContact;
        }

        /** The leg may drive under the HIVE, never in a spill zone while POLLEN fall (G409). */
        public boolean allowsUnderHive() {
            return allowUnderHive;
        }

        public LegStop stop() {
            return stop;
        }

        public Drive withStop(LegStop newStop) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, newStop, plan, note());
        }

        public Drive withVia(List<Point2> newVia) {
            return new Drive(newVia, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, stop, plan, note());
        }

        public Drive withSpeed(double fraction) {
            return new Drive(via, target, mode, facePoint, faceWithBack, fraction, label, wallContact, allowUnderHive, stop, plan, note());
        }

        public Drive withLabel(String newLabel) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, newLabel, wallContact, allowUnderHive, stop, plan, note());
        }

        public Drive withWallContact(boolean contact) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, label, contact, allowUnderHive, stop, plan, note());
        }

        public Drive withAllowUnderHive(boolean allow) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allow, stop, plan, note());
        }

        @Override
        public Step withNote(String note) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, stop, plan, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            List<Point2> v = new ArrayList<Point2>();
            for (Point2 p : via) {
                v.add(rotate(p, fieldSize));
            }
            return new Drive(v, rotate(target, fieldSize), mode, facePoint == null ? null : rotate(facePoint, fieldSize),
                    faceWithBack, speedFraction, label, wallContact, allowUnderHive, stop, plan.halfTurn(fieldSize), note());
        }

        @Override
        public String describe() {
            String name = label.isEmpty() ? "" : " " + label;
            String curve = via.isEmpty() ? "" : " curve(" + via.size() + ")";
            return "DRIVE" + name + " " + mode.name().toLowerCase(Locale.ROOT).replace('_', ' ') + curve
                    + " to " + fmt(target.x) + ", " + fmt(target.y) + (allowUnderHive ? " (may go under the HIVE)" : "")
                    + (plan.isEmpty() ? "" : " " + plan.describe());
        }
    }

    /** Take POLLEN from a GARDEN, the floor or a FLOWER (shovel collect; needs an empty robot, G407). */
    public static final class Intake extends Step {
        private final IntakeSource source;
        private final Point2 target;
        private final Pose2 robotPose;
        private final double dwellSec;
        private final int expectedCount;

        public Intake(IntakeSource source, Point2 target, Pose2 robotPose, double dwellSec, int expectedCount,
                      String note) {
            super(StepKind.INTAKE, note);
            if (source == null || target == null) {
                throw new IllegalArgumentException("an INTAKE needs a source and a target point");
            }
            if (source != IntakeSource.FLOWER && robotPose == null) {
                throw new IllegalArgumentException("a GARDEN or floor INTAKE needs the robot pose to take the POLLEN from");
            }
            if (!(dwellSec >= 0.0)) {
                throw new IllegalArgumentException("dwell seconds must be >= 0, got " + dwellSec);
            }
            if (expectedCount < 1) {
                throw new IllegalArgumentException("expected POLLEN count must be >= 1, got " + expectedCount);
            }
            this.source = source;
            this.target = target;
            this.robotPose = source == IntakeSource.FLOWER ? null : robotPose;
            this.dwellSec = source == IntakeSource.FLOWER ? 0.0 : dwellSec;
            this.expectedCount = expectedCount;
        }

        public static Intake flower(Point2 target, int expectedCount, String note) {
            return new Intake(IntakeSource.FLOWER, target, null, 0.0, expectedCount, note);
        }

        public IntakeSource source() {
            return source;
        }

        /** A POLLEN, the FLOWER center or the middle of the GARDEN line. */
        public Point2 target() {
            return target;
        }

        /** GARDEN or floor: where to take it from. FLOWER: null (derived by FlowerCollectPlan). */
        public Pose2 robotPose() {
            return robotPose;
        }

        /** Intake time (s) at the pose; 0 for a FLOWER. */
        public double dwellSec() {
            return dwellSec;
        }

        /** POLLEN this step is expected to add. */
        public int expectedCount() {
            return expectedCount;
        }

        @Override
        public Step withNote(String note) {
            return new Intake(source, target, robotPose, dwellSec, expectedCount, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            return new Intake(source, rotate(target, fieldSize), robotPose == null ? null : rotate(robotPose, fieldSize), dwellSec,
                    expectedCount, note());
        }

        @Override
        public String describe() {
            if (source == IntakeSource.FLOWER) {
                return "INTAKE FLOWER: collect its POLLEN with the shovel (come empty)";
            }
            return "INTAKE " + source + " +" + expectedCount + " from " + fmt(robotPose);
        }
    }

    /** Launch POLLEN at a cell of our HIVE. Pose null = the runtime solver picks it. */
    public static final class Shoot extends Step {
        private final ShootTarget target;
        private final Pose2 pose;
        private final int count;
        private final double fixedSeconds;
        /** Route time (s) the volley must be over by; NaN = no limit. */
        private final double endBySec;

        public Shoot(ShootTarget target, Pose2 pose, int count, double fixedSeconds, String note) {
            this(target, pose, count, fixedSeconds, Double.NaN, note);
        }

        private Shoot(ShootTarget target, Pose2 pose, int count, double fixedSeconds, double endBySec, String note) {
            super(StepKind.SHOOT, note);
            if (!Double.isNaN(endBySec) && !(endBySec > 0.0)) {
                throw new IllegalArgumentException("the end-by time of a SHOOT is a route-clock time and must be > 0 s, got " + endBySec);
            }
            this.endBySec = endBySec;
            if (target == null) {
                throw new IllegalArgumentException("a SHOOT needs a target");
            }
            if (count < 1) {
                throw new IllegalArgumentException("a SHOOT must fire at least 1 POLLEN, got " + count);
            }
            if (!Double.isNaN(fixedSeconds) && !(fixedSeconds >= 0.0)) {
                throw new IllegalArgumentException("fixed seconds must be >= 0 or NaN, got " + fixedSeconds);
            }
            this.target = target;
            this.pose = pose;
            this.count = count;
            this.fixedSeconds = fixedSeconds;
        }

        public ShootTarget target() {
            return target;
        }

        public Pose2 poseOrNull() {
            return pose;
        }

        public boolean isAutoPose() {
            return pose == null;
        }

        public int count() {
            return count;
        }

        public boolean hasFixedSeconds() {
            return !Double.isNaN(fixedSeconds);
        }

        /** Fixed duration (s), or NaN if the timing model decides. */
        public double fixedSeconds() {
            return fixedSeconds;
        }

        public Shoot withFixedSeconds(double seconds) {
            return new Shoot(target, pose, count, seconds, endBySec, note());
        }

        public boolean hasEndBy() {
            return !Double.isNaN(endBySec);
        }

        public double endBySec() {
            return endBySec;
        }

        public Shoot withEndBy(double routeSec) {
            return new Shoot(target, pose, count, fixedSeconds, routeSec, note());
        }

        @Override
        public Step withNote(String note) {
            return new Shoot(target, pose, count, fixedSeconds, endBySec, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            // a fixed side flips
            return new Shoot(target.halfTurn(), pose == null ? null : rotate(pose, fieldSize), count, fixedSeconds,
                    endBySec, note());
        }

        @Override
        public String describe() {
            return "SHOOT " + count + " at " + target + (pose == null ? " from the solver's pose" : " from " + fmt(pose))
                    + (hasEndBy() ? ", over by " + fmt(endBySec) + " s on the route clock" : "");
        }
    }

    /** Do nothing for a while. */
    public static final class Wait extends Step {
        private final double seconds;
        /** Route time (s) a wait-until ends at; NaN for a plain wait. */
        private final double untilSec;

        public Wait(double seconds, String note) {
            this(seconds, Double.NaN, note);
        }

        private Wait(double seconds, double untilSec, String note) {
            super(StepKind.WAIT, note);
            if (!(seconds >= 0.0)) {
                throw new IllegalArgumentException("wait seconds must be >= 0, got " + seconds);
            }
            if (!Double.isNaN(untilSec) && !(untilSec >= 0.0)) {
                throw new IllegalArgumentException("wait-until time must be >= 0 s, got " + untilSec);
            }
            this.seconds = seconds;
            this.untilSec = untilSec;
        }

        public static Wait until(double routeSec, String note) {
            return new Wait(0.0, routeSec, note);
        }

        public double seconds() {
            return seconds;
        }

        public boolean isUntil() {
            return !Double.isNaN(untilSec);
        }

        public double untilSec() {
            return untilSec;
        }

        /** Seconds this wait takes if it starts at route time nowSec. */
        public double secondsFrom(double nowSec) {
            return isUntil() ? Math.max(0.0, untilSec - nowSec) : seconds;
        }

        @Override
        public Step withNote(String note) {
            return new Wait(seconds, untilSec, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            return this;
        }

        @Override
        public String describe() {
            return isUntil() ? "WAIT until " + fmt(untilSec) + " s" : "WAIT " + fmt(seconds) + " s";
        }
    }

    /** Stand still until the camera sees the HIVE tipped UP and steady. Time alone never shoots (G417). */
    public static final class WaitForTip extends Step {
        private final double giveUpSec;
        /** The latest give-up counts to the end of AUTO, not the time budget. */
        private final boolean byAutoEnd;
        /** A tip confirmed after this route time (s) takes the LATE branch; NaN = none. */
        private final double lateAfterSec;

        public WaitForTip(double giveUpSec, String note) {
            this(giveUpSec, false, Double.NaN, note);
        }

        private WaitForTip(double giveUpSec, boolean byAutoEnd, double lateAfterSec, String note) {
            super(StepKind.WAIT_FOR_TIP, note);
            this.byAutoEnd = byAutoEnd;
            if (!(giveUpSec > 0.0)) {
                throw new IllegalArgumentException("the give-up time of a WAIT_FOR_TIP is a route-clock time and must be > 0 s, got "
                        + giveUpSec);
            }
            if (!Double.isNaN(lateAfterSec) && !(lateAfterSec > 0.0)) {
                throw new IllegalArgumentException("the late-branch time of a WAIT_FOR_TIP must be > 0 s, got " + lateAfterSec);
            }
            this.giveUpSec = giveUpSec;
            this.lateAfterSec = lateAfterSec;
        }

        /** Route time (s) the robot stops waiting and skips the volleys that need the tip. */
        public double giveUpSec() {
            return giveUpSec;
        }

        public boolean giveUpByAutoEnd() {
            return byAutoEnd;
        }

        public double lateAfterSec() {
            return lateAfterSec;
        }

        public boolean hasLateBranch() {
            return !Double.isNaN(lateAfterSec);
        }

        public WaitForTip withGiveUpByAutoEnd() {
            return new WaitForTip(giveUpSec, true, lateAfterSec, note());
        }

        public WaitForTip withLateAfter(double sec) {
            return new WaitForTip(giveUpSec, byAutoEnd, sec, note());
        }

        @Override
        public Step withNote(String note) {
            return new WaitForTip(giveUpSec, byAutoEnd, lateAfterSec, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            return this;
        }

        @Override
        public String describe() {
            return "WAIT_FOR_TIP until the camera sees the HIVE tipped, giving up at " + fmt(giveUpSec) + " s on the route clock"
                    + (hasLateBranch() ? " (a tip seen after " + fmt(lateAfterSec) + " s takes the late branch)" : "");
        }
    }

    /** Finish partly inside our LOADING ZONE. */
    public static final class Park extends Step {
        private final Pose2 pose;

        public Park(Pose2 pose, String note) {
            super(StepKind.PARK, note);
            if (pose == null) {
                throw new IllegalArgumentException("park pose must not be null");
            }
            this.pose = pose;
        }

        public Pose2 pose() {
            return pose;
        }

        @Override
        public Step withNote(String note) {
            return new Park(pose, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            return new Park(rotate(pose, fieldSize), note());
        }

        @Override
        public String describe() {
            return "PARK at " + fmt(pose);
        }
    }
}
