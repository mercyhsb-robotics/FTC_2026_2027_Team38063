package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** An auto route as DATA, written for RED; forAlliance gives BLUE (half turn, not mirrored). Headings in deg, CCW, 0 = +x. */
public final class AutoRoute {
    private final String id;
    private final String title;
    private final String description;
    private final String startTile;
    private final Alliance alliance;
    private final FirstTip firstTip;
    /** Partner tip time this route assumes (s); NaN = Auto.PARTNER_FIRST_TIP_DONE_SEC. */
    private final double partnerTipDoneSec;
    private final List<Step> steps;
    /** Steps the LATE branch skips. */
    private final Set<Integer> fullPlanOnly;
    /** Steps that run only when no tip is seen. */
    private final Set<Integer> giveUpOnly;
    /** Steps skipped when no tip is seen. */
    private final Set<Integer> skippedOnGiveUp;

    private AutoRoute(String id, String title, String description, String startTile, Alliance alliance,
                      FirstTip firstTip, double partnerTipDoneSec, List<Step> steps, Set<Integer> fullPlanOnly,
                      Set<Integer> giveUpOnly, Set<Integer> skippedOnGiveUp) {
        this.id = id;
        this.title = title;
        this.description = description;
        this.startTile = startTile;
        this.alliance = alliance;
        this.firstTip = firstTip;
        this.partnerTipDoneSec = partnerTipDoneSec;
        this.steps = Collections.unmodifiableList(new ArrayList<Step>(steps));
        this.fullPlanOnly = Collections.unmodifiableSet(new TreeSet<Integer>(fullPlanOnly));
        this.giveUpOnly = Collections.unmodifiableSet(new TreeSet<Integer>(giveUpOnly));
        this.skippedOnGiveUp = Collections.unmodifiableSet(new TreeSet<Integer>(skippedOnGiveUp));
    }

    public boolean fullPlanOnly(int index) {
        return fullPlanOnly.contains(index);
    }

    public boolean hasFullPlanOnlySteps() {
        return !fullPlanOnly.isEmpty();
    }

    public boolean giveUpOnly(int index) {
        return giveUpOnly.contains(index);
    }

    public boolean hasGiveUpOnlySteps() {
        return !giveUpOnly.isEmpty();
    }

    public boolean skippedOnGiveUp(int index) {
        return skippedOnGiveUp.contains(index);
    }

    /** Stable machine name; never changes once a route is in use. */
    public String id() {
        return id;
    }

    public String title() {
        return title;
    }

    public String description() {
        return description;
    }

    /** The start tile in this route's frame, e.g. "B1". For people only; the pose is the truth. */
    public String startTile() {
        return startTile;
    }

    public Alliance alliance() {
        return alliance;
    }

    public FirstTip firstTip() {
        return firstTip;
    }

    /** Route time (s) the partner's tip is assumed done; NaN for SELF. */
    public double partnerTipSec() {
        if (firstTip != FirstTip.PARTNER) {
            return Double.NaN;
        }
        return Double.isNaN(partnerTipDoneSec) ? BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC : partnerTipDoneSec;
    }

    /** Summary for a route that never shoots. */
    public static final String NO_SHOT_SUMMARY = "none: this route never shoots";

    /** One line for people about who shoots the first tip. */
    public String firstTipSummary() {
        if (firstTip == FirstTip.SELF && !shoots()) {
            return NO_SHOT_SUMMARY;
        }
        return firstTip.summary(partnerTipSec());
    }

    public boolean shoots() {
        for (Step s : steps) {
            if (s instanceof Step.Shoot) {
                return true;
            }
        }
        return false;
    }

    public List<Step> steps() {
        return steps;
    }

    public Step step(int index) {
        return steps.get(index);
    }

    /** True if a FLOWER collect between the tip wait and the full-plan steps makes the late decision. */
    public boolean lateDecisionAtFlower(int wait) {
        boolean collect = false;
        for (int j = wait + 1; j < steps.size(); j++) {
            if (fullPlanOnly(j)) {
                return collect;
            }
            Step s = steps.get(j);
            collect |= s instanceof Step.Intake && ((Step.Intake) s).source() == IntakeSource.FLOWER;
        }
        return false;
    }

    public int size() {
        return steps.size();
    }

    public Pose2 startPose() {
        return ((Step.Start) steps.get(0)).pose();
    }

    /** The same route from another start pose. */
    public AutoRoute withStartPose(Pose2 start) {
        List<Step> moved = new ArrayList<Step>(steps);
        moved.set(0, new Step.Start(start, steps.get(0).note()));
        return new AutoRoute(id, title, description, startTile, alliance, firstTip, partnerTipDoneSec, moved, fullPlanOnly, giveUpOnly, skippedOnGiveUp);
    }

    /** This route in the given alliance's frame. */
    public AutoRoute forAlliance(Alliance target) {
        if (target == alliance) {
            return this;
        }
        List<Step> turned = new ArrayList<Step>();
        for (Step s : steps) {
            turned.add(s.halfTurn(FieldGeometry.SIZE_IN));
        }
        // the tile name turns with the pose
        Pose2 turnedStart = ((Step.Start) turned.get(0)).pose();
        String turnedTile = startTile.isEmpty() ? "" : TileGrid.nameAt(turnedStart.x, turnedStart.y);
        return new AutoRoute(id, title, description, turnedTile, target, firstTip, partnerTipDoneSec, turned, fullPlanOnly, giveUpOnly, skippedOnGiveUp);
    }

    public RouteAnalysis analyze() {
        return RouteAnalysis.of(this);
    }

    public double estimatedSeconds() {
        return analyze().totalSeconds();
    }

    /** AUTO points we can claim (a partner's tip does not count). */
    public int claimablePoints() {
        return analyze().points();
    }

    /** POLLEN taken in minus POLLEN fired. */
    public int pollenBalance() {
        return analyze().pollenBalance();
    }

    /** The robot pose after each step. */
    public List<Pose2> endPoses() {
        List<Pose2> out = new ArrayList<Pose2>();
        for (RouteAnalysis.StepInfo info : analyze().steps()) {
            out.add(info.to);
        }
        return out;
    }

    @Override
    public String toString() {
        return "AutoRoute{" + id + ", " + alliance + ", " + steps.size() + " steps}";
    }

    public static Builder builder(String id) {
        return new Builder(id);
    }

    /** Step methods add a step; modifier methods change the step added last. */
    public static final class Builder {
        private final String id;
        private String title;
        private String description = "";
        private String startTile = "";
        private FirstTip firstTip = FirstTip.SELF;
        private double partnerTipDoneSec = Double.NaN;
        private final List<Step> steps = new ArrayList<Step>();
        private final Set<Integer> fullPlanOnly = new TreeSet<Integer>();
        private final Set<Integer> giveUpOnly = new TreeSet<Integer>();
        private final Set<Integer> skippedOnGiveUp = new TreeSet<Integer>();

        private Builder(String id) {
            if (id == null || id.trim().isEmpty()) {
                throw new IllegalArgumentException("a route needs an id");
            }
            this.id = id.trim();
            this.title = this.id;
        }

        public Builder title(String title) {
            this.title = title;
            return this;
        }

        public Builder description(String description) {
            this.description = description;
            return this;
        }

        public Builder startTile(String startTile) {
            this.startTile = startTile;
            return this;
        }

        public Builder firstTip(FirstTip firstTip) {
            if (firstTip == null) {
                throw new IllegalArgumentException("firstTip must not be null");
            }
            this.firstTip = firstTip;
            return this;
        }

        /** The partner shoots the first tip, so the other cell comes up then: wait for it (waitForTip). */
        public Builder partnerTipsFirst() {
            return firstTip(FirstTip.PARTNER);
        }

        /** As partnerTipsFirst(), with this route's own assumed tip time (s). */
        public Builder partnerTipsFirst(double tipDoneSec) {
            if (!(tipDoneSec > 0.0)) {
                throw new IllegalArgumentException("the partner's tip time must be more than 0 s, not " + tipDoneSec);
            }
            this.partnerTipDoneSec = tipDoneSec;
            return firstTip(FirstTip.PARTNER);
        }

        /** Start pose (in, deg); must be first. */
        public Builder start(double x, double y, double headingDeg) {
            steps.add(new Step.Start(Pose2.ofDegrees(x, y, headingDeg), ""));
            return this;
        }

        /** Front along the travel direction (heading ignored). */
        public Builder driveTangent(double x, double y) {
            return driveTangent(x, y, 0.0);
        }

        public Builder driveTangent(double x, double y, double nominalHeadingDeg) {
            return addDrive(x, y, nominalHeadingDeg, HeadingMode.TANGENT, null, false);
        }

        /** Back (shooter) along the travel direction (heading ignored). */
        public Builder driveReverseTangent(double x, double y) {
            return driveReverseTangent(x, y, 0.0);
        }

        public Builder driveReverseTangent(double x, double y, double nominalHeadingDeg) {
            return addDrive(x, y, nominalHeadingDeg, HeadingMode.REVERSE_TANGENT, null, false);
        }

        /** Turns evenly to the heading along the leg. */
        public Builder driveLinear(double x, double y, double headingDeg) {
            return addDrive(x, y, headingDeg, HeadingMode.LINEAR, null, false);
        }

        /** Holds the heading (strafes if needed). */
        public Builder driveConstant(double x, double y, double headingDeg) {
            return addDrive(x, y, headingDeg, HeadingMode.CONSTANT, null, false);
        }

        /** Front faces (px, py) along the leg. */
        public Builder driveFacing(double x, double y, double px, double py) {
            return addDrive(x, y, 0.0, HeadingMode.FACE_POINT, new Point2(px, py), false);
        }

        /** Back (shooter) faces (px, py) along the leg. */
        public Builder driveBackFacing(double x, double y, double px, double py) {
            return addDrive(x, y, 0.0, HeadingMode.FACE_POINT, new Point2(px, py), true);
        }

        private Builder addDrive(double x, double y, double headingDeg, HeadingMode mode, Point2 face, boolean back) {
            steps.add(new Step.Drive(Collections.<Point2>emptyList(), Pose2.ofDegrees(x, y, headingDeg), mode, face,
                    back, 1.0, "", false, false, LegStop.AUTO, ""));
            return this;
        }

        /** Bezier control point on the last DRIVE: the path bends toward it. */
        public Builder via(double x, double y) {
            Step.Drive d = lastDrive("via");
            List<Point2> v = new ArrayList<Point2>(d.via());
            v.add(new Point2(x, y));
            return replaceLast(d.withVia(v));
        }

        /** At share {@code at} (0-1) of the last DRIVE the robot faces {@code headingDeg}. */
        public Builder rotationTarget(double at, double headingDeg) {
            Step.Drive d = lastDrive("rotationTarget");
            return replaceLast(d.withPlan(d.plan().withRotationTarget(at, headingDeg)));
        }

        /** From share {@code from} to {@code to} of the last DRIVE the back faces (px, py). */
        public Builder backTowards(double from, double to, double px, double py) {
            Step.Drive d = lastDrive("backTowards");
            return replaceLast(d.withPlan(d.plan().withPointTowards(from, to, new Point2(px, py), true)));
        }

        /** At most {@code fraction} of full speed between those shares of the last DRIVE. */
        public Builder speedZone(double from, double to, double fraction) {
            Step.Drive d = lastDrive("speedZone");
            return replaceLast(d.withPlan(d.plan().withSpeedZone(from, to, fraction)));
        }

        public Builder event(double at, PathPlan.Event event) {
            Step.Drive d = lastDrive("event");
            return replaceLast(d.withPlan(d.plan().withEvent(at, event)));
        }

        /** Fraction (0, 1] of cruise speed. */
        public Builder speed(double fraction) {
            return replaceLast(lastDrive("speed").withSpeed(fraction));
        }

        /** Brake gently at the end. */
        public Builder gentleStop() {
            return replaceLast(lastDrive("gentleStop").withStop(LegStop.GENTLE));
        }

        public Builder label(String label) {
            return replaceLast(lastDrive("label").withLabel(label));
        }

        /** A note only: it gives no extra room. */
        public Builder wallContact() {
            return replaceLast(lastDrive("wallContact").withWallContact(true));
        }

        /** Lets the last DRIVE go under the HIVE (never in a spill zone while POLLEN fall, G409). */
        public Builder allowUnderHive() {
            return replaceLast(lastDrive("allowUnderHive").withAllowUnderHive(true));
        }

        /** Loose POLLEN from the tiles. */
        public Builder intakeFloor(double targetX, double targetY, double robotX, double robotY, double robotHeadingDeg,
                                   int count) {
            return intake(IntakeSource.FLOOR, targetX, targetY, robotX, robotY, robotHeadingDeg,
                    BioBuzzConstants.Auto.INTAKE_DWELL_FLOOR_SEC, count);
        }

        /** Shovel collect at a FLOWER center; the robot must come empty (G407). */
        public Builder intakeFlower(double targetX, double targetY, int count) {
            steps.add(Step.Intake.flower(new Point2(targetX, targetY), count, ""));
            return this;
        }

        /** GARDEN pick-up: line up in front of the pose, drive straight in to the wall, back out. */
        public Builder intakeGarden(double targetX, double targetY, double robotX, double robotY, double robotHeadingDeg,
                                    int count) {
            return intake(IntakeSource.GARDEN, targetX, targetY, robotX, robotY, robotHeadingDeg,
                    BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC, count);
        }

        /** A FLOWER ignores the robot pose and dwell. */
        public Builder intake(IntakeSource source, double targetX, double targetY, double robotX, double robotY,
                              double robotHeadingDeg, double dwellSec, int count) {
            if (source == IntakeSource.FLOWER) {
                return intakeFlower(targetX, targetY, count);
            }
            steps.add(new Step.Intake(source, new Point2(targetX, targetY),
                    Pose2.ofDegrees(robotX, robotY, robotHeadingDeg), dwellSec, count, ""));
            return this;
        }

        /** Fire at the UP cell from the pose the solver picks at runtime. */
        public Builder shootUp(int count) {
            steps.add(new Step.Shoot(ShootTarget.upCell(), null, count, Double.NaN, ""));
            return this;
        }

        public Builder shootUp(double x, double y, double headingDeg, int count) {
            steps.add(new Step.Shoot(ShootTarget.upCell(), Pose2.ofDegrees(x, y, headingDeg), count, Double.NaN, ""));
            return this;
        }

        /** Fire at a fixed side of our HIVE; it must be UP then (G417). */
        public Builder shootSide(Side side, int count) {
            steps.add(new Step.Shoot(ShootTarget.fixedSide(side), null, count, Double.NaN, ""));
            return this;
        }

        public Builder shootSide(Side side, double x, double y, double headingDeg, int count) {
            steps.add(new Step.Shoot(ShootTarget.fixedSide(side), Pose2.ofDegrees(x, y, headingDeg), count, Double.NaN, ""));
            return this;
        }

        /** Fixed duration (s) for the last SHOOT. */
        public Builder launchSeconds(double seconds) {
            return replaceLast(lastOf(Step.Shoot.class, "launchSeconds", "SHOOT").withFixedSeconds(seconds));
        }

        public Builder waitSeconds(double seconds) {
            steps.add(new Step.Wait(seconds, ""));
            return this;
        }

        /** Waits until the route clock reads {@code routeSec} (s). */
        public Builder waitUntil(double routeSec) {
            steps.add(Step.Wait.until(routeSec, ""));
            return this;
        }

        /** Waits for the camera to see the tip; gives up at {@code giveUpSec} on the route clock. */
        public Builder waitForTip(double giveUpSec) {
            steps.add(new Step.WaitForTip(giveUpSec, ""));
            return this;
        }

        /** The last WAIT_FOR_TIP may give up as late as the end of AUTO allows, not just the budget. */
        public Builder giveUpByAutoEnd() {
            return replaceLast(lastOf(Step.WaitForTip.class, "giveUpByAutoEnd", "WAIT_FOR_TIP").withGiveUpByAutoEnd());
        }

        /** A tip confirmed after {@code routeSec} (s) skips the fullPlanOnly steps, so the robot still parks. */
        public Builder lateAfter(double routeSec) {
            return replaceLast(lastOf(Step.WaitForTip.class, "lateAfter", "WAIT_FOR_TIP").withLateAfter(routeSec));
        }

        /** The last step is skipped by the LATE branch. */
        public Builder fullPlanOnly() {
            last("fullPlanOnly");
            fullPlanOnly.add(steps.size() - 1);
            return this;
        }

        /** The last step runs only when no tip is seen. */
        public Builder giveUpOnly() {
            last("giveUpOnly");
            giveUpOnly.add(steps.size() - 1);
            return this;
        }

        /** The last step is left out when no tip is seen. */
        public Builder skippedOnGiveUp() {
            last("skippedOnGiveUp");
            skippedOnGiveUp.add(steps.size() - 1);
            return this;
        }

        /** The last SHOOT stops at {@code routeSec} (s) on the route clock even with POLLEN left. */
        public Builder endBy(double routeSec) {
            return replaceLast(lastOf(Step.Shoot.class, "endBy", "SHOOT").withEndBy(routeSec));
        }

        public Builder park(double x, double y, double headingDeg) {
            steps.add(new Step.Park(Pose2.ofDegrees(x, y, headingDeg), ""));
            return this;
        }

        public Builder note(String note) {
            return replaceLast(last("note").withNote(note));
        }

        public AutoRoute build() {
            if (steps.isEmpty()) {
                throw new IllegalStateException("route " + id + " has no steps");
            }
            if (steps.get(0).kind() != StepKind.START) {
                throw new IllegalStateException("route " + id + " must begin with a START step");
            }
            for (int i = 1; i < steps.size(); i++) {
                if (steps.get(i).kind() == StepKind.START) {
                    throw new IllegalStateException("route " + id + " has a second START at step " + (i + 1));
                }
            }
            return new AutoRoute(id, title == null ? id : title, description == null ? "" : description,
                    startTile == null ? "" : startTile, Alliance.RED, firstTip, partnerTipDoneSec, steps, fullPlanOnly, giveUpOnly, skippedOnGiveUp);
        }

        private Step last(String what) {
            if (steps.isEmpty()) {
                throw new IllegalStateException(what + "() needs a step to apply to, but none was added yet");
            }
            return steps.get(steps.size() - 1);
        }

        private Step.Drive lastDrive(String what) {
            return lastOf(Step.Drive.class, what, "DRIVE");
        }

        private <T extends Step> T lastOf(Class<T> type, String what, String kind) {
            Step last = last(what);
            if (!type.isInstance(last)) {
                throw new IllegalStateException(what + "() applies to a " + kind + ", but the last step is " + last.kind());
            }
            return type.cast(last);
        }

        private Builder replaceLast(Step replacement) {
            steps.set(steps.size() - 1, replacement);
            return this;
        }
    }
}
