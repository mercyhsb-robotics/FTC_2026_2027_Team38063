package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * A FLOWER release with ONE flat wheel (two cannot pinch a POLLEN): drive in off center, slide the wheel into the ball and back per POLLEN,
 * back out. The POLLEN fall out onto the field for TELEOP; the robot takes none.
 * Rules ({@link RouteValidator}): I1 no wall hit; I2 CHASSIS off the plate; I3 only the pressing wheel on it; I4 straight in; I5 reach.
 */
public final class FlowerPress {
    /** Index of the FLOWER (position in {@code FieldGeometry.FLOWER_CENTERS_IN}). */
    public final int flower;
    /** The flat intake wheel that does the work: LEFT or RIGHT (the robot's own), never AUTO. */
    public final IntakeWheel wheel;
    /** What the route asked for: AUTO (the program chose {@link #wheel}) or the wheel to use. */
    public final IntakeWheel requested;
    /** The numbers (wheel reach, clearance, offsets) the pick-up was derived from. */
    public final FlowerWiggle.Spec spec;
    /** The derived wiggle for this wheel (wall frame): standoff, slide, whether the wheel reaches. */
    public final FlowerWiggle.Solution solution;
    /** Start pose of the straight final approach. */
    public final Pose2 lineUp;
    /** Pose where the approach ends and the wiggle begins (facing the wall, wheel beside the ball). */
    public final Pose2 start;
    /** The pose at the end of the push: {@link #start} slid sideways toward the ball (same heading). */
    public final Pose2 pushed;
    /** The pose after backing straight out. The INTAKE step ends here. */
    public final Pose2 retreat;
    /** How many POLLEN the wiggle is to knock out of the FLOWER. */
    public final int count;
    /** Push-and-release cycles, capped by {@code Auto.FLOWER_WIGGLE_MAX_CYCLES} (see {@link #pollenDelivered}). */
    public final int cycles;
    /** Length of the straight final approach, inches. */
    public final double approachLengthIn;
    /** How far the robot backs out, inches. */
    public final double retreatLengthIn;
    /** The straight, slow final approach {@code lineUp -> start}. */
    public final DrivePath approach;
    /** The push {@code start -> pushed}, a sideways slide (the way back sweeps the same poses). */
    public final DrivePath swing;
    /** The straight, slow retreat {@code start -> retreat}. */
    public final DrivePath retreatPath;

    private FlowerPress(int flower, IntakeWheel wheel, IntakeWheel requested, FlowerWiggle.Spec spec, FlowerWiggle.Solution solution,
                        Pose2 lineUp, Pose2 start, Pose2 pushed, Pose2 retreat, int count, int cycles, double approachLengthIn,
                        double retreatLengthIn) {
        this.flower = flower;
        this.wheel = wheel;
        this.requested = requested;
        this.spec = spec;
        this.solution = solution;
        this.lineUp = lineUp;
        this.start = start;
        this.pushed = pushed;
        this.retreat = retreat;
        this.count = count;
        this.cycles = cycles;
        this.approachLengthIn = approachLengthIn;
        this.retreatLengthIn = retreatLengthIn;
        this.approach = DrivePath.straight(lineUp, start);
        this.swing = DrivePath.straight(start, pushed);
        this.retreatPath = DrivePath.straight(start, retreat);
    }

    /** Pick-up of {@code count} POLLEN from FLOWER {@code flower} with {@code wheel} (LEFT or RIGHT) and the numbers in {@code spec}. */
    static FlowerPress plan(AllianceField field, FlowerWiggle.Spec spec, int flower, IntakeWheel wheel, IntakeWheel requested, int count,
                            double retreatLengthIn) {
        return plan(field, spec, flower, FlowerWiggle.solve(wheel, spec), requested, count, retreatLengthIn);
    }

    /** As above for an already worked-out wiggle. Tests use it to give the validator a pick-up that is NOT the derived one. */
    static FlowerPress plan(AllianceField field, FlowerWiggle.Spec spec, int flower, FlowerWiggle.Solution s, IntakeWheel requested, int count,
                            double retreatLengthIn) {
        double approachLen = BioBuzzConstants.Auto.FLOWER_APPROACH_LENGTH_IN;
        Pose2 lineUp = field.flowerPose(flower, s.standoffIn + approachLen, s.lateralIn, Math.PI);
        Pose2 start = field.flowerPose(flower, s.standoffIn, s.lateralIn, Math.PI);
        Pose2 pushed = field.flowerPose(flower, s.standoffIn, s.lateralIn + s.slideIn, Math.PI);
        Pose2 retreat = field.flowerPose(flower, s.standoffIn + retreatLengthIn, s.lateralIn, Math.PI);
        return new FlowerPress(flower, s.wheel, requested, spec, s, lineUp, start, pushed, retreat, count,
                FlowerWiggle.cyclesFor(spec, count), approachLen, retreatLengthIn);
    }

    /** As the longer {@code plan}, with the real robot's numbers and the default retreat. */
    public static FlowerPress plan(AllianceField field, int flower, IntakeWheel wheel, int count) {
        return plan(field, FlowerWiggle.Spec.fromConstants(), flower, wheel, wheel, count, BioBuzzConstants.Auto.FLOWER_RETREAT_LENGTH_IN);
    }

    /**
     * The pick-up an INTAKE step makes, or null if the step is not from a FLOWER or not near one (the validator warns separately).
     * With AUTO the wheel is the {@link WheelChoice} pick without neighbours; inside a route read {@code RouteAnalysis.StepInfo#press}.
     */
    public static FlowerPress of(Step.Intake step, AllianceField field) {
        return of(step, field, FlowerWiggle.Spec.fromConstants());
    }

    /** As {@link #of(Step.Intake, AllianceField)} for other numbers (a "what if the wheels were longer?"). */
    public static FlowerPress of(Step.Intake step, AllianceField field, FlowerWiggle.Spec spec) {
        if (step.source() != IntakeSource.FLOWER) {
            return null;
        }
        int f = field.nearestFlower(step.target());
        if (f < 0) {
            return null;
        }
        return WheelChoice.choose(field, new TimingModel().withFlowerSpec(spec), step, f, null, WheelChoice.Lookahead.none()).press();
    }

    /** How far (in) {@code p} is past the line-up toward {@link #start}: 0 at the line-up, {@link #approachLengthIn} at the start. */
    public double alongIn(Pose2 p) {
        return lineUp.forwardOf(p.x, p.y);
    }

    /**
     * True when {@code p} already stands on the straight line in (line-up to start), within {@code tolIn} (in) and
     * {@code headingTolRad}: the robot can drive straight in from there, with no step back to the line-up.
     */
    public boolean onLine(Pose2 p, double tolIn, double headingTolRad) {
        double along = alongIn(p);
        return along >= -tolIn && along <= approachLengthIn + tolIn && Math.abs(lineUp.leftOf(p.x, p.y)) <= tolIn
                && Angles.distance(p.heading, start.heading) <= headingTolRad;
    }

    /** The same release, but the straight approach starts at the point of the line nearest to {@code p} (shorter, never backward). */
    public FlowerPress startingAt(Pose2 p) {
        double along = Math.max(0.0, Math.min(approachLengthIn, alongIn(p)));
        Pose2 from = new Pose2(lineUp.x + along * Math.cos(start.heading), lineUp.y + along * Math.sin(start.heading), start.heading);
        return new FlowerPress(flower, wheel, requested, spec, solution, from, start, pushed, retreat, count, cycles,
                approachLengthIn - along, retreatLengthIn);
    }

    /** Spare cycles in {@link #cycles}: the ones above what the POLLEN need ({@link FlowerWiggle#neededCycles}); 0 or more. */
    public int spareCycles() {
        return Math.max(0, cycles - FlowerWiggle.neededCycles(spec, count));
    }

    /** The same release without the spare cycles (what a late robot still does). */
    public FlowerPress withoutSpareCycles() {
        return new FlowerPress(flower, wheel, requested, spec, solution, lineUp, start, pushed, retreat, count, cycles - spareCycles(),
                approachLengthIn, retreatLengthIn);
    }

    /** POLLEN this wiggle really knocks out of the FLOWER: at most {@link #count}, less when {@link #cycles} were capped. None go into the robot. */
    public int pollenDelivered() {
        return Math.min(count, FlowerWiggle.pollenFor(spec, cycles));
    }

    /** True if the wheel gets within the press offset of the ball without breaking a rule (see {@link FlowerWiggle.Solution#reaches}). */
    public boolean reaches() {
        return solution.reaches;
    }

    /** Middle of the pressing wheel at the start of the wiggle (field inches). */
    public Point2 wheelAtStart() {
        return Footprint.wheelCenter(start, wheel);
    }

    /** Middle of the pressing wheel at the end of the push (field inches). */
    public Point2 wheelPushed() {
        return Footprint.wheelCenter(pushed, wheel);
    }

    /**
     * How far (in) short of {@link #pushed}, along the slide, the wheel first touches the ball. Closer than this the wheel is
     * pressing on the ball. Uses the wheel and POLLEN sizes and the start and press offsets.
     */
    public double touchBeforePushedIn() {
        double touching = (BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN + FieldGeometry.POLLEN_DIAMETER_IN) / 2.0;
        double pushedAlong = Math.max(0.0, spec.startOffsetIn - Math.abs(solution.slideIn));    // wheel to ball along the wall, pushed
        double towardWall2 = spec.pressOffsetIn * spec.pressOffsetIn - pushedAlong * pushedAlong;  // the rest of the press offset, squared
        double touchAlong = Math.sqrt(Math.max(0.0, touching * touching - towardWall2));
        return Math.max(0.0, touchAlong - pushedAlong);
    }

    /** Middle of the bottom POLLEN of this FLOWER (field inches). */
    public Point2 ball(AllianceField field) {
        return field.flowerCenter(flower);
    }

    /** One short line for lists: FLOWER number, wheel, slide in inches and number of cycles. */
    public String describe() {
        return String.format(Locale.ROOT, "FLOWER %d with the %s wheel: %s wiggle x%d", flower + 1, wheel, solution.pushText(), cycles);
    }
}
