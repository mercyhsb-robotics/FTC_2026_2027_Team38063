package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Arrays;
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * The FLOWER WIGGLE geometry: ONE flat wheel pushes the bottom POLLEN. Ball inboard: the robot turns on the spot. Ball outboard: it slides
 * sideways, facing the wall (a turn would swing the wheel away from the wall). Derives the push, the smallest safe standoff
 * ({@link PressRules}) and whether the wheel reaches ({@link Solution}).
 */
public final class FlowerWiggle {
    /** Step (inches) of the outward search for the standoff; the exact edge is then found by halving. */
    private static final double SCAN_STEP_IN = 0.05;
    /** Safety margin (inches) so the validator's own rounding never objects to a derived pose. */
    private static final double DERIVE_MARGIN_IN = 1e-6;
    /** Halvings used to find the edge of the legal standoffs. */
    private static final int HALVINGS = 50;
    /** Halvings used to find the missing wheel reach. */
    private static final int REACH_HALVINGS = 20;
    /** Steps of the quick first look at a swing: 2 = start, middle, end. */
    private static final int QUICK_POSES = 2;
    /** Most solutions kept in the cache. */
    private static final int CACHE_LIMIT = 256;
    private static final Map<Key, Solution> CACHE = new HashMap<Key, Solution>();

    private FlowerWiggle() {
    }

    /** Every estimated number of the wiggle in one object, so a test can change one. {@link #fromConstants()} is the real robot. */
    public static final class Spec {
        /** How far (inches) the flat wheels stick out in front of the chassis frame: {@code Robot.INTAKE_REACH_IN}. */
        public final double intakeReachIn;
        /** Gap (inches) the chassis keeps from the FLOWER plate during the swing: {@code Auto.FLOWER_CHASSIS_CLEARANCE_IN}. */
        public final double chassisClearanceIn;
        /** Distance (in) from wheel middle to ball middle at the start: {@code Auto.FLOWER_WHEEL_START_OFFSET_IN}. */
        public final double startOffsetIn;
        /** Distance (in) from wheel middle to ball middle at the end of the push: {@code Auto.FLOWER_WHEEL_PRESS_OFFSET_IN}. */
        public final double pressOffsetIn;
        /** True if the ball starts between the wheel and the robot's center line: {@code Auto.FLOWER_WHEEL_BALL_INBOARD}. */
        public final boolean ballInboard;
        /** The biggest turn (degrees) a turning push may use: {@code Auto.FLOWER_WIGGLE_MAX_TURN_DEG}. */
        public final double maxTurnDeg;
        /** Push-and-release cycles for one POLLEN: {@code Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN}. */
        public final int cyclesPerPollen;
        /** The most cycles one pick-up may plan: {@code Auto.FLOWER_WIGGLE_MAX_CYCLES}. */
        public final int maxCycles;

        private Spec(double intakeReachIn, double chassisClearanceIn, double startOffsetIn, double pressOffsetIn, boolean ballInboard,
                     double maxTurnDeg, int cyclesPerPollen, int maxCycles) {
            this.intakeReachIn = intakeReachIn;
            this.chassisClearanceIn = chassisClearanceIn;
            this.startOffsetIn = startOffsetIn;
            this.pressOffsetIn = pressOffsetIn;
            this.ballInboard = ballInboard;
            this.maxTurnDeg = maxTurnDeg;
            this.cyclesPerPollen = cyclesPerPollen;
            this.maxCycles = maxCycles;
        }

        /** The real robot's numbers from {@link BioBuzzConstants}. */
        public static Spec fromConstants() {
            return new Spec(BioBuzzConstants.Robot.INTAKE_REACH_IN, BioBuzzConstants.Auto.FLOWER_CHASSIS_CLEARANCE_IN,
                    BioBuzzConstants.Auto.FLOWER_WHEEL_START_OFFSET_IN, BioBuzzConstants.Auto.FLOWER_WHEEL_PRESS_OFFSET_IN,
                    BioBuzzConstants.Auto.FLOWER_WHEEL_BALL_INBOARD, BioBuzzConstants.Auto.FLOWER_WIGGLE_MAX_TURN_DEG,
                    BioBuzzConstants.Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN, BioBuzzConstants.Auto.FLOWER_WIGGLE_MAX_CYCLES);
        }

        public Spec withIntakeReach(double inches) {
            return new Spec(inches, chassisClearanceIn, startOffsetIn, pressOffsetIn, ballInboard, maxTurnDeg, cyclesPerPollen, maxCycles);
        }

        public Spec withChassisClearance(double inches) {
            return new Spec(intakeReachIn, inches, startOffsetIn, pressOffsetIn, ballInboard, maxTurnDeg, cyclesPerPollen, maxCycles);
        }

        public Spec withBallInboard(boolean inboard) {
            return new Spec(intakeReachIn, chassisClearanceIn, startOffsetIn, pressOffsetIn, inboard, maxTurnDeg, cyclesPerPollen, maxCycles);
        }

        public Spec withMaxTurnDeg(double degrees) {
            return new Spec(intakeReachIn, chassisClearanceIn, startOffsetIn, pressOffsetIn, ballInboard, degrees, cyclesPerPollen, maxCycles);
        }

        public Spec withCycles(int perPollen, int max) {
            return new Spec(intakeReachIn, chassisClearanceIn, startOffsetIn, pressOffsetIn, ballInboard, maxTurnDeg, perPollen, max);
        }

        @Override
        public boolean equals(Object o) {
            if (!(o instanceof Spec)) {
                return false;
            }
            Spec s = (Spec) o;
            return intakeReachIn == s.intakeReachIn && chassisClearanceIn == s.chassisClearanceIn && startOffsetIn == s.startOffsetIn
                    && pressOffsetIn == s.pressOffsetIn && ballInboard == s.ballInboard && maxTurnDeg == s.maxTurnDeg
                    && cyclesPerPollen == s.cyclesPerPollen && maxCycles == s.maxCycles;
        }

        @Override
        public int hashCode() {
            return Arrays.hashCode(new double[] {intakeReachIn, chassisClearanceIn, startOffsetIn, pressOffsetIn,
                    ballInboard ? 1.0 : 0.0, maxTurnDeg, cyclesPerPollen, maxCycles});
        }
    }

    /**
     * Push-and-release cycles for {@code pollen} POLLEN ({@code Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN} each):
     * at least one, at most {@code Auto.FLOWER_WIGGLE_MAX_CYCLES}.
     */
    public static int cyclesFor(Spec spec, int pollen) {
        return Math.min(spec.maxCycles, Math.max(1, pollen * spec.cyclesPerPollen));
    }

    /**
     * POLLEN that {@code cycles} cycles take out of a FLOWER: one per {@code Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN} cycles (whole POLLEN).
     * The cycles are capped ({@link #cyclesFor}). Used by {@link FlowerPress#pollenDelivered}, {@link FlowerWiggleSequence#pollenTaken}.
     */
    public static int pollenFor(Spec spec, int cycles) {
        return cycles / Math.max(1, spec.cyclesPerPollen);
    }

    /**
     * The wiggle of one wheel in the wall frame (x = distance from the wall, y = along it from the ball's middle line,
     * heading 180 degrees = facing the wall): where the robot stands, how far it turns or slides, whether the wheel reaches.
     */
    public static final class Solution {
        /** The real wheel (LEFT or RIGHT) this solution is for. */
        public final IntakeWheel wheel;
        /** The numbers it was derived from. */
        public final Spec spec;
        /** Distance (in) of the pose point from the wall: the standoff, swing included. */
        public final double standoffIn;
        /** Distance (in) of the pose point along the wall from the ball's middle line (positive = toward +y). */
        public final double lateralIn;
        /**
         * Turn of the push toward the ball (rad, positive = counter-clockwise from above).
         * If the wheel cannot reach: the closest turn within {@code Auto.FLOWER_WIGGLE_MAX_TURN_DEG}.
         */
        public final double turnRad;
        /** Sideways slide of the push along the wall (in, positive = toward +y); 0 for a turning push. */
        public final double slideIn;
        /** True if the push is a sideways slide (ball outboard), false if it is a turn on the spot (ball inboard). */
        public final boolean slides;
        /** True if the wheel gets within the press offset of the ball without breaking a rule: the pick-up works. */
        public final boolean reaches;
        /** Closest the wheel's middle gets to the ball's middle during the swing, in inches (the press offset when it reaches). */
        public final double closestIn;
        /** Extra inches the flat wheels must stick out for the pick-up to work (0 if it works); infinity if no length helps. */
        public final double missingReachIn;
        /** Standoff (in) of a straight press-in with no swing: chassis front on its clearance line, or wheel on the stop line. */
        public final double noSwingStandoffIn;
        /** Distance (inches) from the pose point to the middle of the wheel: the lever arm of the turn. */
        public final double leverArmIn;

        /** A turning push given by hand (tests use it for a pick-up that is NOT the derived one). */
        Solution(IntakeWheel wheel, Spec spec, double standoffIn, double lateralIn, double turnRad, boolean reaches, double closestIn,
                 double missingReachIn, double noSwingStandoffIn, double leverArmIn) {
            this(wheel, spec, standoffIn, lateralIn, new Push(turnRad, 0.0, false, reaches, closestIn), reaches, closestIn, missingReachIn,
                    noSwingStandoffIn, leverArmIn);
        }

        Solution(IntakeWheel wheel, Spec spec, double standoffIn, double lateralIn, Push push, boolean reaches, double closestIn,
                 double missingReachIn, double noSwingStandoffIn, double leverArmIn) {
            this.wheel = wheel;
            this.spec = spec;
            this.standoffIn = standoffIn;
            this.lateralIn = lateralIn;
            this.turnRad = push.phi;
            this.slideIn = push.slide;
            this.slides = push.isSlide;
            this.reaches = reaches;
            this.closestIn = closestIn;
            this.missingReachIn = missingReachIn;
            this.noSwingStandoffIn = noSwingStandoffIn;
            this.leverArmIn = leverArmIn;
        }

        /** The turn of the push in degrees (positive = counter-clockwise). */
        public double turnDeg() {
            return Math.toDegrees(turnRad);
        }

        /** How much farther from the wall (inches) the swing makes the robot stand than a straight press would. */
        public double swingExtraStandoffIn() {
            return standoffIn - noSwingStandoffIn;
        }

        /** The robot pose where the swing starts (the approach ends), in the wall frame. */
        public Pose2 startPose() {
            return new Pose2(standoffIn, lateralIn, Math.PI);
        }

        /** The robot pose at the end of the push, in the wall frame: the start pose turned by {@link #turnRad}, slid by {@link #slideIn}. */
        public Pose2 pushedPose() {
            return new Pose2(standoffIn, lateralIn + slideIn, Math.PI + turnRad);
        }

        /** The push in a few words, e.g. "8.2 deg turn" or "3.1 in slide". */
        public String pushText() {
            return slides ? oneDecimal(Math.abs(slideIn)) + " in slide" : oneDecimal(Math.abs(turnDeg())) + " deg turn";
        }

        /** Plain words: why the wheel does not reach, with the number the team needs; empty if it does. */
        public String shortfallText() {
            if (reaches) {
                return "";
            }
            String blocker = slides ? "the stop line or the chassis clearance" : "the turn limit (" + oneDecimal(spec.maxTurnDeg) + " degrees) or the stop line";
            String longer = Double.isInfinite(missingReachIn)
                    ? "no length of wheel would help: " + blocker + " is in the way"
                    : "the flat wheels would have to stick out " + oneDecimal(spec.intakeReachIn + missingReachIn) + " in in front of the chassis, "
                    + oneDecimal(missingReachIn) + " in more than they do (Robot.INTAKE_REACH_IN)";
            String push = slides ? oneDecimal(Math.abs(slideIn)) + " in sideways slide" : oneDecimal(Math.abs(turnDeg())) + " degree swing";
            return "with the chassis kept " + oneDecimal(spec.chassisClearanceIn) + " in off the plate through the whole " + push
                    + " (it stands " + oneDecimal(standoffIn) + " in from the wall, " + oneDecimal(swingExtraStandoffIn())
                    + " in farther than a straight press) the middle of the " + wheel + " wheel gets no closer than " + oneDecimal(closestIn)
                    + " in to the middle of the POLLEN, but the press needs " + oneDecimal(spec.pressOffsetIn) + " in; " + longer;
        }
    }

    private static final class Key {
        final IntakeWheel wheel;
        final Spec spec;

        Key(IntakeWheel wheel, Spec spec) {
            this.wheel = wheel;
            this.spec = spec;
        }

        @Override
        public boolean equals(Object o) {
            return o instanceof Key && ((Key) o).wheel == wheel && ((Key) o).spec.equals(spec);
        }

        @Override
        public int hashCode() {
            return Objects.hash(wheel, spec);
        }
    }

    /** Obstacles around one FLOWER in the wall frame: x = distance from the wall, y = distance along it from the ball's middle line. */
    private static final class Frame {
        final Rect chassisKeepOut;
        final Rect plateKeepOut;
        final Rect stopZone;
        final Rect field;

        Frame(Spec spec) {
            double half = FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
            Rect plate = new Rect(0.0, FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN, -half, half);
            chassisKeepOut = plate.inflate(spec.chassisClearanceIn);
            plateKeepOut = plate.inflate(AutoPlanning.Checker.FLOWER_KEEPOUT_MARGIN_IN);
            stopZone = new Rect(0.0, ballDepthIn(), -half, half);
            // only the wall matters here: a half-plane, written as a box much bigger than the robot
            field = new Rect(0.0, FieldGeometry.SIZE_IN, -FieldGeometry.SIZE_IN, FieldGeometry.SIZE_IN);
        }
    }

    /** How far from the wall the middle of the POLLEN stack is, in inches (also the press stop line: the wheel never goes past it). */
    static double ballDepthIn() {
        return FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN;
    }

    /** Forward distance (inches), from the pose point, of the middle of a flat wheel. */
    static double wheelForwardIn() {
        return Footprint.frontExtentIn() - BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN / 2.0;
    }

    /** The lever arm: how far the middle of a flat wheel is from the pose point, in inches. */
    public static double leverArmIn() {
        return Math.hypot(wheelForwardIn(), BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN);
    }

    /** Derives the wiggle of {@code wheel} (LEFT or RIGHT) for {@code spec}. Cached. */
    public static Solution solve(IntakeWheel wheel, Spec spec) {
        if (wheel == null || wheel.isAuto()) {
            throw new IllegalArgumentException("a wiggle is solved for LEFT or RIGHT, not " + wheel + "; WheelChoice picks one for AUTO");
        }
        Key key = new Key(wheel, spec);
        synchronized (CACHE) {
            Solution cached = CACHE.get(key);
            if (cached != null) {
                return cached;
            }
        }
        Solution fresh = derive(wheel, spec);
        synchronized (CACHE) {
            if (CACHE.size() >= CACHE_LIMIT) {
                CACHE.clear();
            }
            CACHE.put(key, fresh);
        }
        return fresh;
    }

    /** Position (in) of the pose point along the wall, so the wheel starts {@code startOffsetIn} from the ball. */
    private static double lateralOfPose(IntakeWheel wheel, Spec spec) {
        // the robot's left is toward -y; the ball is startOffset from the wheel (toward the center line if inboard)
        double s = wheel.sign();
        double toBall = spec.ballInboard ? 1.0 : -1.0;
        // ball at y = 0: wheel y = -s * toBall * start; pose point y = wheel y + s * OFFSET
        return s * (BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN - toBall * spec.startOffsetIn);
    }

    private static Solution derive(IntakeWheel wheel, Spec spec) {
        double yPose = lateralOfPose(wheel, spec);
        Frame frame = new Frame(spec);
        double[] exact = findStandoff(frame, spec, wheel, yPose, true, true);
        double noSwing = noSwingStandoff(spec);
        double lever = leverArmIn();
        if (exact != null) {
            Push t = pushFor(spec, wheel, exact[0], yPose);
            return new Solution(wheel, spec, exact[0], yPose, t, true, t.closest, 0.0, noSwing, lever);
        }
        // cannot reach: still derive the closest legal pose, and how much longer the wheels would have to be
        double[] closest = findStandoff(frame, spec, wheel, yPose, false, true);
        double depth = closest != null ? closest[0] : scanEnd(spec);
        Push t = pushFor(spec, wheel, depth, yPose);
        return new Solution(wheel, spec, depth, yPose, t, false, t.closest, missingReach(spec, wheel, yPose), noSwing, lever);
    }

    /** Standoff (in) of a straight press with no swing: chassis on its clearance line or wheel on the stop line, whichever is farther. */
    static double noSwingStandoff(Spec spec) {
        double chassis = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN + spec.chassisClearanceIn + Footprint.frontExtentIn() - spec.intakeReachIn;
        double wheelOnStopLine = ballDepthIn() + BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN / 2.0 + wheelForwardIn();
        return Math.max(chassis, wheelOnStopLine);
    }

    /** The farthest standoff worth looking at: farther out the wheel's circle cannot reach the ball at all. */
    private static double scanEnd(Spec spec) {
        return ballDepthIn() + leverArmIn() + spec.pressOffsetIn + Math.abs(lateralOfPose(IntakeWheel.LEFT, spec)) + 1.0;
    }

    /**
     * Smallest legal standoff (pose point from the wall), scanning outward: returns {standoff}, or null if none.
     * {@code requireReach}: the wheel must also reach the ball. {@code refine}: find the exact edge by halving.
     */
    private static double[] findStandoff(Frame frame, Spec spec, IntakeWheel wheel, double yPose, boolean requireReach, boolean refine) {
        double from = Footprint.frontExtentIn();                  // the wheel tips on the wall: closer than this is inside the wall
        double to = scanEnd(spec);
        double previous = Double.NaN;
        for (double d = from; d <= to; d += SCAN_STEP_IN) {
            if (acceptable(frame, spec, wheel, d, yPose, requireReach)) {
                double bad = previous;
                double good = d;
                if (refine && !Double.isNaN(bad)) {
                    for (int i = 0; i < HALVINGS; i++) {
                        double mid = (bad + good) / 2.0;
                        if (acceptable(frame, spec, wheel, mid, yPose, requireReach)) {
                            good = mid;
                        } else {
                            bad = mid;
                        }
                    }
                }
                return new double[] {good};
            }
            previous = d;
        }
        return null;
    }

    private static boolean acceptable(Frame frame, Spec spec, IntakeWheel wheel, double depth, double yPose, boolean requireReach) {
        Push t = pushFor(spec, wheel, depth, yPose);
        if (requireReach && !t.reaches) {
            return false;
        }
        return swingIsLegal(frame, spec, wheel, depth, yPose, t);
    }

    /** Every rule of the push at every pose: a quick check of a few poses, then an exact sweep ({@link Sweep}). */
    private static boolean swingIsLegal(Frame frame, Spec spec, IntakeWheel wheel, double depth, double yPose, Push push) {
        double m = DERIVE_MARGIN_IN;
        Sweep.Depth chassis = PressRules.chassisOffPlate(frame.chassisKeepOut, spec.intakeReachIn, m);
        Sweep.Depth stop = PressRules.wheelShortOfStopLine(wheel, frame.stopZone, m);
        Sweep.Depth other = PressRules.wheelOffPlate(wheel.other(), frame.plateKeepOut, m);
        Sweep.Depth inside = PressRules.insideField(frame.field, 0.0, m);
        for (int i = 0; i <= QUICK_POSES; i++) {
            double u = (double) i / QUICK_POSES;
            Pose2 p = new Pose2(depth, yPose + push.slide * u, Math.PI + push.phi * u);
            if (chassis.at(p) > 0.0 || stop.at(p) > 0.0 || other.at(p) > 0.0 || inside.at(p) > 0.0) {
                return false;
            }
        }
        Pose2 start = new Pose2(depth, yPose, Math.PI);
        Pose2 pushed = new Pose2(depth, yPose + push.slide, Math.PI + push.phi);
        DrivePath swing = DrivePath.straight(start, pushed);
        return !Sweep.run(swing, chassis).broken() && !Sweep.run(swing, stop).broken() && !Sweep.run(swing, other).broken()
                && !Sweep.run(swing, inside).broken();
    }

    /** How many more inches of wheel reach make the pick-up work: found by halving, because more reach never makes it harder. */
    private static double missingReach(Spec spec, IntakeWheel wheel, double yPose) {
        double cap = Footprint.frontExtentIn();                  // the chassis front cannot be farther back than the pose point
        if (spec.intakeReachIn >= cap || !works(spec.withIntakeReach(cap), wheel, yPose)) {
            return Double.POSITIVE_INFINITY;
        }
        double bad = spec.intakeReachIn;
        double good = cap;
        for (int i = 0; i < REACH_HALVINGS; i++) {
            double mid = (bad + good) / 2.0;
            if (works(spec.withIntakeReach(mid), wheel, yPose)) {
                good = mid;
            } else {
                bad = mid;
            }
        }
        return good - spec.intakeReachIn;
    }

    private static boolean works(Spec spec, IntakeWheel wheel, double yPose) {
        return findStandoff(new Frame(spec), spec, wheel, yPose, true, false) != null;
    }

    /** The push for one standoff: how far to turn or slide, whether that reaches the ball and how close the wheel gets. */
    static final class Push {
        /** Signed turn in radians (positive = counter-clockwise); 0 for a slide. */
        final double phi;
        /** Signed slide along the wall in inches (wall frame y); 0 for a turn. */
        final double slide;
        final boolean isSlide;
        final boolean reaches;
        final double closest;

        Push(double phi, double slide, boolean isSlide, boolean reaches, double closest) {
            this.phi = phi;
            this.slide = slide;
            this.isSlide = isSlide;
            this.reaches = reaches;
            this.closest = closest;
        }
    }

    /** The push for this standoff: a turn on the spot if the ball is inboard, a sideways slide if it is outboard. */
    static Push pushFor(Spec spec, IntakeWheel wheel, double depth, double yPose) {
        return spec.ballInboard ? turnFor(spec, wheel, depth, yPose) : slideFor(spec, wheel, depth, yPose);
    }

    /**
     * The sideways slide for a pose point {@code depth} from the wall: the wheel moves along the wall toward the ball until its middle is
     * the press offset from the ball's middle. It reaches only if the wheel's middle is within the press offset of the ball's wall distance.
     */
    static Push slideFor(Spec spec, IntakeWheel wheel, double depth, double yPose) {
        double wheelY = yPose - wheel.sign() * BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN;
        double dx = Math.abs(depth - wheelForwardIn() - ballDepthIn());
        double press = spec.pressOffsetIn;
        if (dx > press) {
            return new Push(0.0, -wheelY, true, false, dx);            // the closest a slide gets: the wheel level with the ball
        }
        double endY = Math.copySign(Math.sqrt(press * press - dx * dx), wheelY);
        return new Push(0.0, endY - wheelY, true, true, press);
    }

    /**
     * The turn of the push for a pose point {@code depth} from the wall and {@code yPose} along it. The wheel's middle moves on a circle
     * of radius L (the lever arm) around the pose point. Law of cosines: first turn within the press offset; kappa above 1 = never meets.
     */
    static Push turnFor(Spec spec, IntakeWheel wheel, double depth, double yPose) {
        double a = wheelForwardIn();
        double b = BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN;
        double lever = Math.hypot(a, b);
        double psi = Math.atan2(wheel.sign() * b, a);                 // wheel direction from the pose point (robot frame)
        double vx = ballDepthIn() - depth;
        double vy = -yPose;
        double dv = Math.hypot(vx, vy);
        double press = spec.pressOffsetIn;
        // the turn at which the wheel points straight at the ball (facing the wall is 180 degrees)
        double base = Angles.normalize(Math.atan2(vy, vx) - psi - Math.PI);
        double dir = Math.sin(base) >= 0.0 ? 1.0 : -1.0;               // the way to turn so that the wheel gets closer to the ball
        double beta = Angles.normalize(dir * base);                    // how far along that way the closest approach lies (0 to PI)
        double maxTurn = Math.toRadians(spec.maxTurnDeg);
        double startDistance = Math.sqrt(Math.max(0.0, lever * lever + dv * dv - 2.0 * lever * dv * Math.cos(base)));
        if (startDistance <= press) {
            return new Push(0.0, 0.0, false, true, startDistance);     // the wheel is already within the press offset: no turn needed
        }
        double kappa = (lever * lever + dv * dv - press * press) / (2.0 * lever * dv);
        if (kappa <= 1.0) {
            double first = beta - Math.acos(kappa);
            if (first > 0.0 && first <= maxTurn) {
                return new Push(dir * first, 0.0, false, true, press);
            }
        }
        double u = Math.max(0.0, Math.min(maxTurn, beta));             // the best the turn limit allows
        double distance = Math.sqrt(Math.max(0.0, lever * lever + dv * dv - 2.0 * lever * dv * Math.cos(u - beta)));
        return new Push(dir * u, 0.0, false, false, distance);
    }

    private static String oneDecimal(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }
}
