package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Estimates the time of each route step (a plan, never a promise) from {@link
 * BioBuzzConstants.Auto}.
 */
public final class TimingModel {

    /** All inputs of the model; units are in the constants' names (in, s, deg). */
    public static final class Params {
        public double cruiseInPerSec = BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC;
        public double accelInPerSec2 = BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2;
        public double gentleStopInPerSec2 = BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2;
        public double gentleStartInPerSec2 = BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2;
        public double turnRateDegPerSec = BioBuzzConstants.Auto.TURN_RATE_DEG_PER_SEC;
        public double turnWhileDrivingSec = BioBuzzConstants.Auto.TURN_WHILE_DRIVING_PLAN_SEC;
        public double settleSec = BioBuzzConstants.Auto.SETTLE_SEC;
        public double aimSpinUpSec = BioBuzzConstants.Auto.AIM_SPINUP_SEC;
        public double aimAfterPreSpinSec = BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC;
        public double timePerShotSec = BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;
        public double gateOpenSec = Math.max(0.0, BioBuzzConstants.Gate.OPEN_SEC);
        public double gateStillSec = Math.max(0.0, BioBuzzConstants.Gate.STILL_SEC);
        /**
         * Still time at the end of the aim (the ALIGN settle), 0 if the gate does not count it as
         * still.
         */
        public double alignSettleStillSec = alignSettleStillSecFromConstants();
        /** A still wait at the shooting pose also hides gate opening time. */
        public boolean gateOpensInWait = settledIsStillFromConstants();
        /**
         * A pose aimed worse than this gets a camera turn after the wait, which closes the gate.
         */
        public double aimedWithoutTurnDeg = Math.min(AutoAimSettings.AutoShoot.ALIGN_HEADING_TOL_DEG, AutoAimSettings.AutoShoot.SHOT_HEADING_TOL_DEG);
        /** Shot to landing in the cell; a tip happens when it lands. */
        public double ballFlightSec = BioBuzzConstants.Auto.BALL_FLIGHT_SEC;
        /** Tipping POLLEN landing until the feeder has stopped. */
        public double tipStopLatencySec = BioBuzzConstants.Auto.TIP_STOP_LATENCY_SEC;
        public double collectSpeedFraction = BioBuzzConstants.Shovel.COLLECT_DRIVE_POWER;
        public double collectInSpeedFraction = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_POWER;
        public double collectSeatSec = BioBuzzConstants.Shovel.COLLECT_SEAT_PLAN_SEC;
        public double shovelExtendSec = BioBuzzConstants.Shovel.extendSec();
        public double collectSec = BioBuzzConstants.Shovel.COLLECT_SEC;
        /** FLOWER collect: shovel jog at the back wall; the wait lasts at least this long. */
        public double collectJogSec = FlowerCollect.jogSec(BioBuzzConstants.Shovel.jogCount(),
                BioBuzzConstants.Shovel.jogHalfSec());
        public int collectWiggleCount = BioBuzzConstants.Shovel.wiggleCount();
        public double collectWiggleSec = BioBuzzConstants.Shovel.COLLECT_WIGGLE_PLAN_SEC;
        public double collectSideWiggleSec = BioBuzzConstants.Shovel.COLLECT_SIDE_WIGGLE_PLAN_SEC;
        public double collectDriveInExtraSec = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_PLAN_EXTRA_SEC;
        public double intakeSpeedFraction = BioBuzzConstants.Auto.INTAKE_APPROACH_SPEED_FRACTION;
        public double gardenSideSpeedFraction = BioBuzzConstants.Auto.GARDEN_SIDE_SPEED_FRACTION;
        public double gardenSidePlanExtraSec = BioBuzzConstants.Auto.GARDEN_SIDE_PLAN_EXTRA_SEC;
        public double gardenWallPauseSec = BioBuzzConstants.Auto.GARDEN_WALL_PAUSE_SEC;
        /**
         * GARDEN side-wall slide before the drive in: never more than its timeout, 0 with no
         * timeout.
         */
        public double gardenSeatSec = BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC > 0.0
                ? Math.min(BioBuzzConstants.Auto.GARDEN_SEAT_PLAN_SEC, BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC) : 0.0;
        public double tipSettleSec = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
        public double tipCompletePlanSec = BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC;
        public double preTurnMinDeg = AutoPlanning.Run.PRE_TURN_MIN_DEG;
    }

    private static final double TINY = 1e-9;

    /** The ALIGN settle (s) if a settled robot also counts as still for the gate, else 0. */
    static double alignSettleStillSecFromConstants() {
        return settledIsStillFromConstants() ? Math.max(0.0, AutoAimSettings.AutoShoot.ALIGN_SETTLE_SEC) : 0.0;
    }

    /**
     * True if the gate's still limits (capped as BallGate caps them) are at least the ALIGN limits.
     */
    static boolean settledIsStillFromConstants() {
        double stillSpeed = Math.min(BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_SPEED_IN_S);
        double stillTurn = Math.min(BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_OMEGA_DEG_S);
        return stillSpeed >= AutoAimSettings.AutoShoot.ALIGN_SPEED_TOL_IN_S && stillTurn >= AutoAimSettings.AutoShoot.ALIGN_OMEGA_TOL_DEG_S;
    }

    private final Params p;
    /** A leg turning this much (deg) while driving costs the whole {@code turnWhileDrivingSec}. */
    private static final double FULL_TURN_COST_DEG = 60.0;

    public TimingModel() {
        this(new Params());
    }

    public TimingModel(Params params) {
        this.p = params;
    }

    public double settleSec() {
        return p.settleSec;
    }

    /** Rest-to-rest time (s) over {@code distanceIn} at this fraction of the cruise speed. */
    public double translationSeconds(double distanceIn, double speedFraction) {
        if (distanceIn <= TINY) {
            return 0.0;
        }
        double v = p.cruiseInPerSec * speedFraction;
        double a = p.accelInPerSec2;
        double rampDistance = v * v / a;
        if (distanceIn >= rampDistance) {
            return distanceIn / v + v / a;
        }
        return 2.0 * Math.sqrt(distanceIn / a);   // never reaches cruise speed
    }

    /** The speed limits of a leg, as the runner gives them to the robot. */
    public LegMotion motion(DrivePath path, double speedFraction, boolean pollenHeld) {
        double pre = preTurnSeconds(path);
        double turnAlong = path.totalTurnRadians() - (pre > 0.0 ? path.preTurnRadians() : 0.0);
        return LegMotion.of(path, pollenHeld, p.cruiseInPerSec * speedFraction, p.accelInPerSec2, p.gentleStartInPerSec2, p.gentleStopInPerSec2,
                p.turnRateDegPerSec, turnAlong);
    }

    public double turnSeconds(double radians) {
        return Math.abs(radians) / Math.toRadians(p.turnRateDegPerSec);
    }

    /**
     * Time (s) moving along a DRIVE leg (no settle): the turn on the spot first, then the longer of
     * driving and turning.
     */
    public double legTravelSeconds(DrivePath path, double speedFraction, boolean pollenHeld) {
        double pre = preTurnSeconds(path);
        double turnAlong = path.totalTurnRadians() - (pre > 0.0 ? path.preTurnRadians() : 0.0);
        // turning while driving slows the drive (measured on the field)
        double turnCost = p.turnWhileDrivingSec * Math.min(1.0, Math.toDegrees(Math.abs(turnAlong)) / FULL_TURN_COST_DEG);
        return pre + Math.max(motion(path, speedFraction, pollenHeld).seconds(path.length()), turnSeconds(turnAlong)) + turnCost;
    }

    /** Turn on the spot before a leg (s), if it starts more than {@code preTurnMinDeg} off. */
    public double preTurnSeconds(DrivePath path) {
        double turn = path.preTurnRadians();
        return Math.toDegrees(turn) > p.preTurnMinDeg ? turnSeconds(turn) : 0.0;
    }

    public double legSeconds(DrivePath path, double speedFraction) {
        return legSeconds(path, speedFraction, false);
    }

    /** {@link #legTravelSeconds} plus the settle, or 0 if the robot does not move. */
    public double legSeconds(DrivePath path, double speedFraction, boolean pollenHeld) {
        double travel = legTravelSeconds(path, speedFraction, pollenHeld);
        if (travel <= TINY) {
            return 0.0;
        }
        return travel + p.settleSec;
    }

    public double moveSeconds(Pose2 from, Pose2 to) {
        return moveSeconds(from, to, false);
    }

    /** Straight move to an INTAKE, SHOOT or PARK pose (s); 0 if already there. */
    public double moveSeconds(Pose2 from, Pose2 to, boolean pollenHeld) {
        double drive = from.distanceTo(to) <= TINY ? 0.0 : motion(DrivePath.straight(from, to), 1.0, pollenHeld).seconds(from.distanceTo(to));
        double turn = turnSeconds(Angles.error(from.heading, to.heading));
        if (drive <= TINY && turn <= TINY) {
            return 0.0;
        }
        return Math.max(drive, turn) + p.settleSec;
    }

    public double intakeSeconds(Step.Intake step) {
        return step.dwellSec();
    }

    /**
     * GARDEN or floor pick-up (s) after the line-up pose. {@code heldIn}/{@code heldOut}: POLLEN
     * held (gentle).
     */
    public double straightPickupSeconds(StraightPickup pickup, Step.Intake step, boolean heldIn, boolean heldOut) {
        return gardenSeatSeconds(pickup) + legSeconds(pickup.approach, intakeSpeedFraction(pickup), heldIn) + atPickupSeconds(pickup, step, heldIn)
                + legSeconds(pickup.retreatPath, intakeSpeedFraction(pickup), heldOut) + (pickup.sweep ? Math.max(0.0, p.gardenSidePlanExtraSec) : 0.0);
    }

    public double intakeSpeedFraction(StraightPickup pickup) {
        return pickup.sweep ? p.gardenSideSpeedFraction : p.intakeSpeedFraction;
    }

    /** GARDEN slide onto the side wall before the drive in (s). */
    public double gardenSeatSeconds(StraightPickup pickup) {
        return pickup.seats() ? Math.max(0.0, p.gardenSeatSec) : 0.0;
    }

    /**
     * Time (s) between the drive in and the back-out: the dwell, or the GARDEN wiggles and wall
     * stops.
     */
    public double atPickupSeconds(StraightPickup pickup, Step.Intake step, boolean pollenHeld) {
        return pickup.dwells ? intakeSeconds(step) : gardenWiggleSeconds(pickup, pollenHeld) + gardenWallPauseSeconds(pickup);
    }

    /** GARDEN: one stop at the wall before each back-up (s). */
    public double gardenWallPauseSeconds(StraightPickup pickup) {
        return (pickup.wiggles + 1) * Math.max(0.0, p.gardenWallPauseSec);
    }

    /** GARDEN front-back wiggles (s). */
    public double gardenWiggleSeconds(StraightPickup pickup, boolean pollenHeld) {
        if (pickup.wiggles <= 0) {
            return 0.0;
        }
        return pickup.wiggles * (legSeconds(pickup.wiggleOut, intakeSpeedFraction(pickup), pollenHeld)
                + legSeconds(pickup.wiggleIn, intakeSpeedFraction(pickup), pollenHeld));
    }

    /**
     * FLOWER collect (s) from the spot to the clear pose, the side wiggle and any stow included.
     */
    public double collectSeconds(FlowerCollectPlan plan, boolean heldOut) {
        // drive in, wiggles and back-out flow on with no settle (times from field logs)
        double wiggle = plan.wiggleBack == null ? 0.0 : Math.max(1, p.collectWiggleCount) * collectWiggleSeconds(plan, heldOut);
        return p.collectSeatSec + p.shovelExtendSec + legTravelSeconds(plan.driveIn, p.collectInSpeedFraction, false) + p.collectDriveInExtraSec
                + Math.max(p.collectSec, p.collectJogSec) + wiggle + legTravelSeconds(plan.backOut, p.collectSpeedFraction, heldOut)
                + collectSideWiggleSeconds(plan) + (plan.stowFirst ? p.shovelExtendSec : 0.0);
    }

    public double collectSideWiggleSeconds(FlowerCollectPlan plan) {
        return plan.sideWiggleIn > 0.0 ? p.collectSideWiggleSec : 0.0;
    }

    /** One collect wiggle, back and in again (s). */
    public double collectWiggleSeconds(FlowerCollectPlan plan, boolean heldOut) {
        if (plan.wiggleBack == null) {
            return 0.0;
        }
        return Math.max(p.collectWiggleSec, 2.0 * legTravelSeconds(plan.wiggleBack, p.collectSpeedFraction, heldOut));
    }

    public double collectBackOutSeconds(FlowerCollectPlan plan) {
        return legTravelSeconds(plan.backOut, p.collectSpeedFraction, true);
    }

    /** Time (s) a SHORT collect saves (one wiggle, one jog); counted on the fast side. */
    public double collectShortSavingSec(FlowerCollectPlan plan) {
        double wiggles = plan.wiggleBack == null ? 0.0 : (Math.max(1, p.collectWiggleCount) - 1) * collectWiggleSeconds(plan, false);
        double oneJog = Math.min(p.collectJogSec, 2.0 * BioBuzzConstants.Shovel.jogHalfSec());
        return wiggles + Math.max(p.collectSec, p.collectJogSec) - Math.max(p.collectSec, oneJog) + collectSideWiggleSeconds(plan);
    }

    /** Volley time (s) from a stopped flywheel; a timed step is scaled to {@code shots}. */
    public double shootSeconds(Step.Shoot step) {
        return shootSeconds(step, step.count());
    }

    public double shootSeconds(Step.Shoot step, int shots) {
        return shootSeconds(step, shots, 0.0);
    }

    public double shootSeconds(Step.Shoot step, int shots, double preSpunSec) {
        return shootSeconds(step, shots, preSpunSec, 0.0);
    }

    /**
     * Volley time (s) after {@code preSpunSec} of pre-spin and {@code stillWaitSec} standing still
     * at the pose.
     */
    public double shootSeconds(Step.Shoot step, int shots, double preSpunSec, double stillWaitSec) {
        if (step.hasFixedSeconds()) {
            return step.fixedSeconds() * shots / step.count();
        }
        return aimSeconds(preSpunSec) + gateWaitSeconds(preSpunSec, stillWaitSec) + shots * p.timePerShotSec;
    }

    /**
     * Still time (s) before the feeder may run: the ALIGN settle plus spin-up left after the aim.
     */
    public double stillBeforeFeedSeconds(double preSpunSec) {
        double aim = Math.max(0.0, Math.min(p.aimAfterPreSpinSec, p.aimSpinUpSec));
        double settle = Math.min(Math.max(0.0, p.alignSettleStillSec), aim);
        double spinUpLeft = Math.max(0.0, (p.aimSpinUpSec - aim) - Math.max(0.0, preSpunSec));
        return settle + spinUpLeft;
    }

    public double gateWaitSeconds(double preSpunSec) {
        return gateWaitSeconds(preSpunSec, 0.0);
    }

    /**
     * Gate opening time (s) not hidden by still time. Pass 0 for {@code stillWaitSec} if the robot
     * moves or turns after the wait.
     */
    public double gateWaitSeconds(double preSpunSec, double stillWaitSec) {
        double wait = p.gateOpensInWait ? Math.max(0.0, stillWaitSec) : 0.0;
        double hidden = Math.max(0.0, wait + stillBeforeFeedSeconds(preSpunSec) - p.gateStillSec);
        return Math.max(0.0, p.gateOpenSec - hidden);
    }

    /** Aim and spin-up time (s); pre-spin saves at most the spin-up part. */
    public double aimSeconds(double preSpunSec) {
        double aim = Math.max(0.0, Math.min(p.aimAfterPreSpinSec, p.aimSpinUpSec));
        double spinUp = p.aimSpinUpSec - aim;
        return aim + Math.max(0.0, spinUp - Math.max(0.0, preSpunSec));
    }

    public double preSpinSavingSec() {
        return p.aimSpinUpSec - Math.max(0.0, Math.min(p.aimAfterPreSpinSec, p.aimSpinUpSec));
    }

    public double waitSeconds(Step.Wait step) {
        return step.seconds();
    }

    public double waitSeconds(Step.Wait step, double nowSec) {
        return step.secondsFrom(nowSec);
    }

    /**
     * WAIT_FOR_TIP (s): the camera's steady count starts at the tip or the start of the wait,
     * whichever is later.
     */
    public double waitForTipSeconds(double nowSec, double tipSec, double giveUpSec) {
        if (Double.isNaN(tipSec)) {
            return 0.0;
        }
        double endSec = Math.min(giveUpSec, confirmedAtSec(Math.max(nowSec, tipSec)));
        return Math.max(0.0, endSec - nowSec);
    }

    public double confirmedAtSec(double tipSec) {
        return tipSec + p.tipSettleSec;
    }

    /** Route time (s) a tip is planned complete, from when the tipping POLLEN lands. */
    public double tipCompleteAtSec(double landSec) {
        return landSec - p.ballFlightSec + p.tipCompletePlanSec;
    }

    public double tipSettleSec() {
        return p.tipSettleSec;
    }

    /**
     * True if the camera turns the robot at a pose aimed this far off (deg); the gate then closes
     * again.
     */
    public boolean cameraTurnsAt(double aimErrorDeg) {
        return !(Math.abs(aimErrorDeg) <= p.aimedWithoutTurnDeg);
    }

    public double timePerShotSec() {
        return p.timePerShotSec;
    }

    public double ballFlightSec() {
        return p.ballFlightSec;
    }

    public double tipStopLatencySec() {
        return p.tipStopLatencySec;
    }

    public double fullSpeedInPerSec() {
        return p.cruiseInPerSec;
    }

    /** Planned speed (in/s) {@code s} inches along a leg; the diagrams color the line by it. */
    public double speedAt(DrivePath path, double speedFraction, double s) {
        double d = path.length();
        double a = p.accelInPerSec2;
        double up = Math.sqrt(2.0 * a * Math.max(0.0, s));
        double down = Math.sqrt(2.0 * a * Math.max(0.0, d - s));
        return Math.min(p.cruiseInPerSec * speedFraction, Math.min(up, down));
    }
}
