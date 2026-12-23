package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.field.Side;

/** A route played step by step without physics: poses, times, POLLEN, UP cell and score. */
public final class RouteAnalysis {

    /** One step as played. Filled in by {@link RoutePlayer}; read only. */
    public static final class StepInfo {
        public final int index;
        public final Step step;
        public final Pose2 from;
        public Pose2 to;
        /** The DRIVE leg's path, else null. */
        public DrivePath path;
        /** The straight move to an INTAKE (line-up), SHOOT or PARK pose; null if already there. */
        public DrivePath approach;
        public final double startSec;
        public double durationSec;
        public final int pollenBefore;
        public int pollenAfter;
        public final Side upSideBefore;
        public Side upSideAfter;

        /** SHOOT: the cell side fired at. Else null. */
        public Side targetSide;
        /** SHOOT: the targeted cell was UP when the first POLLEN left. */
        public boolean targetWasUp;
        /** SHOOT: the shooting pose used. Else null. */
        public Pose2 shootPose;
        /**
         * SHOOT: the step leaves the pose to the solver, so {@link #shootPose} is the nominal one.
         */
        public boolean shootPoseIsNominal;
        /** SHOOT: this volley tipped the HIVE. */
        public boolean tipped;
        /** SHOOT: POLLEN in the targeted cell after this volley (0 right after a tip). */
        public int pollenInCellAfter;
        /** SHOOT: route time (s) the first POLLEN leaves; else NaN. */
        public double launchSec = Double.NaN;
        /** Tipping volley: time (s) the tipping POLLEN lands; else NaN. */
        public double tipSec = Double.NaN;
        /** Tipping volley: POLLEN launched after the tip. */
        public int firedAfterTip;
        /** Tipping volley: POLLEN of this volley the cell needed; else 0. */
        public int tipNeeded;
        /** Tipping volley: POLLEN planned beyond what the cell needed (the SPARE). */
        public int tipSpare;
        /** SHOOT: NECTAR in the targeted cell when the volley starts. */
        public int nectarInCellBefore;
        /** SHOOT: POLLEN of this route already in the targeted cell. */
        public int pollenInCellBefore;
        /** SHOOT: wait (s) for the camera to confirm our earlier tip. */
        public double confirmWaitSec;
        /**
         * SHOOT: the cell is UP only because of a tip, so the camera must confirm it or the volley
         * is skipped.
         */
        public boolean tipDependent;
        /**
         * Left out of this plan (volley with no confirmed tip, FLOWER collect while holding POLLEN,
         * ...).
         */
        public boolean skipped;
        /** WAIT_FOR_TIP: time (s) of the partner's assumed tip; NaN if none. */
        public double tipWaitSec = Double.NaN;

        /** INTAKE: "FLOWER n", "own GARDEN", "other GARDEN" or "FLOOR"; null if nothing matched. */
        public String sourceName;
        /** INTAKE: POLLEN left in the source before this step (-1: none or floor). */
        public int sourceRemainingBefore = -1;
        /** INTAKE: the source is the other alliance's (G402). */
        public boolean sourceOffLimits;
        /** FLOWER INTAKE: the shovel collect; else null. */
        public FlowerCollectPlan collect;
        /** INTAKE: pick-up time (s) without the move to the line-up pose; else 0. */
        public double pickupSec;
        /** GARDEN or floor INTAKE: the straight pick-up; else null. */
        public StraightPickup straightPickup;
        /** SHOOT: time (s) the flywheel already spun before the step started. */
        public double preSpunSec;
        /**
         * SHOOT: time (s) the robot stood still at the pose with the flywheel on before aiming (the
         * gate may open then).
         */
        public double stillWaitSec;
        /**
         * SHOOT: the camera turns the robot before shooting, so the gate stays closed in the wait
         * before.
         */
        public boolean cameraTurnsAfterWait;

        /** A step that changes nothing yet; {@link RoutePlayer} fills it in. */
        StepInfo(int index, Step step, Pose2 pose, double startSec, int pollen, Side upSide) {
            this.index = index;
            this.step = step;
            this.from = pose;
            this.to = pose;
            this.startSec = startSec;
            this.pollenBefore = pollen;
            this.pollenAfter = pollen;
            this.upSideBefore = upSide;
            this.upSideAfter = upSide;
        }

        /** FLOWER step in plain words; empty for any other step. */
        public String pickupText() {
            if (collect == null || skipped) {
                return "";
            }
            return "FLOWER collect: " + (pollenAfter - pollenBefore) + " POLLEN in about " + one(pickupSec) + " s with the shovel";
        }

        public double endSec() {
            return startSec + durationSec;
        }
    }

    /** One HIVE tip during the route. */
    public static final class TipEvent {
        /** Route time (s). */
        public final double timeSec;
        /** The cell that tips down; its POLLEN spill on its side (G409). */
        public final Side releasingSide;
        /** The cell that is UP from now on. */
        public final Side newUpSide;
        /** The partner's assumed tip, not a volley of this route. */
        public final boolean byPartner;
        /** The SHOOT step that tipped the HIVE; -1 for the partner. */
        public final int stepIndex;

        TipEvent(double timeSec, Side releasingSide, Side newUpSide, boolean byPartner, int stepIndex) {
            this.timeSec = timeSec;
            this.releasingSide = releasingSide;
            this.newUpSide = newUpSide;
            this.byPartner = byPartner;
            this.stepIndex = stepIndex;
        }
    }

    private final AutoRoute route;
    private final AllianceField field;
    private final TimingModel timing;
    private final List<StepInfo> infos;
    private final double totalSeconds;
    private final int pollenGained;
    private final int pollenShot;
    private final int tips;
    private final List<TipEvent> tipEvents;
    private final boolean partnerTipVoided;
    private final double partnerTipSec;
    private final boolean leave;
    private final boolean park;
    private final double parkOverlapIn;
    private final double endWallGapIn;
    private final String endNearestWall;
    /** The "tip never confirmed" plan, built on first use. */
    private RouteAnalysis giveUp;
    private boolean giveUpBuilt;
    /** The "tip came late" plan, built on first use. */
    private RouteAnalysis late;
    private boolean lateBuilt;
    private boolean isLatePlan;
    /** True for a late or give-up plan (branches have no branches). */
    private boolean isBranch;
    /** Cached {@link #giveUpBranchLatestSec} (s). */
    private double giveUpBranchLatest = Double.NaN;

    RouteAnalysis(AutoRoute route, AllianceField field, TimingModel timing, List<StepInfo> infos, double totalSeconds,
                          int pollenGained, int pollenShot, int tips, RoutePlayer.Hive hive, double partnerTipSec) {
        this.route = route;
        this.partnerTipSec = partnerTipSec;
        this.field = field;
        this.timing = timing;
        this.infos = Collections.unmodifiableList(infos);
        this.totalSeconds = totalSeconds;
        this.pollenGained = pollenGained;
        this.pollenShot = pollenShot;
        this.tips = tips;
        this.tipEvents = Collections.unmodifiableList(new ArrayList<TipEvent>(hive.events));
        this.partnerTipVoided = hive.partnerVoided;

        Pose2 end = infos.get(infos.size() - 1).to;
        Footprint fp = Footprint.of(end);
        Rect b = fp.bounds();
        double m = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN;
        double s = field.fieldRect().maxX;
        this.leave = b.minX >= m && b.minY >= m && b.maxX <= s - m && b.maxY <= s - m;
        // gaps to the red, blue, audience and rear walls
        double[] gaps = {b.minX, s - b.maxX, b.minY, s - b.maxY};
        String[] walls = {"red wall (x = 0)", "blue wall (x = " + one(s) + ")", "audience wall (y = 0)", "rear wall (y = " + one(s) + ")"};
        int nearest = 0;
        for (int i = 1; i < gaps.length; i++) {
            nearest = gaps[i] < gaps[nearest] ? i : nearest;
        }
        this.endWallGapIn = gaps[nearest];
        this.endNearestWall = walls[nearest];
        Rect clipped = fp.clippedBounds(field.ownLoadingZone());
        this.park = clipped != null;
        this.parkOverlapIn = clipped == null ? 0.0 : Math.min(clipped.maxX - clipped.minX, clipped.maxY - clipped.minY);
    }

    public static RouteAnalysis of(AutoRoute route) {
        return of(route, new FieldModel(), new TimingModel());
    }

    public static RouteAnalysis of(AutoRoute route, FieldModel model, TimingModel timing) {
        return RoutePlayer.play(route, model, timing, route.partnerTipSec(), noTipStepsLeftOut(route), null, false);
    }

    /** The route with the partner's tip at {@code partnerTipSec} (s) instead; NaN = nobody tips. */
    public static RouteAnalysis ofWithPartnerTipAt(AutoRoute route, double partnerTipSec) {
        return RoutePlayer.play(route, new FieldModel(), new TimingModel(), partnerTipSec, noTipStepsLeftOut(route), null, false);
    }

    /** The full plan leaves out the "no tip seen" steps; null if there are none. */
    private static boolean[] noTipStepsLeftOut(AutoRoute route) {
        if (!route.hasGiveUpOnlySteps()) {
            return null;
        }
        boolean[] skip = new boolean[route.size()];
        for (int i = 0; i < skip.length; i++) {
            skip[i] = route.giveUpOnly(i);
        }
        return skip;
    }

    /**
     * The SHOOT step whose flywheel speed the runner sets while step {@code i} runs, or -1: a
     * WAIT_FOR_TIP, or the DRIVE before it, right before the volley. The feeder stays off.
     */
    public int preSpinVolleyIndex(int i) {
        if (i < 0 || i >= infos.size()) {
            return -1;
        }
        Step s = infos.get(i).step;
        if (!(s instanceof Step.Drive) && !(s instanceof Step.WaitForTip)) {
            return -1;
        }
        int j = i + 1;
        double waits = 0.0;
        while (j < infos.size() && infos.get(j).step instanceof Step.WaitForTip) {
            waits += infos.get(j).durationSec;
            j++;
        }
        if (s instanceof Step.Drive && !RoutePlayer.drivePreSpun(j == i + 1, waits, timing)) {
            return -1;
        }
        if (j >= infos.size()) {
            return -1;
        }
        StepInfo next = infos.get(j);
        // a volley with its own move is not pre-spun: the robot is not at the pose yet
        return next.step instanceof Step.Shoot && next.approach == null && !next.skipped ? j : -1;
    }

    // ---- where is the robot at a given time? ----

    private static final double TINY = 1e-9;

    /**
     * Poses of one step between two route times (inclusive); empty if the step is not running then.
     */
    public List<Pose2> posesDuring(StepInfo info, double fromSec, double toSec) {
        List<Pose2> out = new ArrayList<Pose2>();
        double a = Math.max(fromSec, info.startSec);
        double b = Math.min(toSec, info.endSec());
        if (a > b + TINY) {
            return out;
        }
        DrivePath leg = info.path != null ? info.path : info.approach;
        if (leg == null) {
            addPickupPoses(info, out);
            out.add(info.to);
            return out;
        }
        double speed = info.step instanceof Step.Drive ? ((Step.Drive) info.step).speedFraction() : 1.0;
        boolean heldOn = info.pollenBefore > 0;
        double travel = timing.legTravelSeconds(leg, speed, heldOn);
        // a turn on the spot first keeps the robot at the start point
        double pre = timing.preTurnSeconds(leg);
        double tauA = a - info.startSec;
        double tauB = b - info.startSec;
        if (tauA <= pre + TINY) {
            out.add(info.from);
            out.addAll(leg.turnInPlaceSamples(Math.toRadians(AutoPlanning.Checker.TURN_SAMPLE_STEP_DEG)));
        }
        if (tauA < travel && tauB > pre - TINY) {
            double arcA = arcAfter(leg, speed, heldOn, travel - pre, tauA - pre);
            double arcB = arcAfter(leg, speed, heldOn, travel - pre, Math.min(tauB, travel) - pre);
            for (double s = arcA; s < arcB; s += AutoPlanning.Checker.PATH_SAMPLE_STEP_IN) {
                out.add(leg.poseAt(s));
            }
            out.add(leg.poseAt(arcB));
        }
        if (tauB >= travel - TINY) {
            addPickupPoses(info, out);
            out.add(info.to);
        }
        return out;
    }

    /** Every pose of the straight drive in and back-out (errs on the safe side). */
    private static void addPickupPoses(StepInfo info, List<Pose2> out) {
        if (info.straightPickup != null) {
            out.addAll(info.straightPickup.approach.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));
            out.addAll(info.straightPickup.retreatPath.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));
        }
        if (info.collect != null) {
            out.addAll(info.collect.driveIn.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));
            out.addAll(info.collect.backOut.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));
        }
    }

    /** Inches reached {@code tau} s into a leg whose movement takes {@code travelSec}. */
    private double arcAfter(DrivePath leg, double speed, boolean pollenHeld, double travelSec, double tau) {
        LegMotion motion = timing.motion(leg, speed, pollenHeld);
        double driveSec = motion.seconds(leg.length());
        if (travelSec <= TINY || driveSec <= TINY) {
            return tau <= TINY ? 0.0 : leg.length();
        }
        // when turning takes longer than driving, the driving is spread over the travel time
        return motion.distanceAfter(leg.length(), tau * driveSec / travelSec);
    }

    // ---- results ----

    public AutoRoute route() {
        return route;
    }

    public AllianceField field() {
        return field;
    }

    public List<StepInfo> steps() {
        return infos;
    }

    public StepInfo step(int index) {
        return infos.get(index);
    }

    /** A "no tip seen" step as the give-up plan plays it; any other step as this plan has it. */
    public StepInfo stepAsPlayed(int index) {
        RouteAnalysis g = !isBranch && route.giveUpOnly(index) ? giveUpPlan() : null;
        return g == null ? infos.get(index) : g.step(index);
    }

    /** The "no tip seen" volley as the give-up plan plays it, or null. */
    public StepInfo noTipVolley() {
        for (StepInfo info : infos) {
            if (info.step instanceof Step.Shoot && route.giveUpOnly(info.index)) {
                return stepAsPlayed(info.index);
            }
        }
        return null;
    }

    public TimingModel timing() {
        return timing;
    }

    public double totalSeconds() {
        return totalSeconds;
    }

    public Pose2 endPose() {
        return infos.get(infos.size() - 1).to;
    }

    public int pollenGained() {
        return pollenGained;
    }

    public int pollenShot() {
        return pollenShot;
    }

    /** POLLEN held after the last step. */
    public int pollenEnd() {
        return infos.get(infos.size() - 1).pollenAfter;
    }

    public int pollenBalance() {
        return pollenGained - pollenShot;
    }

    /** HIVE TIPs caused by this route's own volleys. */
    public int tips() {
        return tips;
    }

    /** Smallest spare of our own tips; -1 if no tip. */
    public int minimumTipSpare() {
        int smallest = -1;
        for (StepInfo info : infos) {
            if (info.tipped && (smallest < 0 || info.tipSpare < smallest)) {
                smallest = info.tipSpare;
            }
        }
        return smallest;
    }

    /** One of our tips has less spare than planned. */
    public boolean tipBelowPlan() {
        for (StepInfo info : infos) {
            if (info.tipped && info.tipSpare < TipModel.planningMargin(info.nectarInCellBefore)) {
                return true;
            }
        }
        return false;
    }

    /** Every tip in time order, the partner's assumed one included. */
    public List<TipEvent> tipEvents() {
        return tipEvents;
    }

    public boolean partnerTipAssumed() {
        return !Double.isNaN(partnerTipSec);
    }

    /** Time (s) of the assumed partner tip; NaN if the route assumes SELF. */
    public double partnerTipSec() {
        return partnerTipSec;
    }

    /** Time (s) the camera must see the tipped cell steady (manual 10.5.1). */
    public double tipSettleSec() {
        return timing.tipSettleSec();
    }

    /** Time (s) the robot is sure of the partner's tip; NaN if the route assumes SELF. */
    public double partnerTipConfirmedSec() {
        return Double.isNaN(partnerTipSec) ? Double.NaN : timing.confirmedAtSec(partnerTipSec);
    }

    /** AUTO limit minus the safety margin (s). */
    public static double timeBudgetSec() {
        return GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;
    }

    /** Volley steps (0-based) that need the camera to confirm a tip. */
    public List<Integer> tipDependentSteps() {
        List<Integer> out = new ArrayList<Integer>();
        for (StepInfo info : infos) {
            if (info.step instanceof Step.Shoot && info.tipDependent) {
                out.add(info.index);
            }
        }
        return out;
    }

    public boolean dependsOnTipConfirmation() {
        return !tipDependentSteps().isEmpty();
    }

    /** WAIT_FOR_TIP: time (s) the robot stops waiting; NaN otherwise. */
    public double effectiveGiveUpSec(StepInfo wait) {
        if (!(wait.step instanceof Step.WaitForTip)) {
            return Double.NaN;
        }
        double giveUp = Math.min(((Step.WaitForTip) wait.step).giveUpSec(), giveUpBranchLatestSec(wait));
        RouteAnalysis l = hasLateBranch(wait) ? latePlan() : null;
        if (l != null) {
            // with a late branch the wait may last as long as the shorter late branch still ends in
            // time
            return Math.min(giveUp, l.latestGiveUpSec(l.step(wait.index)));
        }
        return Math.min(giveUp, latestGiveUpSec(wait));
    }

    /**
     * WAIT_FOR_TIP with "no tip seen" steps: latest give-up (s) that lets that branch end in time,
     * else +infinity.
     */
    public double giveUpBranchLatestSec(StepInfo wait) {
        if (!(wait.step instanceof Step.WaitForTip) || isBranch || !route.hasGiveUpOnlySteps()) {
            return Double.POSITIVE_INFINITY;
        }
        if (Double.isNaN(giveUpBranchLatest)) {
            // the steps after the wait do not depend on when it ends, so one play is enough
            double[] waitUntil = new double[infos.size()];
            for (StepInfo info : infos) {
                waitUntil[info.index] = info.step instanceof Step.WaitForTip ? ((Step.WaitForTip) info.step).giveUpSec() : Double.NaN;
            }
            RouteAnalysis draft = RoutePlayer.play(route, field.model(), timing, Double.NaN, giveUpSkip(), waitUntil, true);
            draft.isBranch = true;
            giveUpBranchLatest = draft.latestGiveUpSec(draft.step(wait.index)) - AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC;
        }
        return giveUpBranchLatest;
    }

    /** A WAIT_FOR_TIP with a late branch, in a plan that is not the late plan. */
    private boolean hasLateBranch(StepInfo wait) {
        return !isLatePlan && wait.step instanceof Step.WaitForTip && ((Step.WaitForTip) wait.step).hasLateBranch()
                && route.hasFullPlanOnlySteps();
    }

    /** The switch time (s) of a late branch; NaN otherwise. */
    public double lateAfterSec(StepInfo wait) {
        return hasLateBranch(wait) ? ((Step.WaitForTip) wait.step).lateAfterSec() : Double.NaN;
    }

    /** The first WAIT_FOR_TIP with a late branch, or null. */
    public StepInfo lateBranchWait() {
        for (StepInfo info : infos) {
            if (hasLateBranch(info)) {
                return info;
            }
        }
        return null;
    }

    /**
     * The plan when the tip comes right after the switch time: full-plan-only steps are skipped.
     * Null without a late branch.
     */
    public RouteAnalysis latePlan() {
        if (!lateBuilt) {
            lateBuilt = true;
            StepInfo wait = lateBranchWait();
            if (wait != null) {
                boolean[] skip = new boolean[infos.size()];
                for (StepInfo info : infos) {
                    // the tip came, so the "no tip seen" steps are left out too
                    skip[info.index] = route.fullPlanOnly(info.index) || route.giveUpOnly(info.index);
                }
                late = RoutePlayer.play(route, field.model(), timing, lateAfterSec(wait) - timing.tipSettleSec(), skip, null, true);
                late.isLatePlan = true;
                late.isBranch = true;
            }
        }
        return late;
    }

    public boolean isLatePlan() {
        return isLatePlan;
    }

    /**
     * The plan when the tip is never confirmed: waits run to their give-up and tip-dependent
     * volleys are left out. Null if no volley needs a tip.
     */
    public RouteAnalysis giveUpPlan() {
        if (!giveUpBuilt) {
            giveUpBuilt = true;
            double[] waitUntil = new double[infos.size()];
            boolean any = false;
            for (StepInfo info : infos) {
                any |= info.step instanceof Step.Shoot && info.tipDependent;
                waitUntil[info.index] = partnerTipAssumed() ? effectiveGiveUpSec(info) : Double.NaN;
            }
            giveUp = any ? RoutePlayer.play(route, field.model(), timing, Double.NaN, giveUpSkip(), waitUntil, true) : null;
            if (giveUp != null) {
                giveUp.isBranch = true;
            }
        }
        return giveUp;
    }

    /** Steps the give-up plan leaves out. */
    private boolean[] giveUpSkip() {
        boolean[] skip = new boolean[infos.size()];
        boolean lateBranch = lateBranchWait() != null;
        for (StepInfo info : infos) {
            skip[info.index] = info.step instanceof Step.Shoot && info.tipDependent;
            // a give-up comes after the switch time, so the late branch applies too
            skip[info.index] |= lateBranch && route.fullPlanOnly(info.index);
            skip[info.index] |= route.skippedOnGiveUp(info.index);
        }
        return skip;
    }

    /** WAIT_FOR_TIP: latest time (s) to stop waiting and still finish in time; NaN otherwise. */
    public double latestGiveUpSec(StepInfo wait) {
        if (!(wait.step instanceof Step.WaitForTip)) {
            return Double.NaN;
        }
        return giveUpLimitSec(wait) - (totalSeconds - wait.endSec()) + clockWaitAfter(wait);
    }

    /** Planned WAIT-until time (s) after {@code from}: it soaks up lateness. */
    private double clockWaitAfter(StepInfo from) {
        double sum = 0.0;
        for (StepInfo info : infos) {
            if (info.index > from.index && info.step instanceof Step.Wait && ((Step.Wait) info.step).isUntil()) {
                sum += info.durationSec;
            }
        }
        return sum;
    }

    /** WAIT_FOR_TIP: time (s) the route must be over after a late give-up; NaN otherwise. */
    public double giveUpLimitSec(StepInfo wait) {
        if (!(wait.step instanceof Step.WaitForTip)) {
            return Double.NaN;
        }
        return ((Step.WaitForTip) wait.step).giveUpByAutoEnd() ? GameRules.AUTO_DURATION_SEC : timeBudgetSec();
    }

    /**
     * Latest partner tip (s) with which the route still does all it plans. +infinity: no
     * dependence; NaN: none assumed.
     */
    public double latestPartnerTipSec() {
        if (!partnerTipAssumed()) {
            return Double.NaN;
        }
        TipEvent partner = null;
        for (TipEvent e : tipEvents) {
            if (e.byPartner) {
                partner = e;
            }
        }
        if (partner == null) {
            return Double.POSITIVE_INFINITY;
        }
        StepInfo wait = null;
        StepInfo dependent = null;
        for (StepInfo info : infos) {
            if (wait == null && info.step instanceof Step.WaitForTip) {
                wait = info;
            }
            if (dependent == null && info.step instanceof Step.Shoot && info.targetSide == partner.newUpSide) {
                dependent = info;
            }
        }
        if (wait == null) {
            return dependent == null ? Double.POSITIVE_INFINITY : dependent.launchSec - timing.tipSettleSec();
        }
        double giveUp = ((Step.WaitForTip) wait.step).giveUpSec();
        double latest = Math.min(giveUp, latestGiveUpSec(wait));
        if (hasLateBranch(wait)) {
            // the full plan needs the tip confirmed by the switch time
            latest = Math.min(latest, lateAfterSec(wait));
        }
        return latest - timing.tipSettleSec();
    }

    /** Latest minus assumed partner tip (s). */
    public double partnerTipSlackSec() {
        return latestPartnerTipSec() - partnerTipSec;
    }

    /** The partner's tip never happens because this route tipped first. */
    public boolean partnerTipVoided() {
        return partnerTipVoided;
    }

    public int partnerTips() {
        int n = 0;
        for (TipEvent e : tipEvents) {
            if (e.byPartner) {
                n++;
            }
        }
        return n;
    }

    /** LEAVE: the whole robot ends off every wall (10.5.4, QA21). */
    public boolean leave() {
        return leave;
    }

    /** Gap (in) from the robot to the nearest wall at the end. */
    public double endWallGapIn() {
        return endWallGapIn;
    }

    public String endNearestWall() {
        return endNearestWall;
    }

    /** PARK: the robot ends overlapping the own LOADING ZONE. */
    public boolean park() {
        return park;
    }

    /** Smaller side (in) of the overlap with the zone; 0 if not parked. */
    public double parkOverlapIn() {
        return parkOverlapIn;
    }

    public int leavePoints() {
        return leave ? GameRules.LEAVE_POINTS : 0;
    }

    public int parkPoints() {
        return park ? GameRules.PARK_POINTS : 0;
    }

    public int tipPoints() {
        return tips * GameRules.TIP_POINTS;
    }

    /** Points of the partner's assumed tip; not part of {@link #points()}. */
    public int partnerTipPoints() {
        return partnerTips() * GameRules.TIP_POINTS;
    }

    /** The most AUTO points our robot can claim (a ceiling, partner tip not counted). */
    public int points() {
        return leavePoints() + parkPoints() + tipPoints();
    }

    // ---- expected points: the ceiling weighed by how likely each POLLEN lands ----

    /** Chance this volley tips the HIVE if each POLLEN lands with {@code chanceEachLands}; 0 if no tip. */
    public double tipChance(StepInfo info, double chanceEachLands) {
        if (!info.tipped || !(info.step instanceof Step.Shoot)) {
            return 0.0;
        }
        int fired = info.pollenInCellBefore + ((Step.Shoot) info.step).count();
        return TipModel.chanceAtLeast(fired, info.pollenInCellBefore + info.tipNeeded, chanceEachLands);
    }

    /** Chance of this tip and every earlier tip of ours. */
    public double tipChanceWithEarlierTips(StepInfo info, double chanceEachLands) {
        double chance = 1.0;
        for (StepInfo other : infos) {
            if (other.tipped) {
                chance *= tipChance(other, chanceEachLands);
            }
            if (other == info) {
                return chance;
            }
        }
        return 0.0;
    }

    /** Expected number of our tips. */
    public double expectedTips(double chanceEachLands) {
        double expected = 0.0;
        for (StepInfo info : infos) {
            if (info.tipped) {
                expected += tipChanceWithEarlierTips(info, chanceEachLands);
            }
        }
        return expected;
    }

    /** Expected AUTO points of our own tips (the partner's is not counted). */
    public double expectedTipPoints(double chanceEachLands) {
        return expectedTips(chanceEachLands) * GameRules.TIP_POINTS;
    }

    /** Expected AUTO points: LEAVE and PARK in full, TIPs by chance. */
    public double expectedPoints() {
        return expectedPoints(BioBuzzConstants.Auto.PLAN_SHOT_SUCCESS);
    }

    public double expectedPoints(double chanceEachLands) {
        return leavePoints() + parkPoints() + expectedTipPoints(chanceEachLands);
    }

    public String expectedPointsText() {
        double each = BioBuzzConstants.Auto.PLAN_SHOT_SUCCESS;
        StringBuilder s = new StringBuilder();
        s.append("about ").append(one(expectedPoints(each))).append(" (an estimate, not a promise): LEAVE ").append(leavePoints()).append(" + PARK ")
                .append(parkPoints()).append(" are certain if the route gets there");
        if (tips == 0) {
            s.append("; no volley of this route tips the HIVE by itself (a partner's assumed tip is never counted), so no tip is counted");
        } else {
            s.append(", plus ").append(one(expectedTipPoints(each))).append(" for the HIVE ").append(tips == 1 ? "TIP" : "TIPs").append(": ");
            int n = 0;
            for (StepInfo info : infos) {
                if (!info.tipped) {
                    continue;
                }
                n++;
                int fired = info.pollenInCellBefore + ((Step.Shoot) info.step).count();
                if (n > 1) {
                    s.append("; ");
                }
                s.append(tips == 1 ? "the tip" : "tip " + n).append(" needs ").append(info.pollenInCellBefore + info.tipNeeded).append(" of the ")
                        .append(fired).append(" POLLEN fired at the ").append(n == 1 ? "UP cell" : "cell that came up").append(" to land, which is ")
                        .append(percent(tipChance(info, each)));
                if (n > 1) {
                    s.append(" if the tips before it happened, ").append(percent(tipChanceWithEarlierTips(info, each))).append(" in all");
                }
            }
            s.append("; each tip is worth ").append(GameRules.TIP_POINTS).append(" points");
        }
        s.append(". Each POLLEN is assumed to land with the chance ").append(percent(each))
                .append(" (Auto.PLAN_SHOT_SUCCESS: the team measured 100% in AUTO on 2026-12-15)");
        return s.toString();
    }

    /** Time (s) our last tip is planned complete; NaN if the route tips nothing. */
    public double lastTipCompleteSec() {
        double last = Double.NaN;
        for (TipEvent e : tipEvents) {
            if (!e.byPartner) {
                double done = timing.tipCompleteAtSec(e.timeSec);
                last = Double.isNaN(last) ? done : Math.max(last, done);
            }
        }
        return last;
    }

    /** The same in plain words; a tip complete before TELEOP counts as AUTO (10.5). */
    public String lastTipCompleteText() {
        double done = lastTipCompleteSec();
        if (Double.isNaN(done)) {
            return "";
        }
        double buzzer = GameRules.AUTO_DURATION_SEC;
        double teleop = buzzer + GameRules.TRANSITION_SEC;
        String when = "the last tip of ours is planned complete at " + one(done) + " s (" + one(BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC)
                + " s after its POLLEN leaves the shooter, Auto.TIP_SETTLE_PLAN_SEC)";
        if (done <= buzzer) {
            return when + ", before the " + one(buzzer) + " s buzzer";
        }
        if (done < teleop) {
            return when + ", after the " + one(buzzer) + " s buzzer but before TELEOP starts at " + one(teleop)
                    + " s, so it still counts as AUTO (manual 10.5); FIRST does not write down how a scorer treats a tip that is still swinging at the buzzer";
        }
        return when + ", AFTER TELEOP starts at " + one(teleop) + " s, so it would count as TELEOP, not AUTO";
    }

    private static String one(double value) {
        return String.format(Locale.ROOT, "%.1f", value);
    }

    private static String percent(double chance) {
        return one(chance * 100.0) + " percent";
    }
}
