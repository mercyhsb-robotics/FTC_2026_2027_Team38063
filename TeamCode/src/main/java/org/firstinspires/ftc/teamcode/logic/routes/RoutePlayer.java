package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** Plays a route step by step, without physics, into a {@link RouteAnalysis}. */
final class RoutePlayer {
    /** A robot this close (in, rad) to the straight line in of a GARDEN or floor pick-up is on it. */
    private static final double ON_LINE_TOL_IN = 1e-6;
    private static final double ON_LINE_TOL_RAD = 1e-9;

    /** The HIVE while a route is played. */
    static final class Hive {
        Side up;
        /** Only the start UP cell holds NECTAR. */
        int nectar = GameRules.NECTAR_STAGED_IN_UP_CELL;
        int pollen;
        final double partnerSec;
        boolean partnerPending;
        boolean partnerVoided;
        /** Route time (s) when the camera has confirmed OUR latest tip; NaN if we have not tipped. */
        double ownConfirmedSec = Double.NaN;
        final List<RouteAnalysis.TipEvent> events = new ArrayList<RouteAnalysis.TipEvent>();

        private Hive(Side up, double partnerSec) {
            this.up = up;
            this.partnerSec = partnerSec;
            this.partnerPending = !Double.isNaN(partnerSec);
        }

        /** Lets time pass: the partner's tip happens when the clock reaches it. */
        private void advanceTo(double sec) {
            if (partnerPending && sec >= partnerSec - 1e-9) {
                events.add(new RouteAnalysis.TipEvent(partnerSec, up, up.opposite(), true, -1));
                flip();
                partnerPending = false;
                ownConfirmedSec = Double.NaN;      // the partner's tip is confirmed by a WAIT_FOR_TIP, not by us
            }
        }

        /** A tip: the other cell comes up empty. */
        private void flip() {
            up = up.opposite();
            nectar = 0;
            pollen = 0;
        }
    }

    private final AutoRoute route;
    private final AllianceField field;
    private final TimingModel timing;
    private final boolean[] skip;
    private final double[] waitUntil;
    private final boolean branch;
    private final Hive hive;
    private final List<RouteAnalysis.StepInfo> out = new ArrayList<RouteAnalysis.StepInfo>();
    private final int[] flowerLeft = new int[FieldGeometry.FLOWER_CENTERS_IN.length];
    private final int[] gardenLeft = new int[Alliance.values().length];      // indexed by alliance ordinal
    private Pose2 pose;
    private double t = 0.0;
    private int held = GameRules.PRELOAD_POLLEN;
    private int gained = 0;
    private int shot = 0;
    private int tips = 0;

    private RoutePlayer(AutoRoute route, FieldModel model, TimingModel timing, double partnerTipSec, boolean[] skip,
                        double[] waitUntil, boolean branch) {
        this.route = route;
        this.field = new AllianceField(model, route.alliance());
        this.timing = timing;
        this.skip = skip;
        this.waitUntil = waitUntil;
        this.branch = branch;
        this.pose = route.startPose();
        this.hive = new Hive(field.initialUpSide(), partnerTipSec);
        for (int i = 0; i < flowerLeft.length; i++) {
            flowerLeft[i] = GameRules.FLOWER_POLLEN;
        }
        for (int i = 0; i < gardenLeft.length; i++) {
            gardenLeft[i] = GameRules.GARDEN_POLLEN;
        }
    }

    /**
     * Plays the route. {@code skip[i]} (null = none) leaves step i out. A {@code branch} (late or no-tip plan): {@code waitUntil[i]}
     * (route s) ends a WAIT_FOR_TIP, an INTAKE stops at 4 (G407) and a FLOWER collect is skipped while POLLEN are held.
     */
    static RouteAnalysis play(AutoRoute route, FieldModel model, TimingModel timing, double partnerTipSec, boolean[] skip,
                              double[] waitUntil, boolean branch) {
        RoutePlayer p = new RoutePlayer(route, model, timing, partnerTipSec, skip, waitUntil, branch);
        for (int i = 0; i < route.size(); i++) {
            p.playStep(i);
        }
        // a partner tip assumed after the route ended still happens
        p.hive.advanceTo(Double.POSITIVE_INFINITY);
        return new RouteAnalysis(route, p.field, timing, p.out, p.t, p.gained, p.shot, p.tips, p.hive, partnerTipSec);
    }

    private void playStep(int i) {
        hive.advanceTo(t);      // the partner's tip happens on time, whatever the robot does
        Step step = route.step(i);
        RouteAnalysis.StepInfo s = new RouteAnalysis.StepInfo(i, step, pose, t, held, hive.up);
        boolean fullCollect = branch && held > 0 && step instanceof Step.Intake
                && ((Step.Intake) step).source() == IntakeSource.FLOWER;
        if (skip != null && skip[i] || fullCollect) {
            // a volley left out for want of its tip counts as tip-dependent
            s.tipDependent = step instanceof Step.Shoot && !fullCollect && !route.giveUpOnly(i);
            s.skipped = true;
            s.pollenInCellAfter = hive.pollen;
            out.add(s);
            return;
        }

        switch (step.kind()) {
            case START:
                s.to = ((Step.Start) step).pose();
                break;
            case DRIVE:
                drive(s, (Step.Drive) step);
                break;
            case INTAKE:
                intake(s, (Step.Intake) step);
                break;
            case SHOOT:
                shoot(s, (Step.Shoot) step);
                break;
            case WAIT:
                s.durationSec = timing.waitSeconds((Step.Wait) step, t);
                break;
            case WAIT_FOR_TIP:
                waitForTip(s, (Step.WaitForTip) step);
                break;
            case PARK:
                s.to = ((Step.Park) step).pose();
                s.approach = approachOrNull(s.from, s.to);
                s.durationSec = s.approach == null ? 0.0 : timing.moveSeconds(s.from, s.to, held > 0);
                break;
            default:
                throw new IllegalStateException("unhandled step kind " + step.kind());
        }

        hive.advanceTo(t + s.durationSec);
        s.pollenAfter = held;
        s.upSideAfter = hive.up;
        s.pollenInCellAfter = hive.pollen;
        out.add(s);
        t += s.durationSec;
        pose = s.to;
    }

    private void drive(RouteAnalysis.StepInfo s, Step.Drive d) {
        int i = s.index;
        DrivePath path = DrivePath.of(s.from, d);
        s.path = path;
        double duration = timing.legSeconds(path, d.speedFraction(), held > 0);
        // a leg followed by another drive flows into it without the stop and settle (Run.PASS_THROUGH_IN)
        boolean passThrough = AutoPlanning.Run.PASS_THROUGH_IN > 0.0 && i + 1 < route.size() && route.step(i + 1) instanceof Step.Drive
                && (skip == null || !skip[i + 1]) && !timing.motion(path, d.speedFraction(), held > 0).gentleStop
                && Math.abs(DrivePath.of(path.end(), (Step.Drive) route.step(i + 1)).preTurnSignedRadians())
                <= Math.toRadians(AutoPlanning.Run.PRE_TURN_MIN_DEG);   // the runner stops before a leg that turns first
        if (passThrough && duration > 0.0) {
            duration = Math.max(0.0, duration - timing.settleSec());
        }
        s.durationSec = duration;
        s.to = path.end();
    }

    private void intake(RouteAnalysis.StepInfo s, Step.Intake in) {
        boolean flower = in.source() == IntakeSource.FLOWER;
        int flowerIndex = flower ? field.nearestFlower(in.target()) : -1;
        if (flowerIndex >= 0) {
            // move to the spot, shovel out, straight in, wait, straight out (the step ends at the clear pose)
            FlowerCollectPlan collect = FlowerCollectPlan.plan(field, flowerIndex);
            // if the shovel cannot swing in while the next leg starts, it stows standing at the clear pose first
            s.collect = collect.withStowFirst(ShovelClearance.stowFirst(field, flowerIndex,
                    legAfter(route, s.index, skip, collect.clear)));
            s.approach = approachOrNull(s.from, s.collect.spot);
            s.to = s.collect.clear;
        } else if (flower) {
            // no FLOWER near the target: nothing to collect (the validator warns)
            s.to = s.from;
        } else {
            // GARDEN or floor: line up in front, straight in, straight back out. A robot already on that line drives in from where it stands.
            StraightPickup straight = StraightPickup.of(in);
            if (straight.onLine(s.from, ON_LINE_TOL_IN, ON_LINE_TOL_RAD)) {
                straight = straight.startingAt(s.from);
            } else {
                s.approach = approachOrNull(s.from, straight.lineUp);
            }
            s.straightPickup = straight;
            s.to = straight.lineUp;
        }
        // a FLOWER collect takes what the FLOWER still holds, up to 4 (G407)
        int delivers = flower
                ? (flowerIndex >= 0 ? Math.min(flowerLeft[flowerIndex], GameRules.POLLEN_CAPACITY - Math.min(held, GameRules.POLLEN_CAPACITY)) : 0)
                : in.expectedCount();
        if (in.source() == IntakeSource.GARDEN) {
            delivers = Math.min(delivers, BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN);
        }
        // in the give-up plan the robot may hold more than planned: it stops at 4 (G407)
        int taken = !branch ? delivers : Math.min(delivers, Math.max(0, GameRules.POLLEN_CAPACITY - held));
        held += taken;
        gained += taken;
        if (s.straightPickup != null) {
            // POLLEN held before on the drive in, those held after on the back-out
            s.pickupSec = timing.straightPickupSeconds(s.straightPickup, in, s.pollenBefore > 0, held > 0);
            s.durationSec = (s.approach == null ? 0.0 : timing.moveSeconds(s.from, s.straightPickup.lineUp, s.pollenBefore > 0))
                    + s.pickupSec;
        }
        if (s.collect != null) {
            s.pickupSec = timing.collectSeconds(s.collect, held > 0);
            s.durationSec = (s.approach == null ? 0.0 : timing.moveSeconds(s.from, s.collect.spot, s.pollenBefore > 0)) + s.pickupSec;
        }
        switch (in.source()) {
            case FLOWER:
                if (flowerIndex >= 0) {
                    s.sourceName = "FLOWER " + (flowerIndex + 1);
                    s.sourceRemainingBefore = flowerLeft[flowerIndex];
                    s.sourceOffLimits = !field.isOwnFlower(flowerIndex);
                    flowerLeft[flowerIndex] = Math.max(0, flowerLeft[flowerIndex] - taken);
                }
                break;
            case GARDEN: {
                Alliance g = field.nearestGarden(in.target());
                if (g != null) {
                    s.sourceName = g == route.alliance() ? "own GARDEN" : "other GARDEN";
                    s.sourceRemainingBefore = gardenLeft[g.ordinal()];
                    s.sourceOffLimits = g != route.alliance();
                    gardenLeft[g.ordinal()] = Math.max(0, gardenLeft[g.ordinal()] - in.expectedCount());
                }
                break;
            }
            default:
                s.sourceName = "FLOOR";
                s.sourceOffLimits = !field.isOwnSide(in.target().x);
                break;
        }
    }

    private void shoot(RouteAnalysis.StepInfo s, Step.Shoot sh) {
        int i = s.index;
        Side targetSide = sh.target().isUpCell() ? hive.up : sh.target().fixedSideOrNull();
        s.targetSide = targetSide;
        if (sh.isAutoPose()) {
            s.shootPose = field.nominalShootPose(targetSide);
            s.shootPoseIsNominal = true;
        } else {
            s.shootPose = sh.poseOrNull();
        }
        s.to = s.shootPose;
        s.approach = approachOrNull(s.from, s.to);
        double approachSec = s.approach == null ? 0.0 : timing.moveSeconds(s.from, s.to, held > 0);
        // the flywheel spun up during the drive and wait right before, if the robot is already at the shooting pose
        s.preSpunSec = s.approach == null ? preSpunBefore() : 0.0;
        double launchSec = t + approachSec;
        // the partner's tip may happen while the robot drives; the cell must still be UP to launch (G417)
        hive.advanceTo(launchSec);
        // a cell that came up with OUR tip is shot at only after the camera has seen it steady
        double confirmWait = 0.0;
        if (targetSide == hive.up && !Double.isNaN(hive.ownConfirmedSec) && launchSec < hive.ownConfirmedSec) {
            confirmWait = hive.ownConfirmedSec - launchSec;
            launchSec = hive.ownConfirmedSec;
            hive.advanceTo(launchSec);
        }
        // a volley for "no tip seen" waits until the camera sees its cell UP and steady (never a blind shot)
        if (route.giveUpOnly(i)) {
            confirmWait += timing.tipSettleSec();
            launchSec += timing.tipSettleSec();
            hive.advanceTo(launchSec);
        }
        s.launchSec = launchSec;
        s.confirmWaitSec = confirmWait;
        // a camera turn after the wait closes the gate again, so then the still wait does not count
        s.cameraTurnsAfterWait = timing.cameraTurnsAt(Math.toDegrees(RouteShotGeometry.aimError(s.shootPose, field.cell(targetSide))));
        s.stillWaitSec = s.approach == null && preSpunAtPose() && !s.cameraTurnsAfterWait ? waitsBefore() + confirmWait : 0.0;
        double shootSec = timing.shootSeconds(sh, sh.count(), s.preSpunSec, s.stillWaitSec);
        s.targetWasUp = targetSide == hive.up;
        // the camera must confirm when the cell is UP only because of a tip, or the partner's tip is still to come
        s.tipDependent = (s.targetWasUp && !hive.events.isEmpty()) || (hive.partnerPending && targetSide == hive.up.opposite());
        s.nectarInCellBefore = s.targetWasUp ? hive.nectar : 0;
        s.pollenInCellBefore = s.targetWasUp ? hive.pollen : 0;
        int fired = sh.count();
        if (s.targetWasUp) {
            int needed = Math.max(1, TipModel.pollenStillNeeded(hive.nectar, hive.pollen));
            // the tip happens when the needed POLLEN LANDS
            double wouldTipAt = launchSec + timing.shootSeconds(sh, needed, s.preSpunSec, s.stillWaitSec) + timing.ballFlightSec();
            boolean partnerFirst = hive.partnerPending && hive.partnerSec <= wouldTipAt;
            if (sh.count() >= needed && !partnerFirst) {
                s.tipped = true;
                tips++;
                s.tipSec = wouldTipAt;
                s.tipNeeded = needed;
                s.tipSpare = sh.count() - needed;
                if (sh.hasFixedSeconds()) {
                    // a timed volley cannot stop
                    s.firedAfterTip = s.tipSpare;
                } else {
                    // a camera-gated volley stops late, so some spare POLLEN still go into the cell
                    s.firedAfterTip = TipModel.launchedBeforeTheFeederStops(s.tipSpare, timing.timePerShotSec(), timing.ballFlightSec(),
                            timing.tipStopLatencySec());
                    fired = needed + s.firedAfterTip;
                    shootSec = timing.shootSeconds(sh, fired, s.preSpunSec, s.stillWaitSec);
                }
                hive.events.add(new RouteAnalysis.TipEvent(s.tipSec, hive.up, hive.up.opposite(), false, i));
                hive.ownConfirmedSec = s.tipSec + timing.tipSettleSec();
                if (hive.partnerPending) {
                    // we tipped first: the partner's tip no longer comes
                    hive.partnerPending = false;
                    hive.partnerVoided = true;
                }
                hive.flip();
            } else {
                hive.pollen += sh.count();
            }
        }
        s.durationSec = approachSec + confirmWait + shootSec;
        held -= fired;
        shot += fired;
    }

    private void waitForTip(RouteAnalysis.StepInfo s, Step.WaitForTip wait) {
        // no partner tip: no wait. A tip that came before the wait still costs the camera's steady count.
        boolean partnerTipCame = !hive.partnerPending && !hive.partnerVoided && !Double.isNaN(hive.partnerSec);
        s.tipWaitSec = hive.partnerPending || partnerTipCame ? hive.partnerSec : Double.NaN;
        s.durationSec = timing.waitForTipSeconds(t, s.tipWaitSec, wait.giveUpSec());
        if (waitUntil != null && !Double.isNaN(waitUntil[s.index])) {
            // the tip never comes: wait until the deadline
            s.durationSec = Math.max(0.0, waitUntil[s.index] - t);
        }
    }

    /** Pre-spin (s) before a volley that starts now: the WAIT_FOR_TIP steps just played, plus the DRIVE before them if pre-spun. */
    private double preSpunBefore() {
        double waits = 0.0;
        int k = out.size() - 1;
        while (k >= 0 && out.get(k).step instanceof Step.WaitForTip) {
            waits += out.get(k).durationSec;
            k--;
        }
        double sec = waits;
        if (k >= 0 && out.get(k).step instanceof Step.Drive && drivePreSpun(k == out.size() - 1, waits, timing)) {
            sec += out.get(k).durationSec;
        }
        return sec;
    }

    /** Seconds of the WAIT_FOR_TIP steps just played. */
    private double waitsBefore() {
        double waits = 0.0;
        for (int k = out.size() - 1; k >= 0 && out.get(k).step instanceof Step.WaitForTip; k--) {
            waits += out.get(k).durationSec;
        }
        return waits;
    }

    /** True if the step just played pre-spins the flywheel for a volley that needs no move. */
    private boolean preSpunAtPose() {
        if (out.isEmpty()) {
            return false;
        }
        Step last = out.get(out.size() - 1).step;
        return last instanceof Step.WaitForTip || last instanceof Step.Drive;
    }

    /**
     * True if the DRIVE before a volley spins the flywheel up. Not before waits long enough to spin up (s): then POLLEN that roll
     * back while it drives are not launched.
     */
    static boolean drivePreSpun(boolean noWait, double waitsSec, TimingModel timing) {
        return noWait || waitsSec < timing.preSpinSavingSec();
    }

    /** The DRIVE path or PARK move of the first step after {@code i} that is not skipped, from {@code from}; else null. */
    static DrivePath legAfter(AutoRoute route, int i, boolean[] skip, Pose2 from) {
        int j = i + 1;
        while (j < route.size() && skip != null && skip[j]) {
            j++;
        }
        if (j >= route.size()) {
            return null;
        }
        Step next = route.step(j);
        if (next instanceof Step.Drive) {
            return DrivePath.of(from, (Step.Drive) next);
        }
        if (next instanceof Step.Park) {
            return approachOrNull(from, ((Step.Park) next).pose());
        }
        return null;
    }

    private static DrivePath approachOrNull(Pose2 from, Pose2 to) {
        boolean sameSpot = from.distanceTo(to) < 1e-6;
        boolean sameHeading = Math.abs(Angles.error(from.heading, to.heading)) < 1e-9;
        return sameSpot && sameHeading ? null : DrivePath.straight(from, to);
    }
}
