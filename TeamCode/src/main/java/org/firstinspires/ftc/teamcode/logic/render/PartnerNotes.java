package org.firstinspires.ftc.teamcode.logic.render;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;

/** What the alliance partner is told: the tip-by time, what we do if it is late, and when we give up. */
final class PartnerNotes {
    private final AutoRoute route;
    private final RouteAnalysis analysis;
    /** The same route parking at the other end of the zone (its tip times differ a little), or null. */
    private final RouteAnalysis otherSide;

    PartnerNotes(AutoRoute route, RouteAnalysis analysis) {
        this.route = route;
        this.analysis = analysis;
        this.otherSide = otherSide(route, analysis);
    }

    /** The drive team may pick the other park side with X; null if the route has none. */
    private static RouteAnalysis otherSide(AutoRoute route, RouteAnalysis analysis) {
        ParkSide side = ParkSide.of(route);
        AutoRoute planned = RouteCatalog.menuNumber(route.id()) > 0 ? RouteCatalog.byId(route.id()) : null;
        AutoRoute other = planned == null || side == null ? null : RouteCatalog.withParkSide(planned, side.other());
        return other == null ? null : RouteAnalysis.of(other.forAlliance(route.alliance()), new FieldModel(), analysis.timing());
    }
    /** The full note, "" if the route does not need the partner. */
    String full() {
        if (route.id().equals(PartnerTeamRoutes.M_AND_MS_FIRST)) {
            return mAndMsFirstNote();
        }
        if (!analysis.partnerTipAssumed()) {
            return "";
        }
        double latest = analysis.latestPartnerTipSec();
        StringBuilder sb = new StringBuilder();
        if (Double.isInfinite(latest)) {
            sb.append("Partner tips our HIVE first (usually at ").append(sec(analysis.partnerTipSec())).append(" s); any tip time works.");
        } else {
            // partner times are tip COMPLETE times: the tipping POLLEN leave the shooter about Auto.TIP_SETTLE_PLAN_SEC before
            double by = PartnerTeamRoutes.quotedLatestTip(analysis);
            sb.append("Partner's tip must be COMPLETE by ").append(sec1(by)).append(" s")
                    .append(brackets(analysis.partnerTipSec() < by ? "usually at " + sec1(analysis.partnerTipSec()) + " s" : "", otherSideTip())).append(".");
            double anchor = FlowerRoutes.anchorTipDoneSec();
            if (by < anchor) {
                sb.append(" That is faster than our own anchor tip (complete at ").append(sec1(anchor)).append(" s).");
            }
        }
        sb.append(lateNote(" A tip our camera sees after "));
        RouteAnalysis g = analysis.giveUpPlan();
        double giveUp = giveUpSec(analysis);
        if (g != null && analysis.dependsOnTipConfirmation() && !Double.isNaN(giveUp)) {
            // the give-up time is a little later than the tip-by time: the camera needs a moment to be sure of a tip
            sb.append(" Our robot waits until ").append(sec1(giveUp)).append(" s")
                    .append(brackets(otherSideGiveUp(giveUp), "its camera needs a moment to be sure of the tip"));
            sb.append("; with no tip seen, it skips its shot");
            if (analysis.noTipVolley() != null) {
                // a route with a no-tip volley: what it does instead
                sb.append(noTipSkipWord().isEmpty() ? "" : " and " + noTipSkipWord()).append(", shoots ").append(noTipVolleyCount())
                        .append(" into the cell UP from the start (only if its camera sees it still UP)");
            }
            sb.append(g.park() ? " and still parks." : g.leave() ? " and still drives off its start (LEAVE points)." : ".");
        }
        // the gray dotted box in the pictures (the partner's assumed place)
        if (route.id().equals(PartnerTeamRoutes.M2)) {
            sb.append(" Gray dotted box: TEAM M's spot.");
        } else if (route.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
            sb.append(" Gray dotted box: COASTSIDE CIRCUITS parked.");
        } else if (route.id().equals(PartnerTeamRoutes.M_AND_MS)) {
            sb.append(" Gray dotted box: MERCY MECHS parked.");
        }
        return sb.toString();
    }

    /**
     * The short note, all in tip COMPLETE times: "Tip COMPLETE by 10 s (LEFT park: 10.2 s). Later: no 2nd shot, we park holding 4.
     * No tip seen by 15.8 s: no shot, we still park." The team box is named by {@code DriveTeamBooklet.teamNote}.
     */
    String brief() {
        if (route.id().equals(PartnerTeamRoutes.M_AND_MS_FIRST)) {
            return mAndMsFirstNote();
        }
        if (!analysis.partnerTipAssumed()) {
            return "";
        }
        double latest = analysis.latestPartnerTipSec();
        StringBuilder sb = new StringBuilder();
        if (Double.isInfinite(latest)) {
            sb.append("Partner tips our HIVE first; any time works.");
        } else {
            double by = PartnerTeamRoutes.quotedLatestTip(analysis);
            sb.append("Tip COMPLETE by ").append(sec(by)).append(" s").append(brackets(otherSideTip())).append(".");
        }
        RouteAnalysis late = analysis.latePlan();
        if (analysis.lateBranchWait() != null && late != null) {
            sb.append(lateAtFlower() ? " Later: decided at the FLOWER: 2nd shot if it fits, else we park holding " : " Later: no 2nd shot, we park holding ")
                    .append(GameRules.PRELOAD_POLLEN + late.pollenBalance()).append(".");
        }
        RouteAnalysis g = analysis.giveUpPlan();
        double giveUp = giveUpSec(analysis);
        if (g != null && analysis.dependsOnTipConfirmation() && !Double.isNaN(giveUp)) {
            sb.append(" No tip seen by ").append(sec(giveUp)).append(" s").append(brackets(otherSideGiveUp(giveUp)));
            if (analysis.noTipVolley() != null) {
                // a route with a no-tip volley: what it does instead
                String skips = noTipSkipWord().replace("the ", "");
                sb.append(": no shot").append(skips.isEmpty() ? "" : ", no " + skips).append("; we shoot ").append(noTipVolleyCount())
                        .append(" into the start UP cell (if seen UP)").append(g.park() ? " and park." : ".");
            } else {
                sb.append(": no shot").append(g.park() ? ", we still park." : g.leave() ? ", we still leave." : ".");
            }
        }
        // one time format on paper: "7.0 s" (the other park side's time) prints as "7 s", like the rest
        return sb.toString().replaceAll("(\\d)\\.0 s", "$1 s");
    }

    private int noTipVolleyCount() {
        return ((Step.Shoot) analysis.noTipVolley().step).count();
    }

    /** What the give-up plan leaves out besides the shot: "the GARDEN", "the SIDE FLOWER"; "" if nothing. */
    private String noTipSkipWord() {
        for (RouteAnalysis.StepInfo info : analysis.steps()) {
            if (route.skippedOnGiveUp(info.index) && info.step instanceof Step.Intake) {
                Step.Intake in = (Step.Intake) info.step;
                return in.source() == IntakeSource.GARDEN ? "the GARDEN" : in.source() == IntakeSource.FLOWER ? "the " + RouteMenuNames.flowerWord(in.target()) : "the pick-up";
            }
        }
        return "";
    }

    /** {@code start} + "9.9 s: no 2nd shot, we park holding 4."; "" if the route has no late branch. */
    private String lateNote(String start) {
        RouteAnalysis.StepInfo wait = analysis.lateBranchWait();
        RouteAnalysis late = analysis.latePlan();
        if (wait == null || late == null) {
            return "";
        }
        int held = GameRules.PRELOAD_POLLEN + late.pollenBalance();
        double switchSec = analysis.lateAfterSec(wait);
        RouteAnalysis o = otherSide;
        String other = o == null || o.lateBranchWait() == null ? "" : otherSideText(switchSec, o.lateAfterSec(o.lateBranchWait()));
        return start + sec1(switchSec) + " s" + brackets(other) + (lateAtFlower() ? ": decided at the FLOWER collect: the 2nd shot if it still fits, "
                + "else we park holding " : ": no 2nd shot, we park holding ") + held + ".";
    }

    /** True if the late decision is made at a FLOWER collect after the tip wait, not when the tip is seen. */
    private boolean lateAtFlower() {
        RouteAnalysis.StepInfo wait = analysis.lateBranchWait();
        return wait != null && route.lateDecisionAtFlower(wait.index);
    }

    /** "LEFT park: 12.2 s": the other park side's time if it differs; else "". */
    private String otherSideText(double here, double there) {
        RouteAnalysis o = otherSide;
        if (o == null || Double.isNaN(there) || sec1(here).equals(sec1(there))) {
            return "";
        }
        return ParkSide.of(o.route()).label + " park: " + sec1(there) + " s";
    }

    /** " (a; b)": the parts that are not empty, in one pair of brackets; "" if all are empty. */
    private static String brackets(String... parts) {
        StringBuilder b = new StringBuilder();
        for (String p : parts) {
            if (!p.isEmpty()) {
                b.append(b.length() == 0 ? "" : "; ").append(p);
            }
        }
        return b.length() == 0 ? "" : " (" + b + ")";
    }

    private String otherSideTip() {
        RouteAnalysis o = otherSide;
        return o == null ? "" : otherSideText(PartnerTeamRoutes.quotedLatestTip(analysis), PartnerTeamRoutes.quotedLatestTip(o));
    }

    private String otherSideGiveUp(double giveUp) {
        return otherSide == null || Double.isNaN(giveUpSec(otherSide)) ? "" : otherSideText(giveUp, giveUpSec(otherSide));
    }

    /** When the robot stops waiting for the tip (s), or NaN if it never waits for one. */
    private static double giveUpSec(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step.kind() == StepKind.WAIT_FOR_TIP) {
                return ((Step.WaitForTip) info.step).giveUpSec();
            }
        }
        return Double.NaN;
    }

    /** MERCY MECHS' brief for the second tip. Their robot runs on timers, so fixed clock times. */
    private String mAndMsFirstNote() {
        return "MERCY MECHS shoot the SECOND tip: not into the rear cell before " + sec1(PartnerTeamRoutes.mmfRearVolleyFromSec(analysis))
                + " s (our tip complete at " + sec1(analysis.lastTipCompleteSec()) + " s, plus " + sec1(PartnerTeamRoutes.T18233_SAFETY_MARGIN_SEC)
                + " s); no latest from us (we stay out of the rear part of our half). Gray dotted box: MERCY MECHS parked.";
    }

    private static String sec(double v) {
        return RouteStepList.sec(v);
    }

    private static String sec1(double v) {
        return RouteStepList.sec1(v);
    }
}
