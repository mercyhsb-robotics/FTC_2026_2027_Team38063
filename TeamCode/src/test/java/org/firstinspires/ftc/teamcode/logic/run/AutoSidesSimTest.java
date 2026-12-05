package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FirstTip;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * Every catalog route, both alliances, run by the real {@link RouteExecutor} on the simulated robot, checked on every tick (not only
 * the plan): the WHOLE robot stays {@code SIDE_LINE_MARGIN_IN} on our half (AUTO sides, G402; a start ON the line may only move away
 * from it until its first move is done), also when a volley steps to a spot the
 * planner picks; and a partner-tip route is never in the spill zone of the cell the partner tips while its POLLEN fall
 * ({@code TIP_FALL_WINDOW_SEC} before and after the assumed tip, G409), also with a robot that starts 0.5 s late.
 */
public class AutoSidesSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    /** A start held this long (s): the robot is behind the plan all the way. */
    private static final double LATE_START_SEC = 0.5;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** One run: the problems it saw, one line each (empty = fine). */
    private static List<String> run(AutoRoute r, double startDelaySec) {
        RouteAnalysis plan = r.analyze();
        RouteWorld w = new RouteWorld(plan);
        boolean partner = r.firstTip() == FirstTip.PARTNER;
        double tip = partner ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
        w.partnerTipAt = tip;
        AllianceField f = plan.field();
        Rect partnerZone = f.spillZone(f.alliance(), f.initialUpSide());
        double fall = GameRules.TIP_FALL_WINDOW_SEC;
        double margin = AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
        // a start ON the line (M^2) is legal (G304.A); until its first move is done the robot may only move away from the line
        double startPast = f.bodyPastCenterLine(Footprint.of(r.startPose()));
        boolean startOnLine = startPast > -margin + 1e-9;
        List<String> problems = new ArrayList<String>();
        boolean sideSaid = false;
        boolean spillSaid = false;
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.frozen = w.t < startDelaySec;
            w.tick();
            Footprint fp = Footprint.of(w.pose());
            double past = f.bodyPastCenterLine(fp);     // in past the line (0 or less: short of it)
            boolean leaving = startOnLine && w.executor.stepIndex() <= 1;
            double allowed = leaving ? Math.min(startPast, 0.0) : -margin;      // never closer than the start, never over the line
            if (past > allowed + 1e-9 && !sideSaid) {
                sideSaid = true;
                problems.add(String.format(Locale.ROOT, "%s %s start +%.1f s: outline %.2f in from the center line at %.2f s %s (%s)", r.id(),
                        f.alliance(), startDelaySec, -past, w.t, w.pose(), w.lastOut.status.phase));
            }
            if (partner && !spillSaid && w.t >= tip - fall && w.t <= tip + fall && fp.overlaps(partnerZone)) {
                spillSaid = true;
                problems.add(String.format(Locale.ROOT, "%s %s start +%.1f s: in the partner cell's spill zone while its POLLEN fall, at %.2f s %s",
                        r.id(), f.alliance(), startDelaySec, w.t, w.pose()));
            }
        }
        return problems;
    }

    @Test
    public void everyRouteKeepsTheWholeRobotOnOurHalfAndOutOfFallingPollen() {
        List<String> problems = new ArrayList<String>();
        for (AutoRoute red : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                problems.addAll(run(r, 0.0));
                if (r.firstTip() == FirstTip.PARTNER) {
                    problems.addAll(run(r, LATE_START_SEC));
                }
            }
        }
        assertTrue(problems.toString(), problems.isEmpty());
    }
}
