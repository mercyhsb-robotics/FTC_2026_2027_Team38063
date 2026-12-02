package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.List;
import java.util.Map;

import com.kinetic.core.Json;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.autoshoot.routes.DrivePath;
import org.firstinspires.ftc.teamcode.autoshoot.routes.FirstTip;
import org.firstinspires.ftc.teamcode.autoshoot.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.autoshoot.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.autoshoot.routes.Step;
import org.firstinspires.ftc.teamcode.autoshoot.routes.StepKind;
import org.firstinspires.ftc.teamcode.autoshoot.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.autoshoot.run.RoutePicker;
import org.firstinspires.ftc.teamcode.autoshoot.run.RouteWorld;

/**
 * Tests {@link AutoPlan}: every catalog route, for both alliances, becomes a well-formed Kinetic route plan (the RoutePlan
 * JSON shape in Kinetic's app/shared/protocol.ts) whose steps line up with the route steps the executor reports.
 */
public class AutoPlanTest {
    private static final double FIELD_IN = 141.348;
    private static final double EDGE_IN = 1.0;

    @SuppressWarnings("unchecked")
    private static List<Map<String, Object>> steps(Map<String, Object> plan) {
        return (List<Map<String, Object>>) plan.get("steps");
    }

    @SuppressWarnings("unchecked")
    private static List<Object> list(Map<String, Object> step, String key) {
        return (List<Object>) step.get(key);
    }

    private static double num(Object o) {
        return ((Number) o).doubleValue();
    }

    private static void assertOnField(String what, double x, double y) {
        assertTrue(what + " x " + x, x >= -EDGE_IN && x <= FIELD_IN + EDGE_IN);
        assertTrue(what + " y " + y, y >= -EDGE_IN && y <= FIELD_IN + EDGE_IN);
    }

    @Test
    public void everyRouteBecomesAWellFormedPlan() {
        List<AutoRoute> routes = RouteCatalog.all();
        RoutePicker picker = new RoutePicker(routes, Alliance.RED);
        for (Alliance alliance : Alliance.values()) {
            picker.setAlliance(alliance);
            for (int r = 0; r < routes.size(); r++) {
                picker.select(r);
                RoutePicker.Choice c = picker.choice();
                RouteAnalysis a = c.analysis;
                AutoPlan p = AutoPlan.of("Auto", a, c.issues, alliance);
                String where = c.route.id() + " " + alliance;
                String json = p.plan.toJson();
                assertFalse(where + ": no NaN or infinity in the JSON", json.contains("NaN") || json.contains("Infinity"));
                Map<String, Object> plan = Json.parseObject(json);
                assertEquals(where, c.route.id(), plan.get("id"));
                assertEquals(where, c.route.title(), plan.get("name"));
                assertEquals(where, alliance.name().toLowerCase(java.util.Locale.ROOT), plan.get("alliance"));
                assertEquals(where, a.totalSeconds(), num(plan.get("totalSec")), 1e-9);
                List<Map<String, Object>> steps = steps(plan);
                assertEquals(where, p.plan.size(), steps.size());
                assertEquals(where + ": first step", "start", steps.get(0).get("kind"));
                assertEquals(where + ": last step", "end", steps.get(steps.size() - 1).get("kind"));
                assertEquals(where, steps.size() - 1, p.endIndex());

                int previous = -1;
                for (RouteAnalysis.StepInfo info : a.steps()) {
                    int main = p.mainIndex(info.index);
                    int approach = p.approachIndex(info.index);
                    assertTrue(where + ": plan steps keep the route order", main > previous);
                    if (approach >= 0) {
                        assertEquals(where + ": the approach comes right before its action", main - 1, approach);
                        assertEquals(where, "drive", steps.get(approach).get("kind"));
                    }
                    previous = main;
                    Map<String, Object> s = steps.get(main);
                    double actionT0 = info.startSec;
                    if (approach >= 0) {
                        // the approach drive takes the first part of the step and the action the rest: no overlap
                        Map<String, Object> ap = steps.get(approach);
                        assertEquals(where + " step " + info.index + " approach start", info.startSec, num(ap.get("t0")), 1e-9);
                        actionT0 = num(ap.get("t1"));
                        assertTrue(where + " step " + info.index + " approach ends inside the step",
                                actionT0 >= info.startSec - 1e-9 && actionT0 <= info.endSec() + 1e-9);
                    }
                    assertEquals(where + " step " + info.index + " start time", actionT0, num(s.get("t0")), 1e-9);
                    assertEquals(where + " step " + info.index + " end time", info.endSec(), num(s.get("t1")), 1e-9);
                    StepKind kind = info.step.kind();
                    String expected = kind == StepKind.START ? "start" : kind == StepKind.DRIVE ? "drive"
                            : kind == StepKind.INTAKE ? "intake" : kind == StepKind.SHOOT ? "score"
                            : kind == StepKind.PARK ? "park" : "wait";
                    assertEquals(where + " step " + info.index, expected, s.get("kind"));
                    boolean error = false;
                    for (org.firstinspires.ftc.teamcode.autoshoot.routes.Issue i : c.issues) {
                        error |= i.isError() && i.stepIndex == info.index;
                    }
                    assertEquals(where + " step " + info.index + " error flag", error, Boolean.TRUE.equals(s.get("error")));
                    if ("drive".equals(expected)) {
                        List<Object> path = list(s, "path");
                        assertTrue(where + ": a path has at least 2 points", path.size() >= 4 && path.size() % 2 == 0);
                        assertTrue(where + ": at most " + AutoPlan.MAX_POINTS + " points", path.size() <= 2 * AutoPlan.MAX_POINTS);
                        for (int k = 0; k < path.size(); k += 2) {
                            assertOnField(where + " path", num(path.get(k)), num(path.get(k + 1)));
                        }
                    } else {
                        List<Object> pose = list(s, "pose");
                        assertEquals(where, 3, pose.size());
                        assertOnField(where + " pose of step " + info.index, num(pose.get(0)), num(pose.get(1)));
                    }
                    if (kind == StepKind.SHOOT) {
                        Step.Shoot sh = (Step.Shoot) info.step;
                        assertEquals(where, sh.count(), num(s.get("count")), 0.0);
                        assertNotNull(where + ": a shot has an aim point", s.get("target"));
                        assertEquals(where + ": nominal flag", info.shootPoseIsNominal, Boolean.TRUE.equals(s.get("nominal")));
                        List<Object> pose = list(s, "pose");
                        assertEquals(where, info.shootPose.x, num(pose.get(0)), 1e-9);
                    }
                    if (kind == StepKind.INTAKE) {
                        Step.Intake in = (Step.Intake) info.step;
                        assertEquals(where, in.expectedCount(), num(s.get("count")), 0.0);
                        List<Object> t = list(s, "target");
                        assertEquals(where, in.target().x, num(t.get(0)), 1e-9);
                        assertEquals(where, in.target().y, num(t.get(1)), 1e-9);
                        if (info.press != null) {
                            assertEquals(where + ": FLOWER stance = where the wiggle starts", info.press.start.x, num(list(s, "pose").get(0)), 1e-9);
                        }
                    }
                }
                List<Object> end = list(steps.get(steps.size() - 1), "pose");
                assertEquals(where, a.endPose().x, num(end.get(0)), 1e-9);
                assertEquals(where, a.endPose().y, num(end.get(1)), 1e-9);
            }
        }
    }

    @Test
    public void progressFollowsTheExecutor() {
        RoutePicker picker = new RoutePicker(RouteCatalog.all(), Alliance.BLUE);
        boolean sawApproach = false;
        for (int r = 0; r < RouteCatalog.all().size(); r++) {
            picker.select(r);
            RoutePicker.Choice c = picker.choice();
            AutoPlan p = AutoPlan.of("Auto", c.analysis, c.issues, Alliance.BLUE);
            assertEquals(-1, p.planIndex(-1, RouteExecutor.Phase.START));
            assertEquals(0, p.planIndex(0, RouteExecutor.Phase.START));
            assertEquals(p.endIndex(), p.planIndex(c.analysis.steps().size(), RouteExecutor.Phase.FINISHED));
            assertEquals(p.endIndex(), p.planIndex(1, RouteExecutor.Phase.FINISHED));
            for (RouteAnalysis.StepInfo info : c.analysis.steps()) {
                int approach = p.approachIndex(info.index);
                assertEquals(p.mainIndex(info.index), p.planIndex(info.index, RouteExecutor.Phase.SHOOTING));
                // a route stopped early (the AUTO clock) stays on the step it stopped in, not the end marker
                assertEquals(p.mainIndex(info.index), p.planIndex(info.index, RouteExecutor.Phase.STOPPED));
                RouteExecutor.Phase moving = info.press != null ? RouteExecutor.Phase.FLOWER_LINE_UP : RouteExecutor.Phase.MOVING;
                StepKind kind = info.step.kind();
                if (approach >= 0 && (kind == StepKind.INTAKE || kind == StepKind.SHOOT)) {
                    // while the robot moves to an intake, FLOWER line-up, or shooting pose, its approach drive is current
                    assertEquals(approach, p.planIndex(info.index, moving));
                } else if (approach < 0) {
                    // no approach drive: the step's own marker stays current while it moves
                    assertEquals(p.mainIndex(info.index), p.planIndex(info.index, moving));
                }
                if (approach >= 0) {
                    sawApproach = true;
                }
            }
        }
        assertTrue("some catalog route has an implicit move (approach) to a shoot, intake, or park pose", sawApproach);
    }

    @Test
    public void progressFollowsASimulatedRun() {
        // Every catalog route the checker accepts, run in the executor's simulated world: the highlighted plan step only moves
        // forward, the approach drive of a real move to a shooting or intake pose is current while the robot drives it, and
        // the end step is current once the route is over.
        List<AutoRoute> routes = RouteCatalog.all();
        RoutePicker picker = new RoutePicker(routes, Alliance.RED);
        int runs = 0;
        for (Alliance alliance : Alliance.values()) {
            picker.setAlliance(alliance);
            for (int r = 0; r < routes.size(); r++) {
                picker.select(r);
                RoutePicker.Choice c = picker.choice();
                if (c.errors > 0) {
                    continue;   // the picker refuses it: it never runs
                }
                String where = c.route.id() + " " + alliance;
                AutoPlan p = AutoPlan.of("Auto", c.analysis, c.issues, alliance);
                RouteWorld w = new RouteWorld(c.analysis);
                w.partnerTipAt = c.route.firstTip() == FirstTip.PARTNER ? c.route.partnerTipSec() : Double.POSITIVE_INFINITY;
                java.util.Set<Integer> seen = new java.util.HashSet<Integer>();
                int last = -1;
                while (w.t < 31.0 && !w.executor.finished()) {
                    w.tick();
                    int index = p.planIndex(w.executor.stepIndex(), w.executor.phase());
                    assertTrue(where + ": progress went back from " + last + " to " + index + " at " + w.t + " s", index >= last);
                    last = index;
                    seen.add(index);
                }
                runs++;
                if (!w.executor.stoppedBy().isEmpty()) {
                    continue;
                }
                assertEquals(where + ": the end step is current once the route is over", p.endIndex(), last);
                for (RouteAnalysis.StepInfo info : c.analysis.steps()) {
                    int approach = p.approachIndex(info.index);
                    StepKind kind = info.step.kind();
                    // a long move (not one the mover finishes in its first tick) to a shooting or intake pose; an AUTO-pose
                    // volley that needs no tip has no move of its own (the shooting controller drives while SHOOTING)
                    boolean solverMoves = kind == StepKind.SHOOT && info.shootPoseIsNominal && !info.tipDependent;
                    if (approach >= 0 && (kind == StepKind.SHOOT || kind == StepKind.INTAKE) && !info.skipped && !solverMoves
                            && info.approach.length() > 6.0) {
                        assertTrue(where + ": the approach drive of step " + info.index + " (" + kind + ") was current",
                                seen.contains(approach));
                    }
                }
            }
        }
        // (the catalog reaches its explicit shooting poses with DRIVE legs, so the check above may never apply: the next test
        // covers a real move to a shooting pose)
        assertTrue("some catalog route ran", runs > 0);
    }

    @Test
    public void approachToAnExplicitShootingPoseIsCurrentWhileTheRobotDrivesIt() {
        // A volley at an explicit pose 20 in from the start: the executor drives there (phase MOVING) before it shoots.
        AutoRoute route = AutoRoute.builder("approach_test").title("Approach test").description("d").startTile("C1")
                .start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(58, 30, -90, 4).build();
        RouteAnalysis a = route.analyze();
        AutoPlan p = AutoPlan.of("Auto", a, null, Alliance.RED);
        int approach = p.approachIndex(1);
        assertTrue("the volley has an approach drive", approach >= 0);
        RouteWorld w = new RouteWorld(a);
        boolean sawApproach = false;
        boolean sawAction = false;
        while (w.t < 12.0 && !w.executor.finished()) {
            w.tick();
            int index = p.planIndex(w.executor.stepIndex(), w.executor.phase());
            if (index == approach) {
                sawApproach = true;
                assertFalse("the approach comes before the volley", sawAction);
            } else if (index == p.mainIndex(1)) {
                sawAction = true;
            }
        }
        assertTrue("the approach drive was current while the robot drove to the shooting pose", sawApproach);
        assertTrue("then the volley was current", sawAction);
    }

    @Test
    public void legSamplingIsBounded() {
        org.firstinspires.ftc.teamcode.autoshoot.core.Pose2 a = new org.firstinspires.ftc.teamcode.autoshoot.core.Pose2(10, 10, 0);
        double[] shortLeg = AutoPlan.sample(DrivePath.straight(a, new org.firstinspires.ftc.teamcode.autoshoot.core.Pose2(10, 10, 1)));
        assertEquals("a turn in place is still 2 points", 4, shortLeg.length);
        double[] leg = AutoPlan.sample(DrivePath.straight(a, new org.firstinspires.ftc.teamcode.autoshoot.core.Pose2(110, 10, 0)));
        assertEquals("100 in every 2 in = 51 points", 102, leg.length);
        assertEquals(110.0, leg[leg.length - 2], 1e-9);
        double[] longLeg = AutoPlan.sample(DrivePath.straight(a, new org.firstinspires.ftc.teamcode.autoshoot.core.Pose2(10, 10 + 1000, 0)));
        assertEquals("capped at " + AutoPlan.MAX_POINTS + " points", 2 * AutoPlan.MAX_POINTS, longLeg.length);
    }
}
