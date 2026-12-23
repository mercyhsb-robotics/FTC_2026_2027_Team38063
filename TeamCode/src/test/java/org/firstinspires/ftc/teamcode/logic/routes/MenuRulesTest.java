package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.junit.Test;

/** The menu rules of 2026-12-16 (the user): every route ends in PARK, also when the partner's tip comes late or never. */
public class MenuRulesTest {
    /** The routes allowed to shoot fewer than 4, and how many they shoot. */
    private static int allowedShots(String id) {
        if (id.equals(RouteCatalog.RED_LEAVE_PARK)) {
            return 0;
        }
        if (id.equals(PartnerTeamRoutes.M2)) {
            return PartnerTeamRoutes.M2_VOLLEY;
        }
        return -1;
    }

    /** Every plan of a route: as planned, with the partner's tip never seen (give-up), and the late branch if it has one. */
    private static List<RouteAnalysis> plans(AutoRoute r) {
        List<RouteAnalysis> out = new ArrayList<RouteAnalysis>();
        RouteAnalysis a = r.analyze();
        out.add(a);
        if (a.giveUpPlan() != null) {
            out.add(a.giveUpPlan());
        }
        if (a.latePlan() != null) {
            out.add(a.latePlan());
        }
        return out;
    }

    /** The last step is PARK and the robot earns PARK and LEAVE. */
    @Test
    public void everyRouteEndsInParkInEveryBranch() {
        for (AutoRoute red : RouteCatalog.all()) {
            for (Alliance al : Alliance.values()) {
                AutoRoute r = red.forAlliance(al);
                assertEquals(r.id() + " " + al + " ends with a PARK step", StepKind.PARK, r.step(r.size() - 1).kind());
                for (RouteAnalysis p : plans(r)) {
                    String what = String.format(Locale.ROOT, "%s %s (%s plan, %.1f s)", r.id(), al,
                            p.isLatePlan() ? "late" : p == plans(r).get(0) ? "full" : "give-up", p.totalSeconds());
                    assertTrue(what + " PARKS", p.park());
                    assertTrue(what + " keeps LEAVE", p.leave());
                    assertTrue(what + " ends inside AUTO", p.totalSeconds() <= GameRules.AUTO_DURATION_SEC);
                }
            }
        }
        assertTrue("route 2 has a late branch", RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK).analyze().latePlan() != null);
    }

    /** Situation: every menu route. Expected: no HIDE and no slide-off route (by id, title, menu name), so every route parks. */
    @Test
    public void thereIsNoHideOrSlideOffRoute() {
        for (AutoRoute r : RouteCatalog.all()) {
            String words = (r.id() + " " + r.title() + " " + RouteMenuNames.of(r)).toLowerCase(Locale.ROOT);
            assertFalse(r.id() + ": " + words, words.contains("hide"));
            assertFalse(r.id() + ": " + words, words.contains("slide off") || words.contains("slide_off") || words.contains("step off"));
        }
    }

    /** 4 or more shots, except red_leave_park (0) and M^2 (2); one leave-and-park route. */
    @Test
    public void everyRouteShootsFourOrMoreExceptTheTwoAllowed() {
        int leaveAndPark = 0;
        for (AutoRoute r : RouteCatalog.all()) {
            int shot = r.analyze().pollenShot();
            int allowed = allowedShots(r.id());
            if (allowed >= 0) {
                assertEquals(r.id(), allowed, shot);
            } else {
                assertTrue(r.id() + " shoots " + shot, shot >= GameRules.PRELOAD_POLLEN);
            }
            leaveAndPark += shot == 0 ? 1 : 0;
        }
        assertEquals("only one leave-and-park fallback", 1, leaveAndPark);
    }

    /** They differ in step kinds, POLLEN sources or end pose (by 0.5 in or more). */
    @Test
    public void noTwoRoutesAreNearDuplicates() {
        List<AutoRoute> all = RouteCatalog.all();
        for (int i = 0; i < all.size(); i++) {
            for (int j = i + 1; j < all.size(); j++) {
                AutoRoute a = all.get(i);
                AutoRoute b = all.get(j);
                boolean sameEnd = a.endPoses().get(a.size() - 1).distanceTo(b.endPoses().get(b.size() - 1)) < 0.5;
                boolean sameKinds = kinds(a).equals(kinds(b));
                assertFalse(a.id() + " and " + b.id() + " have the same steps, POLLEN sources and end",
                        sameKinds && sameEnd && sources(a).equals(sources(b)));
                boolean sameStart = a.startPose().distanceTo(b.startPose()) < 0.5;
                if (RouteSet.of(a) == RouteSet.TEAM_ROUTES || RouteSet.of(b) == RouteSet.TEAM_ROUTES) {
                    continue;
                }
                assertFalse(a.id() + " and " + b.id() + " have the same start, volleys, POLLEN sources and end",
                        sameStart && sameEnd && volleys(a).equals(volleys(b)) && sources(a).equals(sources(b)));
            }
        }
    }

    /** Where each pick-up takes its POLLEN from (GARDEN, FLOWER, ...), in order. */
    private static List<String> sources(AutoRoute r) {
        List<String> out = new ArrayList<String>();
        for (Step s : r.steps()) {
            if (s instanceof Step.Intake) {
                out.add(((Step.Intake) s).source() + sweepMark(s));
            }
        }
        return out;
    }

    private static List<String> kinds(AutoRoute r) {
        List<String> out = new ArrayList<String>();
        for (Step s : r.steps()) {
            out.add(s.kind() + sweepMark(s));
        }
        return out;
    }

    /** " SWEEP" for a GARDEN pick-up swept from the side (StraightPickup.isSweep), else "". */
    private static String sweepMark(Step s) {
        return s instanceof Step.Intake && StraightPickup.isSweep((Step.Intake) s) ? " SWEEP" : "";
    }

    /** The volleys as text: where (to 0.5 in) and how many. */
    private static String volleys(AutoRoute r) {
        StringBuilder b = new StringBuilder();
        for (RouteAnalysis.StepInfo s : r.analyze().steps()) {
            if (s.step instanceof Step.Shoot && !s.skipped) {
                b.append(String.format(Locale.ROOT, "%.0f,%.0f,%d;", s.shootPose.x * 2.0, s.shootPose.y * 2.0, ((Step.Shoot) s.step).count()));
            }
        }
        return b.toString();
    }
}
