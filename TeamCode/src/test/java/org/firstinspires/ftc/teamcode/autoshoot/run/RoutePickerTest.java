package org.firstinspires.ftc.teamcode.autoshoot.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.ConstantsCheck;
import org.firstinspires.ftc.teamcode.autoshoot.core.VisionFrame;
import org.firstinspires.ftc.teamcode.autoshoot.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.autoshoot.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.autoshoot.routes.SelfTipRoutes;

/** Tests the Auto Route Picker INIT screen: buttons choose a route and alliance; a choice that cannot run is REFUSED with a reason. */
public class RoutePickerTest {
    private static final VisionFrame.Status OK = VisionFrame.Status.OK;

    private static RoutePicker picker() {
        return new RoutePicker(RouteCatalog.all(), Alliance.RED);
    }

    private static int indexOf(String id) {
        List<AutoRoute> all = RouteCatalog.all();
        for (int i = 0; i < all.size(); i++) {
            if (all.get(i).id().equals(id)) {
                return i;
            }
        }
        throw new AssertionError(id);
    }

    /** Presses next until the picker shows the route {@code id} (at most one lap). */
    private static void goTo(RoutePicker p, String id) {
        for (int i = 0; i < p.routeCount() && !p.choice().route.id().equals(id); i++) {
            press(p, false, true, false, false);
        }
        assertEquals(id, p.choice().route.id());
    }

    /** Presses a button once: down, then up. */
    private static void press(RoutePicker p, boolean previous, boolean next, boolean red, boolean blue) {
        p.buttons(previous, next, red, blue);
        p.buttons(false, false, false, false);
    }

    private static String joined(List<String> lines) {
        StringBuilder sb = new StringBuilder();
        for (String l : lines) {
            sb.append(l).append('\n');
        }
        return sb.toString();
    }

    @Test
    public void theButtonsGoThroughTheListOfRoutesAndWrapRoundAndChooseTheAlliance() {
        RoutePicker p = picker();
        int start = p.routeIndex();
        assertEquals(Alliance.RED, p.alliance());
        press(p, false, true, false, false);
        assertEquals(start + 1, p.routeIndex());
        press(p, true, false, false, false);
        assertEquals(start, p.routeIndex());
        // Up from the first route wraps to the last; down from the last wraps to the first.
        while (p.routeIndex() != 0) {
            press(p, true, false, false, false);
        }
        press(p, true, false, false, false);
        assertEquals("up from the first route wraps to the last", p.routeCount() - 1, p.routeIndex());
        press(p, false, true, false, false);
        assertEquals("down from the last wraps to the first", 0, p.routeIndex());
        press(p, false, false, false, true);
        assertEquals(Alliance.BLUE, p.alliance());
        press(p, false, false, true, false);
        assertEquals(Alliance.RED, p.alliance());
    }

    @Test
    public void aButtonThatIsHeldCountsOnceNotOnEveryLoop() {
        RoutePicker p = picker();
        int start = p.routeIndex();
        for (int loop = 0; loop < 20; loop++) {
            p.buttons(false, true, false, false);
        }
        assertEquals(start + 1, p.routeIndex());
        p.buttons(false, false, false, false);
        p.buttons(false, true, false, false);
        assertEquals(start + 2, p.routeIndex());
    }

    @Test
    public void theBlueChoiceIsTheHalfTurnOfTheRedRoute() {
        RoutePicker p = picker();
        press(p, false, false, false, true);
        AutoRoute blue = p.choice().route;
        assertEquals(Alliance.BLUE, blue.alliance());
        assertEquals(RouteCatalog.all().get(p.routeIndex()).forAlliance(Alliance.BLUE).startPose().x, blue.startPose().x, 1e-9);
    }

    @Test
    public void theAnalysisIsWorkedOutOnceAndKept() {
        RoutePicker p = picker();
        assertTrue("the same object every time", p.choice() == p.choice());
        RoutePicker.Choice red = p.choice();
        press(p, false, false, false, true);
        press(p, false, false, true, false);
        assertTrue("back to RED: the kept choice, not a new one", red == p.choice());
    }

    @Test
    public void theScreenShowsTheRouteTheAssumptionTheTimeThePointsThePlacementTheFindingsAndWhatIsStillToMeasure() {
        RoutePicker p = picker();
        while (!p.choice().route.id().equals(RouteCatalog.WALL_SHOOT_PARK)) {
            press(p, false, true, false, false);
        }
        List<String> placeholders = new ConstantsCheck.Report().placeholders;
        placeholders.addAll(Arrays.asList(BioBuzzConstants.PLACEHOLDERS));
        String screen = joined(p.screen(OK, placeholders));
        RoutePicker.Choice c = p.choice();
        assertTrue(screen, screen.contains(BioBuzzConstants.Run.MENU_NEXT_ROUTE_BUTTON.name()));
        assertTrue(screen, screen.contains("ALLIANCE: RED"));
        assertTrue(screen, screen.contains(c.route.title()));
        assertTrue(screen, screen.contains("FIRST TIP: " + c.route.firstTipSummary()));
        assertTrue(screen, screen.contains(String.format(java.util.Locale.ROOT, "%.1f", c.analysis.totalSeconds())));
        assertTrue(screen, screen.contains("OUR POINTS " + c.analysis.points()));
        assertTrue(screen, screen.contains("PLACE THE ROBOT: " + c.placement));
        assertTrue(screen, c.placement.toLowerCase().contains("front") && c.placement.contains("wall"));
        assertTrue(screen, screen.contains("ROUTE CHECK: " + c.errors + " ERROR, " + c.warnings + " WARN"));
        assertTrue(screen, screen.contains("STILL TO MEASURE (" + placeholders.size() + ")"));
        assertTrue("only the first few names are spelled out", screen.contains("more"));
        assertTrue(screen, screen.contains("READY"));
        assertTrue("the verdict is the first line", p.screen(OK, placeholders).get(0).startsWith(">>> READY"));
        // A WARN of the checker is listed with its step.
        assertTrue(screen, c.warnings == 0 || screen.contains("WARN step"));
    }

    @Test
    public void aPartnerRouteSaysWhenTheLatestUsefulPartnerTipIs() {
        RoutePicker p = picker();
        while (!p.choice().route.id().equals("partner_rear_shoot_park")) {
            press(p, false, true, false, false);
        }
        String screen = joined(p.screen(OK, new ArrayList<String>()));
        assertTrue(screen, screen.contains("LATEST PARTNER TIP"));
        assertTrue(screen, screen.contains("partner tips first"));
    }

    @Test
    public void theLongListOfFindingsIsCutAndTheRestIsCounted() {
        RoutePicker p = picker();
        while (!p.choice().route.id().equals(RouteCatalog.RED_B1)) {
            press(p, false, true, false, false);
        }
        RoutePicker.Choice c = p.choice();
        List<String> lines = p.screen(OK, new ArrayList<String>());
        int listed = 0;
        for (String l : lines) {
            if (l.startsWith("  ERROR") || l.startsWith("  WARN")) {
                listed++;
            }
        }
        assertEquals(Math.min(c.issues.size(), BioBuzzConstants.Run.MENU_MAX_ISSUE_LINES), listed);
        boolean seenWarn = false;
        for (String l : lines) {
            if (l.startsWith("  WARN")) {
                seenWarn = true;
            }
            assertFalse("an ERROR after a WARN: " + l, seenWarn && l.startsWith("  ERROR"));
        }
    }

    @Test
    public void aRouteWithAnErrorRefusesToStartAndSaysWhy() {
        RoutePicker p = picker();
        p.buttons(false, false, false, false);
        goTo(p, RouteCatalog.RED_B1);
        assertTrue("the route of the old OpMode has ERRORs", p.choice().errors > 0);
        RoutePicker.Readiness r = p.readiness(OK);
        assertFalse(r.canStart());
        assertNotNull(r.refusal);
        assertTrue(r.refusal, r.refusal.contains("ERROR") && r.refusal.contains("step"));
        String screen = joined(p.screen(OK, new ArrayList<String>()));
        assertTrue(screen, screen.contains("REFUSED"));
        assertTrue("the verdict is the first line", p.screen(OK, new ArrayList<String>()).get(0).startsWith(">>> REFUSED"));
        press(p, false, false, false, true);
        assertFalse(p.readiness(OK).canStart());
    }

    @Test
    public void everyRouteWithoutAnErrorMayStartWithAWorkingCamera() {
        RoutePicker p = picker();
        for (int i = 0; i < p.routeCount(); i++) {
            for (Alliance a : Alliance.values()) {
                press(p, false, false, a == Alliance.RED, a == Alliance.BLUE);
                RoutePicker.Readiness r = p.readiness(OK);
                assertEquals(p.choice().route.id() + "/" + a + ": " + r.refusal, p.choice().errors == 0, r.canStart());
            }
            press(p, false, true, false, false);
        }
    }

    @Test
    public void aRouteThatWaitsForTheTipIsRefusedWhenTheLimelightIsNotWorkingWhateverTheStatus() {
        RoutePicker p = picker();
        while (!p.choice().route.id().equals("partner_rear_shoot_park")) {
            press(p, false, true, false, false);
        }
        assertEquals("the partner route has no ERROR in the catalog", 0, p.choice().errors);
        assertTrue(p.choice().waitsForTip);
        assertTrue(p.readiness(OK).canStart());
        for (VisionFrame.Status status : VisionFrame.Status.values()) {
            if (status == OK) {
                continue;
            }
            RoutePicker.Readiness r = p.readiness(status);
            assertFalse(status + " must refuse", r.canStart());
            assertTrue(status + ": " + r.refusal, r.refusal.toLowerCase().contains("limelight") || r.refusal.toLowerCase().contains("camera"));
            assertTrue("the screen says so too", joined(p.screen(status, new ArrayList<String>())).contains("REFUSED"));
        }
        // Not connected: the words mention the cable and the name in the configuration.
        assertTrue(p.readiness(VisionFrame.Status.NOT_CONNECTED).refusal.contains("cable"));
        press(p, false, false, false, true);
        assertFalse(p.readiness(VisionFrame.Status.NOT_CONNECTED).canStart());
        assertTrue(p.readiness(OK).canStart());
    }

    @Test
    public void aRouteThatNeedsNoCameraIsNotRefusedWithoutIt() {
        RoutePicker p = picker();
        while (!p.choice().route.id().equals(RouteCatalog.WALL_SHOOT_PARK)) {
            press(p, false, true, false, false);
        }
        assertFalse(p.choice().waitsForTip);
        for (VisionFrame.Status status : VisionFrame.Status.values()) {
            assertTrue(status + ": " + p.readiness(status).refusal, p.readiness(status).canStart());
        }
    }

    @Test
    public void aRouteThatHasAnErrorAndNeedsTheCameraGivesBothReasons() {
        // The start is 5 in from the wall, so the front edge (9.77 in) would be through it: an ERROR; and the route waits for the tip.
        RoutePicker p = new RoutePicker(Arrays.asList(AutoRoute.builder("bad_partner").partnerTipsFirst()
                .start(35, 5.0, -90).waitForTip(20.0).shootUp(4).build()), Alliance.RED);
        assertTrue(p.choice().errors > 0);
        RoutePicker.Readiness r = p.readiness(VisionFrame.Status.NOT_CONNECTED);
        assertFalse(r.canStart());
        assertTrue(r.refusal, r.refusal.contains("ERROR") && r.refusal.contains("ALSO") && r.refusal.toLowerCase().contains("limelight"));
        RoutePicker.Readiness withCamera = p.readiness(OK);
        assertFalse(withCamera.canStart());
        assertFalse(withCamera.refusal, withCamera.refusal.contains("ALSO"));
    }

    /** Situation: a tester opens the picker and presses INIT then PLAY. Expected: it opens on a runnable route, the one START_HERE step 60 runs first. */
    @Test
    public void thePickerOpensOnTheFirstRunWhichIsRunnableNotOnARefusedRoute() {
        RoutePicker p = picker();
        assertEquals("step 60: the robot that never moves is the first run", SelfTipRoutes.SHOOT_ONLY, p.choice().route.id());
        assertEquals(indexOf(SelfTipRoutes.SHOOT_ONLY), p.routeIndex());
        assertEquals(0, p.choice().errors);
        assertTrue("it needs no camera", p.readiness(VisionFrame.Status.NOT_CONNECTED).canStart());
        assertTrue(p.screen(OK, new ArrayList<String>()).get(0).startsWith(">>> READY"));
        assertEquals("the first catalog route is still a refused one", RouteCatalog.RED_B1, RouteCatalog.all().get(0).id());
    }

    /** Situation: either alliance at the start. Expected: the same route opens, and it is runnable for both. */
    @Test
    public void theOpeningRouteIsTheSameForBothAlliancesAndRunnableForBoth() {
        RoutePicker red = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        RoutePicker blue = new RoutePicker(RouteCatalog.all(), Alliance.BLUE);
        assertEquals(red.routeIndex(), blue.routeIndex());
        assertEquals(0, blue.choice().errors);
        assertTrue(blue.readiness(OK).canStart());
        press(red, false, false, false, true);
        assertEquals("toggling the alliance keeps the route", blue.routeIndex(), red.routeIndex());
        assertEquals(0, red.choice().errors);
    }

    /** Situation: the buttons from the opening route. Expected: one lap of next reaches every route, and so does one lap of previous. */
    @Test
    public void theButtonsStillReachEveryRouteIncludingTheRefusedOnes() {
        for (int dir = 0; dir < 2; dir++) {
            RoutePicker p = picker();
            java.util.Set<String> seen = new java.util.HashSet<String>();
            for (int i = 0; i < p.routeCount(); i++) {
                seen.add(p.choice().route.id());
                press(p, dir == 0, dir == 1, false, false);
            }
            assertEquals(p.routeCount(), seen.size());
            assertTrue(seen.contains(RouteCatalog.RED_B1));
        }
    }

    /** Situation: the first-run routes are missing. Expected: a runnable route without a camera wait, else any runnable one, else route 1 (all refused). */
    @Test
    public void ifTheFirstRunsAreNotThereItFallsBackToAnyRunnableRouteWithoutACameraWait() {
        List<AutoRoute> all = RouteCatalog.all();
        List<AutoRoute> noFirstRuns = new ArrayList<AutoRoute>();
        for (AutoRoute r : all) {
            if (!Arrays.asList(RoutePicker.FIRST_RUN_IDS).contains(r.id())) {
                noFirstRuns.add(r);
            }
        }
        RoutePicker p = new RoutePicker(noFirstRuns, Alliance.RED);
        // The other Safe routes with a camera wait are skipped; the Safe route that never shoots (self_leave_park) is the first with no camera and no ERROR.
        assertEquals(0, p.choice().errors);
        assertFalse("no camera wait", p.choice().waitsForTip);
        assertEquals(SelfTipRoutes.LEAVE_PARK, p.choice().route.id());
        // Without it too, the first non-Safe route that needs no camera and has no ERROR is taken.
        List<AutoRoute> noSafeNoShoot = new ArrayList<AutoRoute>(noFirstRuns);
        noSafeNoShoot.remove(all.get(indexOf(SelfTipRoutes.LEAVE_PARK)));
        assertEquals(RouteCatalog.WALL_SHOOT_PARK, new RoutePicker(noSafeNoShoot, Alliance.RED).choice().route.id());
        // Only refused routes: opens on route 1 (everything is refused anyway).
        RoutePicker bad = new RoutePicker(Arrays.asList(all.get(indexOf(RouteCatalog.RED_B1)), all.get(indexOf(RouteCatalog.RED_C1))), Alliance.RED);
        assertEquals(0, bad.routeIndex());
        assertFalse(bad.readiness(OK).canStart());
        // A route with no ERROR but a camera wait is the last resort.
        RoutePicker partnerOnly = new RoutePicker(Arrays.asList(all.get(indexOf(RouteCatalog.RED_B1)), all.get(indexOf("partner_rear_shoot_park"))), Alliance.RED);
        assertEquals(1, partnerOnly.routeIndex());
    }

    /** Situation: Pedro or the Pinpoint failed at INIT. Expected: the first line says every route is refused because odometry failed and names the config item. */
    @Test
    public void whenOdometryFailedTheTopLineRefusesEveryRouteAndNamesThePinpoint() {
        RoutePicker p = picker();
        assertTrue(p.readiness(OK).canStart());
        List<String> lines = p.screen(OK, new ArrayList<String>(), "NO DRIVE (Pedro/Pinpoint failed: bus error)");
        String first = lines.get(0);
        assertTrue(first, first.startsWith(">>> REFUSED, WILL NOT START"));
        assertTrue(first, first.contains("EVERY route") && first.contains("odometry failed"));
        assertTrue(first, first.contains("bus error"));
        assertTrue("names the configuration item", first.contains("\"" + BioBuzzConstants.Hardware.PINPOINT + "\""));
        assertTrue(first, first.contains("Robot Configuration") && first.contains("Manual TeleOp"));
        assertFalse("no READY line while odometry is down", joined(lines).contains(">>> READY"));
        assertTrue("the route lines are still shown", joined(lines).contains("ROUTE "));
        // With odometry the screen is the normal one.
        assertTrue(p.screen(OK, new ArrayList<String>(), null).get(0).startsWith(">>> READY"));
        assertEquals(p.screen(OK, new ArrayList<String>()), p.screen(OK, new ArrayList<String>(), null));
    }
}
