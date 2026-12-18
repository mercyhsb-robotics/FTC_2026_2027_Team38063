package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CountDownLatch;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * ADD 2026-12-18, from the field logs. 12-16 17:22:10: a STOP during the 2.5 s other-park-side build in the first INIT loop hung stop()
 * and restarted the app, so the picker now builds that side on its own thread and the park line never waits for it. 12-18 12:17:50:
 * every INIT opened on RED again, so the last route, alliance and park side are kept ({@link MenuMemory}).
 */
public class RoutePickerWarmUpTest {
    /** Longest an INIT loop's park line may take while the warm-up runs (ms): it must not wait for the build. */
    private static final long NO_WAIT_MS = 200;
    /** Longest the warm-up may take in a test once it is let go (ms). */
    private static final long WARM_UP_MS = 120_000;
    private static final VisionFrame.Status OK = VisionFrame.Status.OK;

    @After
    public void forgetTheMenu() {
        MenuMemory.clear();
    }

    /** The catalog's park sides; the other side waits for {@code gate} on the warm-up thread only (the test thread never waits). */
    private static RoutePicker.ParkSideRoutes heldOnTheWarmUpThread(final CountDownLatch gate) {
        return new RoutePicker.ParkSideRoutes() {
            @Override
            public AutoRoute build(AutoRoute planned, ParkSide side) {
                if (side != ParkSide.of(planned) && Thread.currentThread().getName().equals("RoutePicker warm-up")) {
                    try {
                        gate.await();
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                    }
                }
                return RoutePicker.CATALOG_PARK_SIDES.build(planned, side);
            }
        };
    }

    private static void pressParkSide(RoutePicker p) {
        p.buttons(false, false, false, false, false, false, true);
        p.buttons(false, false, false, false, false, false, false);
    }

    private static int menuIndex(String id) {
        return RouteCatalog.menuNumber(id) - 1;
    }

    /**
     * Situation: the warm-up is held (as the 2.5 s build on the Control Hub), the INIT loop asks for the park line and X is pressed.
     * Expected: the park line comes at once and says "checking...", X changes nothing, the other side is "still checking"; the planned
     * side still runs. Let go: the warm-up ends, and the line, the refusals and the chosen side are the same as a picker that built
     * them in the INIT loop (the old way), for every route.
     */
    @Test
    public void theParkLineNeverWaitsForTheWarmUpAndMatchesTheOldResultsOnceDone() throws Exception {
        CountDownLatch gate = new CountDownLatch(1);
        RoutePicker warm = new RoutePicker(RouteCatalog.all(), Alliance.RED, heldOnTheWarmUpThread(gate));
        warm.warmUpInBackground();
        assertFalse("the warm-up is running", warm.sidesChecked());
        assertEquals(-1, warm.warmUpMs());
        long t0 = System.nanoTime();
        String line = warm.parkLine();
        long tookMs = (System.nanoTime() - t0) / 1_000_000L;
        assertTrue("the park line took " + tookMs + " ms", tookMs < NO_WAIT_MS);
        assertTrue(line, line.endsWith("; LEFT: checking..."));
        assertTrue(line, line.startsWith("Park: RIGHT (HIVE end), planned"));
        pressParkSide(warm);
        assertEquals("X does nothing while it checks", ParkSide.RIGHT, warm.parkSide());
        String why = warm.parkSideRefusal(ParkSide.LEFT);
        assertNotNull(why);
        assertTrue(why, why.startsWith("still checking the LEFT park"));
        assertTrue("the planned side runs meanwhile", warm.readiness(OK).canStart());
        assertTrue(warm.screen(OK).toString(), warm.screen(OK).contains(line));

        gate.countDown();
        assertTrue("the warm-up ends", warm.awaitSidesChecked(WARM_UP_MS));
        assertTrue(warm.warmUpMs() >= 0);
        assertEquals("", warm.warmUpError());

        RoutePicker old = new RoutePicker(RouteCatalog.all(), Alliance.RED);   // builds everything when asked, in this thread
        for (Alliance a : Alliance.values()) {
            for (int i = 0; i < old.routeCount(); i++) {
                warm.select(i);
                old.select(i);
                warm.setAlliance(a);
                old.setAlliance(a);
                String id = old.choice().route.id() + " " + a;
                assertEquals(id, old.parkLine(), warm.parkLine());
                for (ParkSide side : ParkSide.values()) {
                    assertEquals(id + " " + side, old.parkSideRefusal(side), warm.parkSideRefusal(side));
                }
            }
        }
        warm.select(menuIndex(FlowerRoutes.FLOWER_COLLECT_PARK));
        pressParkSide(warm);
        assertEquals("X works once checked", ParkSide.LEFT, warm.parkSide());
        assertEquals(ParkSide.LEFT, ParkSide.of(warm.choice().route.forAlliance(Alliance.RED)));
    }

    /** Situation: a second warm-up call while one runs. Expected: nothing new starts; the first one ends as usual. */
    @Test
    public void aSecondWarmUpCallDoesNothing() throws Exception {
        CountDownLatch gate = new CountDownLatch(1);
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED, heldOnTheWarmUpThread(gate));
        p.warmUpInBackground();
        p.warmUpInBackground();
        assertFalse(p.sidesChecked());
        gate.countDown();
        assertTrue(p.awaitSidesChecked(WARM_UP_MS));
    }

    /**
     * Situation: INIT kept BLUE, a FLOWER route and the LEFT park; STOP; INIT again (a new picker, as AutoRoutePicker builds one per INIT).
     * Expected: the new picker opens on BLUE, that route and LEFT, not on RED (12-18 12:17:50: the robot ran RED on the BLUE start).
     */
    @Test
    public void theNextInitOpensOnTheLastRouteAllianceAndParkSide() {
        RoutePicker first = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        first.select(menuIndex(FlowerRoutes.PARTNER_FLOWER_PARK));
        first.setAlliance(Alliance.BLUE);
        assertTrue(first.setParkSide(ParkSide.LEFT));
        MenuMemory.remember(first);

        RoutePicker next = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        assertTrue(MenuMemory.restoreInto(next));
        assertEquals(Alliance.BLUE, next.alliance());
        assertEquals(FlowerRoutes.PARTNER_FLOWER_PARK, next.choice().route.id());
        assertEquals(ParkSide.LEFT, next.parkSide());
        assertTrue(MenuMemory.describe(), MenuMemory.describe().contains("BLUE") && MenuMemory.describe().contains("LEFT"));
    }

    /** Situation: nothing kept yet (the first INIT after an app start), or a kept route no longer in the list. Expected: the picker is unchanged. */
    @Test
    public void nothingKeptOrAnUnknownRouteLeavesThePickerAsBuilt() {
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        int opened = p.routeIndex();
        assertFalse("nothing kept", MenuMemory.restoreInto(p));
        assertEquals("nothing", MenuMemory.describe());
        assertFalse("not in the catalog", p.restore("NO_SUCH_ROUTE", Alliance.BLUE, ParkSide.LEFT));
        assertEquals(opened, p.routeIndex());
        assertEquals(Alliance.RED, p.alliance());

        List<AutoRoute> one = new ArrayList<AutoRoute>();
        one.add(RouteCatalog.byId(RouteCatalog.RED_LEAVE_PARK));
        RoutePicker full = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        full.select(menuIndex(FlowerRoutes.FLOWER_COLLECT_PARK));
        full.setAlliance(Alliance.BLUE);
        MenuMemory.remember(full);
        RoutePicker small = new RoutePicker(one, Alliance.RED);
        assertFalse("the kept route is not in this list", MenuMemory.restoreInto(small));
        assertEquals(Alliance.RED, small.alliance());
    }

    /** Situation: a team route (fixed park) kept with BLUE. Expected: restored, its park stays fixed. */
    @Test
    public void aTeamRouteIsRestoredWithItsFixedPark() {
        RoutePicker first = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        first.select(menuIndex(PartnerTeamRoutes.M_AND_MS));
        first.setAlliance(Alliance.BLUE);
        MenuMemory.remember(first);
        RoutePicker next = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        assertTrue(MenuMemory.restoreInto(next));
        assertEquals(PartnerTeamRoutes.M_AND_MS, next.choice().route.id());
        assertTrue(next.fixedPark());
        assertEquals(Alliance.BLUE, next.alliance());
    }

    /**
     * Situation: the kept park side is LEFT, but the new INIT's warm-up has not checked LEFT yet.
     * Expected: the picker opens on the planned side (no wait), remembers LEFT meanwhile, and puts LEFT in once the warm-up is done;
     * at PLAY ({@link RoutePicker#finishRestore}) it is put in without waiting for the warm-up.
     */
    @Test
    public void aKeptParkSideWaitsForTheWarmUpOrIsPutInAtPlay() throws Exception {
        RoutePicker first = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        first.select(menuIndex(FlowerRoutes.FLOWER_COLLECT_PARK));
        assertTrue(first.setParkSide(ParkSide.LEFT));
        MenuMemory.remember(first);

        CountDownLatch gate = new CountDownLatch(1);
        RoutePicker next = new RoutePicker(RouteCatalog.all(), Alliance.RED, heldOnTheWarmUpThread(gate));
        next.warmUpInBackground();
        assertTrue(MenuMemory.restoreInto(next));
        assertEquals("planned side until LEFT is checked", ParkSide.RIGHT, next.parkSide());
        MenuMemory.remember(next);
        assertTrue("LEFT is still the one kept", MenuMemory.describe().endsWith("park LEFT"));
        gate.countDown();
        assertTrue(next.awaitSidesChecked(WARM_UP_MS));
        next.buttons(false, false, false, false, false, false, false);   // the next INIT loop
        assertEquals(ParkSide.LEFT, next.parkSide());

        CountDownLatch never = new CountDownLatch(1);
        RoutePicker atPlay = new RoutePicker(RouteCatalog.all(), Alliance.RED, heldOnTheWarmUpThread(never));
        atPlay.warmUpInBackground();
        assertTrue(MenuMemory.restoreInto(atPlay));
        assertEquals(ParkSide.RIGHT, atPlay.parkSide());
        atPlay.finishRestore();
        assertEquals("put in at PLAY", ParkSide.LEFT, atPlay.parkSide());
        never.countDown();
        assertTrue(atPlay.awaitSidesChecked(WARM_UP_MS));
    }
}
