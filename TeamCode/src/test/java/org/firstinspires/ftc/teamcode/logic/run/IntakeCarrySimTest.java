package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Locale;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/**
 * The intake carry (user, 2026-12-18; Shooter.AUTO_INTAKE_CARRY_TO_VOLLEY, Config.intakeCarryToVolley): after a FLOWER collect that took
 * POLLEN, the intake stays on through the drive to the next volley and its aim and spin-up, so the first ball comes sooner. Only after a
 * FLOWER, only while a volley is next; off turns it back to the old behavior (off once clear of the FLOWER).
 */
public class IntakeCarrySimTest {
    private static final String CARRY_ON = "intake stays on to the volley";

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** A finished run, and the seconds the intake ran with the shovel in and the feeder off after the route's last FLOWER collect. */
    private static final class Run {
        RouteWorld w;
        double carriedSec;
    }

    private static Run run(AutoRoute r, boolean carry) {
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.intakeCarryToVolley = carry;
        RouteWorld w = new RouteWorld(r.analyze(), cfg);
        w.realisticDrive = true;
        w.partnerTipAt = r.partnerTipSec();
        int collect = -1;
        for (int i = 0; i < r.size(); i++) {
            if (r.step(i) instanceof Step.Intake && ((Step.Intake) r.step(i)).source() == IntakeSource.FLOWER) {
                collect = i;
            }
        }
        Run out = new Run();
        out.w = w;
        while (w.t < GameRules.AUTO_DURATION_SEC + 1.0 && !w.executor.finished()) {
            w.tick();
            if (collect >= 0 && w.executor.stepIndex() > collect && w.lastOut.intakeOn && !w.lastOut.feederOn && !w.lastOut.shovelOut) {
                out.carriedSec += RouteWorld.DT;
            }
        }
        return out;
    }

    private static boolean said(RouteWorld w, String text) {
        for (RouteExecutor.Event e : w.executor.events()) {
            if (e.text.contains(text)) {
                return true;
            }
        }
        return false;
    }

    /** Situation: the shipped setting. Expected: on (true), so the carry runs unless the team turns it off in Kinetic. */
    @Test
    public void theCarryIsOnByDefault() {
        assertTrue(BioBuzzConstants.Shooter.AUTO_INTAKE_CARRY_TO_VOLLEY);
        assertTrue(RouteExecutor.Config.fromConstants().intakeCarryToVolley);
    }

    /**
     * Situation: route 8 (M&Ms: the partner tips first, we collect the rear FLOWER, then the second volley), both alliances, the partner
     * tipping on time. Expected: with the carry the intake runs from the collect into the volley (and the event says so), every POLLEN
     * still fires and the robot parks; with the carry off it never does (the old behavior).
     */
    @Test
    public void routeEightCarriesTheFlowerPollenIntoTheVolleyOnlyWhenOn() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RouteCatalog.byId(PartnerTeamRoutes.M_AND_MS).forAlliance(a);
            Run carried = run(r, true);
            RouteWorld on = carried.w;
            String what = r.id() + "/" + a;
            assertTrue(what + ": finished", on.executor.finished());
            assertTrue(what + ": said " + CARRY_ON, said(on, CARRY_ON));
            assertTrue(what + ": the intake carried " + carried.carriedSec + " s", carried.carriedSec > 0.5);
            assertEquals(what + ": 8 fired (4 + the FLOWER's 4)", 8, on.shotsFired);
            assertEquals(what + ": no other intake push while full (G407)", 0.0, on.intakeOnWhenFullSec, RouteWorld.DT + 1e-9);
            assertEquals(what + ": it did not run out of time", "", on.executor.stoppedBy());

            Run plain = run(r, false);
            RouteWorld off = plain.w;
            assertTrue(what + " off: finished", off.executor.finished());
            assertFalse(what + " off: no carry", said(off, CARRY_ON));
            assertEquals(what + " off: no carry time", 0.0, plain.carriedSec, 1e-9);
            assertEquals(what + " off: 8 fired", 8, off.shotsFired);
        }
    }

    /**
     * Situation (review 2026-12-18): route 1 RED (its rear bank is a volley the park guard may cut) with the carry on, the robot stuck
     * (cannot move) for 2 to 10 s from 0.3 s after the carry starts at the side-wall FLOWER, so the park guard fires while the carry is
     * still on (on the drive to the rear shot or in the bank volley, which it cuts). Expected: from the guard on, the intake never runs
     * with the shovel in and the feeder off (no volley is next); at least one stuck time has such a guard.
     */
    @Test
    public void theParkGuardTurnsTheCarryOff() {
        AutoRoute r = RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK);
        int cut = 0;
        for (double stuckSec = 2.0; stuckSec <= 10.0 + 1e-9; stuckSec += 1.0) {
            RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
            cfg.intakeCarryToVolley = true;
            cfg.parkGuardOn = true;
            RouteWorld w = new RouteWorld(r.analyze(), cfg);
            w.realisticDrive = true;
            w.partnerTipAt = r.partnerTipSec();
            double carryFrom = Double.NaN;
            double guardAt = Double.NaN;
            double intakeAfterGuardSec = 0.0;
            while (w.t < GameRules.AUTO_DURATION_SEC + 1.0 && !w.executor.finished()) {
                double from = carryFrom + 0.3;
                w.frozen = !Double.isNaN(carryFrom) && w.t + RouteWorld.DT >= from && w.t + RouteWorld.DT < from + stuckSec;
                w.tick();
                for (RouteExecutor.Event e : w.executor.events()) {
                    if (Double.isNaN(carryFrom) && e.text.contains(CARRY_ON)) {
                        carryFrom = e.timeSec;
                    }
                    if (Double.isNaN(guardAt) && e.text.startsWith("park guard: ") && e.text.contains("on to PARK")) {
                        guardAt = e.timeSec;
                    }
                }
                if (!Double.isNaN(guardAt) && w.t > guardAt + RouteWorld.DT && w.lastOut.intakeOn && !w.lastOut.feederOn && !w.lastOut.shovelOut) {
                    intakeAfterGuardSec += RouteWorld.DT;
                }
            }
            if (Double.isNaN(carryFrom) || Double.isNaN(guardAt) || guardAt < carryFrom) {
                continue;       // no carry, or the guard never fired after it started
            }
            cut++;
            String what = String.format(Locale.ROOT, "stuck %.0f s, carry from %.2f s, guard at %.2f s", stuckSec, carryFrom, guardAt);
            assertEquals(what + ": no intake with the shovel in and the feeder off after the guard", 0.0, intakeAfterGuardSec, 1e-9);
        }
        assertTrue("at least one stuck time has the guard cut a running carry", cut > 0);
    }

    /**
     * Situation: a FLOWER collect with no volley after it (route 12, M&Ms FIRST: it holds the FLOWER's 4 for TELEOP) and a GARDEN pick-up
     * (route 2). Expected: no carry in either (FLOWER only, and only while a volley is next).
     */
    @Test
    public void noCarryWithoutAVolleyNextOrAfterTheGarden() {
        for (String id : new String[] {PartnerTeamRoutes.M_AND_MS_FIRST, SelfTipRoutes.GARDEN_BANK_PARK}) {
            Run run = run(RouteCatalog.byId(id), true);
            RouteWorld w = run.w;
            assertTrue(id + ": finished", w.executor.finished());
            assertFalse(id + ": no carry", said(w, CARRY_ON));
            assertEquals(id + ": no carry time", 0.0, w.intakeCarrySec, 1e-9);
            assertEquals(id + ": no intake after the last FLOWER collect", 0.0, run.carriedSec, 1e-9);
        }
    }
}
