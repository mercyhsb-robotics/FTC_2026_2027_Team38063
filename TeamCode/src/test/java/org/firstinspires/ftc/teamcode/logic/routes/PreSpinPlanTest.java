package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * FLYWHEEL PRE-SPIN in the route plan ({@link RouteAnalysis#preSpinVolleyIndex}, {@link RouteAnalysis.StepInfo#preSpunSec}): which
 * steps spin the flywheel for the next volley, and how much time the volley saves.
 */
public class PreSpinPlanTest {
    private static final double EPS = 1e-9;
    private static final double SPIN_UP = BioBuzzConstants.Auto.AIM_SPINUP_SEC;
    private static final double AIM_AFTER = BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC;
    private static final double PER_SHOT = BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;

    private static RouteAnalysis plan(String id) {
        return RouteCatalog.byId(id).analyze();
    }

    private static int first(RouteAnalysis a, Class<? extends Step> kind, int from) {
        for (int i = from; i < a.steps().size(); i++) {
            if (kind.isInstance(a.step(i).step)) {
                return i;
            }
        }
        throw new AssertionError("no " + kind.getSimpleName() + " from step " + from);
    }

    /** Situation: the first volley of a route, fired from the start (no time before it after PLAY). Expected: the full spin-up. */
    @Test
    public void theFirstVolleyFromTheStartCostsTheFullSpinUp() {
        RouteAnalysis a = plan("self_shoot_only");
        RouteAnalysis.StepInfo shoot = a.step(first(a, Step.Shoot.class, 0));
        assertEquals("nothing spun before it", 0.0, shoot.preSpunSec, EPS);
        assertEquals(SPIN_UP + 4 * PER_SHOT, shoot.durationSec, EPS);
        assertEquals("START is never a pre-spin step", -1, a.preSpinVolleyIndex(0));
    }

    /**
     * Situation: a TIP 2 route: drive off the wall, past the FLOWER, back in to the shooting pose, wait for the tip, shoot 4, drive, park.
     * Expected: only the wait pre-spins (user, 2026-12-05: spinning up while the robot backs in threw POLLEN into the flywheel); the
     * wait is long enough to spin up, so the drive before it does not; the volley costs only the aim time plus the shots.
     */
    @Test
    public void onATip2RouteOnlyTheWaitPreSpins() {
        RouteAnalysis a = plan("partner_a6_shoot_park");
        int wait = first(a, Step.WaitForTip.class, 0);
        int shoot = first(a, Step.Shoot.class, 0);
        assertEquals("the wait is right before the volley", wait + 1, shoot);
        assertTrue("a drive ends at the shooting pose", a.step(wait - 1).step instanceof Step.Drive);
        for (int i = 0; i < a.steps().size(); i++) {
            int expected = i == wait ? shoot : -1;
            assertEquals("step " + (i + 1) + " " + a.step(i).step.kind(), expected, a.preSpinVolleyIndex(i));
        }
        RouteAnalysis.StepInfo v = a.step(shoot);
        assertEquals("pre-spun for the wait only", a.step(wait).durationSec, v.preSpunSec, EPS);
        assertTrue("long enough to be at speed", v.preSpunSec >= SPIN_UP - AIM_AFTER);
        assertEquals("aim after the pre-spin plus 4 shots", AIM_AFTER + 4 * PER_SHOT, v.durationSec, EPS);
    }

    /**
     * Situation: WATER BEARS: the drive to the shot is followed by only the camera's short confirm wait (shorter than the spin-up).
     * Expected: that drive pre-spins too, so the volley still costs only the aim time plus the shots.
     */
    @Test
    public void aDriveBeforeAShortWaitStillPreSpins() {
        RouteAnalysis a = plan(PartnerTeamRoutes.WATER_BEARS);
        int wait = first(a, Step.WaitForTip.class, 0);
        int shoot = first(a, Step.Shoot.class, 0);
        assertTrue("the wait is shorter than the spin-up", a.step(wait).durationSec < SPIN_UP - AIM_AFTER);
        assertEquals(shoot, a.preSpinVolleyIndex(wait - 1));
        assertEquals(shoot, a.preSpinVolleyIndex(wait));
        RouteAnalysis.StepInfo v = a.step(shoot);
        assertEquals(a.step(wait - 1).durationSec + a.step(wait).durationSec, v.preSpunSec, EPS);
        assertEquals(AIM_AFTER + ((Step.Shoot) v.step).count() * PER_SHOT, v.durationSec, EPS);
    }

    /** Situation: the same route when the tip never comes. Expected: its volley is skipped, so the wait spins nothing. */
    @Test
    public void aVolleyThatIsSkippedIsNotPreSpun() {
        RouteAnalysis a = plan("partner_a6_shoot_park").giveUpPlan();
        int wait = first(a, Step.WaitForTip.class, 0);
        assertTrue("the volley is skipped", a.step(wait + 1).skipped);
        assertEquals(-1, a.preSpinVolleyIndex(wait));
        assertEquals(-1, a.preSpinVolleyIndex(wait - 1));
    }

    /**
     * Situation: the second volley of a TIP 1 route (after the GARDEN): only the drive to its shooting pose spins the flywheel.
     * Expected: it gets that drive's time as pre-spin; the saving is capped at AIM_SPINUP_SEC - AIM_AFTER_PRESPIN_SEC.
     */
    @Test
    public void aSecondVolleyGetsTheDriveBeforeItAsPreSpinAndTheSavingIsCapped() {
        RouteAnalysis a = plan("self_rear_bank_park");
        int firstShoot = first(a, Step.Shoot.class, 0);
        int second = first(a, Step.Shoot.class, firstShoot + 1);
        RouteAnalysis.StepInfo v = a.step(second);
        assertTrue("a drive is right before it", a.step(second - 1).step instanceof Step.Drive);
        assertEquals(second, a.preSpinVolleyIndex(second - 1));
        assertEquals(a.step(second - 1).durationSec, v.preSpunSec, EPS);
        // the bank volley fires the 3 GARDEN POLLEN (the corner one cannot be reached)
        int shots = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        double expected = AIM_AFTER + Math.max(0.0, (SPIN_UP - AIM_AFTER) - v.preSpunSec) + shots * PER_SHOT;
        assertEquals(expected, v.durationSec, EPS);
        assertTrue("never less than the aim time plus the shots", v.durationSec >= AIM_AFTER + shots * PER_SHOT - EPS);
        assertTrue("never more than from a stop", v.durationSec <= SPIN_UP + shots * PER_SHOT + EPS);
    }
}
