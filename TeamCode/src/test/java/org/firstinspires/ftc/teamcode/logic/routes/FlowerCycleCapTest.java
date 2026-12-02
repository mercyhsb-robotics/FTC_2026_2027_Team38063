package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;

/**
 * Wiggle cycles are capped at {@code Auto.FLOWER_WIGGLE_MAX_CYCLES} ({@link FlowerWiggle#cyclesFor}): a pick-up may deliver FEWER POLLEN.
 * Tests that the plan ({@link RouteAnalysis}), validator and script ({@link FlowerWiggleSequence}) agree. Route: 4 pre-loads, 3 POLLEN.
 */
public class FlowerCycleCapTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double[] FLOWER_1 = {FieldGeometry.FLOWER_CENTERS_IN[0][0], FieldGeometry.FLOWER_CENTERS_IN[0][1]};
    private static final int INTAKE = 3;  // step index of the FLOWER INTAKE
    private static final int ASKED = 3;
    private static final double DT = 0.01;
    private static final double WN = 14.0;  // natural frequency of the simulated heading loop, rad/s

    private static AutoRoute route() {
        // the 5 s wait lets what the tipped cell drops land before the robot leaves (G409)
        return AutoRoute.builder("cap").start(35, FRONT, -90).shootUp(4).waitSeconds(5).intakeFlower(FLOWER_1[0], FLOWER_1[1], ASKED).build();
    }

    private static TimingModel timing(int cyclesPerPollen, int maxCycles) {
        return WiggleTestRobot.timing().withFlowerSpec(WiggleTestRobot.spec().withCycles(cyclesPerPollen, maxCycles));
    }

    private static RouteAnalysis analyze(int cyclesPerPollen, int maxCycles) {
        return RouteAnalysis.of(route(), new FieldModel(), timing(cyclesPerPollen, maxCycles));
    }

    private static List<Issue> validate(int cyclesPerPollen, int maxCycles) {
        return new RouteValidator(new FieldModel(), timing(cyclesPerPollen, maxCycles)).validate(route());
    }

    /** Runs the robot-side script of a pick-up in a simulated heading loop and returns the POLLEN it counted. */
    private static int pollenTakenByTheScript(FlowerPress press, int heldAtStart) {
        FlowerWiggleSequence seq = new FlowerWiggleSequence(press, heldAtStart, 0.0);
        double heading = press.start.heading;
        double velocity = 0.0;
        double t = 0.0;
        while (!seq.finished() && t < 60.0) {
            FlowerWiggleSequence.Command c = seq.update(t, heading);
            velocity += (WN * WN * Angles.error(heading, c.hold.heading) - 2.0 * WN * velocity) * DT;
            heading += velocity * DT;
            t += DT;
        }
        assertTrue("the script must finish", seq.finished());
        assertFalse("the heading loop is good, the script must not give up", seq.failed());
        return seq.pollenTaken();
    }

    private static int plannedDelta(RouteAnalysis a) {
        return a.step(INTAKE).pollenAfter - a.step(INTAKE).pollenBefore;
    }

    /**
     * Situation: 2 cycles per POLLEN, cap 4, pick-up of 3 (needs 6).
     * Expected: 4 cycles and 2 POLLEN in plan and script; with cap 8 nothing is cut (6 cycles, 3 POLLEN).
     */
    @Test
    public void thePlanCountsOnlyThePollenTheCyclesDeliverAndTheScriptAgrees() {
        RouteAnalysis capped = analyze(2, 4);
        FlowerPress cappedPress = capped.step(INTAKE).press;
        assertNotNull(cappedPress);
        assertEquals(4, cappedPress.cycles);
        assertEquals(2, cappedPress.pollenDelivered());
        assertEquals("the plan adds what is delivered", 2, plannedDelta(capped));
        assertEquals("and the sources lose that many", 2, FlowerWiggle.pollenFor(cappedPress.spec, cappedPress.cycles));
        assertEquals("the script counts the same", plannedDelta(capped), pollenTakenByTheScript(cappedPress, capped.step(INTAKE).pollenBefore));

        RouteAnalysis roomy = analyze(2, 8);
        FlowerPress roomyPress = roomy.step(INTAKE).press;
        assertEquals(6, roomyPress.cycles);
        assertEquals(ASKED, roomyPress.pollenDelivered());
        assertEquals(ASKED, plannedDelta(roomy));
        assertEquals(plannedDelta(roomy), pollenTakenByTheScript(roomyPress, roomy.step(INTAKE).pollenBefore));
    }

    /**
     * Situation: the same two routes, validated.
     * Expected: the capped one has one INTAKE WARN (asked, delivered, fix); the uncapped one has none.
     */
    @Test
    public void theValidatorSaysWhenTheCycleLimitCutsAPickUpShort() {
        List<Issue> capped = validate(2, 4);
        int warns = 0;
        for (Issue i : capped) {
            if (i.rule == Rule.FLOWER_PRESS && i.severity == Severity.WARN) {
                warns++;
                assertEquals(INTAKE, i.stepIndex);
                assertTrue(i.message, i.message.contains("asks for 3 POLLEN"));
                assertTrue(i.message, i.message.contains("takes out only 2"));
                assertTrue(i.message, i.message.contains("raise the limit to 6"));
                assertTrue(i.message, i.message.contains("Auto.FLOWER_WIGGLE_MAX_CYCLES"));
            }
        }
        assertEquals(capped.toString(), 1, warns);
        for (Issue i : validate(2, 8)) {
            assertFalse(i.toString(), i.rule == Rule.FLOWER_PRESS && i.severity == Severity.WARN);
        }
        String cappedText = analyze(2, 4).step(INTAKE).pickupText();
        assertTrue(cappedText, cappedText.contains("3 asked for, the cycle limit allows only 2"));
        String roomyText = analyze(2, 8).step(INTAKE).pickupText();
        assertTrue(roomyText, roomyText.startsWith("FLOWER pick-up: 3 POLLEN in about"));
    }

    /**
     * Situation: the shipped numbers (1 cycle per POLLEN, a cap of 6).
     * Expected: a pick-up of 1 to 4 POLLEN delivers every one asked for.
     */
    @Test
    public void theShippedNumbersNeverCutAPickUpShort() {
        FlowerWiggle.Spec shipped = WiggleTestRobot.spec();
        for (int pollen = 1; pollen <= GameRules.FLOWER_POLLEN; pollen++) {
            assertEquals(pollen, FlowerWiggle.pollenFor(shipped, FlowerWiggle.cyclesFor(shipped, pollen)));
        }
    }
}
