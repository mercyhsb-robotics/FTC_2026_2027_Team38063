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
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;

/**
 * Wiggle cycles are capped at {@code Auto.FLOWER_WIGGLE_MAX_CYCLES} ({@link FlowerWiggle#cyclesFor}): a FLOWER release may knock out FEWER
 * POLLEN. Tests that the plan ({@link RouteAnalysis}), validator and script ({@link FlowerWiggleSequence}) agree. Route: 4 pre-loads, 3 POLLEN.
 * The robot takes none of them (a FLOWER is only released): the plan's held count never changes at a FLOWER.
 */
public class FlowerCycleCapTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double[] FLOWER_1 = {FieldGeometry.FLOWER_CENTERS_IN[0][0], FieldGeometry.FLOWER_CENTERS_IN[0][1]};
    private static final int INTAKE = 3;  // step index of the FLOWER INTAKE
    private static final int ASKED = 3;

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

    /** Runs the robot-side script of a FLOWER release on a simulated drive and returns the POLLEN it counted as knocked out. */
    private static int pollenReleasedByTheScript(FlowerPress press) {
        FlowerWiggleSequence seq = new FlowerWiggleSequence(press, 0.0);
        WiggleSim drive = new WiggleSim(press.start, 1.0, false);
        double t = 0.0;
        while (!seq.finished() && t < 60.0) {
            drive.step(seq.update(t, drive.pose).hold);
            t += WiggleSim.DT;
        }
        assertTrue("the script must finish", seq.finished());
        assertFalse("the drive is good, the script must not give up", seq.failed());
        return seq.pollenReleased();
    }

    private static int plannedDelta(RouteAnalysis a) {
        return a.step(INTAKE).pollenAfter - a.step(INTAKE).pollenBefore;
    }

    /**
     * Situation: 2 cycles per POLLEN, cap 4, release of 3 (needs 6).
     * Expected: 4 cycles and 2 POLLEN knocked out in plan and script; with cap 8 nothing is cut (6 cycles, 3 POLLEN). The robot's
     * held count never changes at the FLOWER.
     */
    @Test
    public void thePlanCountsOnlyThePollenTheCyclesReleaseAndTheScriptAgrees() {
        RouteAnalysis capped = analyze(2, 4);
        FlowerPress cappedPress = capped.step(INTAKE).press;
        assertNotNull(cappedPress);
        assertEquals(4, cappedPress.cycles);
        assertEquals(2, cappedPress.pollenDelivered());
        assertEquals("the robot takes none of them", 0, plannedDelta(capped));
        assertEquals("the FLOWER loses that many", 2, FlowerWiggle.pollenFor(cappedPress.spec, cappedPress.cycles));
        assertEquals("the script counts the same", cappedPress.pollenDelivered(), pollenReleasedByTheScript(cappedPress));

        RouteAnalysis roomy = analyze(2, 8);
        FlowerPress roomyPress = roomy.step(INTAKE).press;
        assertEquals(6, roomyPress.cycles);
        assertEquals(ASKED, roomyPress.pollenDelivered());
        assertEquals(0, plannedDelta(roomy));
        assertEquals(ASKED, pollenReleasedByTheScript(roomyPress));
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
                assertTrue(i.message, i.message.contains("knocks out only 2"));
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
        assertTrue(roomyText, roomyText.startsWith("FLOWER release: 3 POLLEN knocked out onto the field in about"));
    }

    /**
     * Situation: the shipped numbers (1 cycle per POLLEN, a cap of 6).
     * Expected: a pick-up of 1 to 4 POLLEN delivers every one asked for; a whole FLOWER gets the spare wiggle too (5 for 4).
     */
    @Test
    public void theShippedNumbersNeverCutAPickUpShort() {
        FlowerWiggle.Spec shipped = WiggleTestRobot.spec();
        for (int pollen = 1; pollen <= GameRules.FLOWER_POLLEN; pollen++) {
            assertTrue(pollen + " POLLEN", FlowerWiggle.pollenFor(shipped, FlowerWiggle.cyclesFor(shipped, pollen)) >= pollen);
        }
        assertEquals("a whole FLOWER: one wiggle per POLLEN plus the spare", GameRules.FLOWER_POLLEN + shipped.spareCycles,
                FlowerWiggle.cyclesFor(shipped, GameRules.FLOWER_POLLEN));
        assertEquals("a part release gets no spare", GameRules.FLOWER_POLLEN - 1, FlowerWiggle.cyclesFor(shipped, GameRules.FLOWER_POLLEN - 1));
    }
}
