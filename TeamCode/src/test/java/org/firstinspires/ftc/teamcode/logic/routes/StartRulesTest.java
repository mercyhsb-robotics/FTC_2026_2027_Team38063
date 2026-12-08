package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.junit.Test;

/**
 * Tests rule G304 (where a robot may be set up) as ONE piece of code, {@link StartRules}:
 * a failing and a passing start for each part, the validator shows what the rule finds, and both alliances agree.
 */
public class StartRulesTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final FieldModel MODEL = new FieldModel();
    private static final AllianceField RED = new AllianceField(MODEL, Alliance.RED);
    private static final AllianceField BLUE = new AllianceField(MODEL, Alliance.BLUE);

    private static Set<StartRules.Part> parts(AllianceField f, Pose2 start) {
        Set<StartRules.Part> out = EnumSet.noneOf(StartRules.Part.class);
        for (StartRules.Finding finding : StartRules.check(f, start)) {
            out.add(finding.part);
        }
        return out;
    }

    private static Set<StartRules.Part> only(StartRules.Part... p) {
        Set<StartRules.Part> out = EnumSet.noneOf(StartRules.Part.class);
        out.addAll(Arrays.asList(p));
        return out;
    }

    /** The same start for BLUE: the red one turned half a turn about the field middle. */
    private static Pose2 blue(Pose2 red) {
        return Alliance.BLUE.fromRed(red, SIZE);
    }

    /** Situation: the starts the team really uses (front, back or side on a wall, a corner). Expected: no finding, for both alliances. */
    @Test
    public void legalStartsHaveNoFindings() {
        Pose2[] legal = {
                Pose2.ofDegrees(58.0, FRONT, -90), Pose2.ofDegrees(35.0, FRONT, -90),
                Pose2.ofDegrees(61.5, SIZE - FRONT, 90), Pose2.ofDegrees(35.0, REAR, 90),
                Pose2.ofDegrees(FRONT, 70.0, 180), Pose2.ofDegrees(8.9, 20.0, 90),
                Pose2.ofDegrees(FRONT, 8.9, 180),                       // the audience/red corner, side on the audience wall
        };
        for (Pose2 p : legal) {
            assertTrue("red " + p + ": " + StartRules.check(RED, p), StartRules.check(RED, p).isEmpty());
            assertTrue("blue " + blue(p) + ": " + StartRules.check(BLUE, blue(p)), StartRules.check(BLUE, blue(p)).isEmpty());
            assertTrue(StartRules.isLegal(RED, p));
            assertTrue(StartRules.isLegalAndClear(RED, p));
        }
    }

    /** G304.A, the robot overhangs a wall: front first, 0.54 in closer to the audience wall than the front edge allows. */
    @Test
    public void aRobotOverhangingAWallBreaksOnlyPartA() {
        Pose2 over = Pose2.ofDegrees(35.0, FRONT - 0.54, -90);
        assertEquals(only(StartRules.Part.FIELD), parts(RED, over));
        assertEquals(only(StartRules.Part.FIELD), parts(BLUE, blue(over)));
        StartRules.Finding f = StartRules.check(RED, over).get(0);
        assertTrue(f.error);
        assertEquals("G304.A", f.part.rule);
        assertTrue(f.message, f.message.contains("sticks out of the field by 0.5 in"));
        assertTrue("it says how to place the real robot", f.message.contains("ON the wall"));
        assertFalse(StartRules.isLegal(RED, over));
        // Measurement noise of 0.1 in is forgiven, a little more is not.
        assertTrue(StartRules.isLegal(RED, Pose2.ofDegrees(35.0, FRONT - 0.09, -90)));
        assertFalse(StartRules.isLegal(RED, Pose2.ofDegrees(35.0, FRONT - 0.12, -90)));
    }

    /** G304.A, the robot reaches over the center line into the other alliance's half. */
    @Test
    public void aRobotReachingIntoTheOpponentHalfBreaksOnlyTheOwnSidePart() {
        Pose2 across = Pose2.ofDegrees(70.0, FRONT, -90);
        assertEquals(only(StartRules.Part.OWN_SIDE), parts(RED, across));
        assertEquals(only(StartRules.Part.OWN_SIDE), parts(BLUE, blue(across)));
        assertTrue(StartRules.check(RED, across).get(0).message.contains("opponent half"));
        // Exactly on the center line is fine.
        assertTrue(StartRules.isLegal(RED, Pose2.ofDegrees(FieldGeometry.CENTER_IN - BioBuzzConstants.Robot.LEFT_EXTENT_IN, FRONT, -90)));
        // The other alliance's start at the same place is wrong for it.
        assertFalse(StartRules.isLegal(BLUE, Pose2.ofDegrees(58.0, FRONT, -90)));
    }

    /** G304.C, the robot touches no wall: 20 in out is not touching, 0.7 in is, 1.0 in is not (tolerance 0.75 in). */
    @Test
    public void aRobotAwayFromEveryWallBreaksOnlyPartC() {
        assertEquals(only(StartRules.Part.TOUCH_WALL), parts(RED, Pose2.ofDegrees(35.0, 20.0, -90)));
        assertEquals(only(StartRules.Part.TOUCH_WALL), parts(BLUE, blue(Pose2.ofDegrees(35.0, 20.0, -90))));
        assertTrue(StartRules.isLegal(RED, Pose2.ofDegrees(35.0, FRONT + 0.7, -90)));
        assertFalse(StartRules.isLegal(RED, Pose2.ofDegrees(35.0, FRONT + 1.0, -90)));
        assertTrue(StartRules.check(RED, Pose2.ofDegrees(35.0, 20.0, -90)).get(0).message.contains("must touch a perimeter wall"));
    }

    /** G304.E, the robot is in its own LOADING ZONE (the same place is fine for the other alliance if it is not THEIR zone). */
    @Test
    public void aRobotInTheLoadingZoneBreaksOnlyPartE() {
        Pose2 inZone = Pose2.ofDegrees(FRONT, 108.0, 180);
        assertEquals(only(StartRules.Part.LOADING_ZONE), parts(RED, inZone));
        assertEquals(only(StartRules.Part.LOADING_ZONE), parts(BLUE, blue(inZone)));
        assertTrue(StartRules.check(RED, inZone).get(0).message.contains("LOADING ZONE"));
        // Just below the zone (it starts at y 94.584): an inch clear is legal, an inch over is not.
        assertTrue(StartRules.isLegal(RED, Pose2.ofDegrees(FRONT, 94.584 - BioBuzzConstants.Robot.LEFT_EXTENT_IN - 1.0, 180)));
        assertFalse(StartRules.isLegal(RED, Pose2.ofDegrees(FRONT, 94.584 - BioBuzzConstants.Robot.LEFT_EXTENT_IN + 1.0, 180)));
    }

    /** G304.D, the robot touches a FLOWER plate. */
    @Test
    public void aRobotOnAFlowerPlateBreaksOnlyPartD() {
        Pose2 onFlower = Pose2.ofDegrees(FRONT, 48.0, 180);
        assertEquals(only(StartRules.Part.FLOWER), parts(RED, onFlower));
        assertEquals(only(StartRules.Part.FLOWER), parts(BLUE, blue(onFlower)));
        assertTrue(StartRules.check(RED, onFlower).get(0).message.contains("FLOWER 1"));
        // On the rear wall beside the rear FLOWER: the plate is x 44.3 to 50.3, so the right edge must be past 50.3.
        double plateMaxX = RED.flowerPlate(1).maxX;
        double left = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
        assertFalse(StartRules.isLegal(RED, Pose2.ofDegrees(plateMaxX + left - 0.5, SIZE - FRONT, 90)));
        assertTrue(StartRules.isLegal(RED, Pose2.ofDegrees(plateMaxX + left + 0.5, SIZE - FRONT, 90)));
    }

    /**
     * Situation: standing over a FLOWER bracket (0.36 in past the plate, G304.D).
     * Expected: a WARN (legal, not clear); the search refuses it.
     */
    @Test
    public void standingOverAFlowerBracketIsAWarnThatTheSearchRefuses() {
        double bracketEnd = FieldGeometry.FLOWER_CENTERS_IN[0][1] + FieldGeometry.FLOWER_BRACKET_ALONG_WALL_IN / 2.0;
        double side = BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
        Pose2 over = Pose2.ofDegrees(REAR, bracketEnd - 0.18 + side, 0);
        assertEquals(only(StartRules.Part.FLOWER_BRACKET), parts(RED, over));
        assertFalse(StartRules.check(RED, over).get(0).error);
        assertTrue("a WARN does not make the start illegal", StartRules.isLegal(RED, over));
        assertFalse("but the search never proposes it", StartRules.isLegalAndClear(RED, over));
        Pose2 clear = Pose2.ofDegrees(REAR, bracketEnd + 0.02 + side, 0);
        assertTrue(StartRules.isLegalAndClear(RED, clear));
    }

    /** G304.B, the robot is attached to the HIVE frame (such a start touches no wall either, so C is found too). */
    @Test
    public void aRobotOnTheHiveFrameBreaksPartB() {
        Pose2 onHive = Pose2.ofDegrees(60.0, 70.0, 0);
        Set<StartRules.Part> found = parts(RED, onHive);
        assertTrue(found.toString(), found.contains(StartRules.Part.HIVE));
        assertEquals(only(StartRules.Part.HIVE, StartRules.Part.TOUCH_WALL), found);
        assertEquals(only(StartRules.Part.HIVE, StartRules.Part.TOUCH_WALL), parts(BLUE, blue(onHive)));
    }

    /** Situation: a robot completely outside the field. Expected: part A is found (C is not raised for a robot past the wall). */
    @Test
    public void aRobotOutsideTheFieldBreaksPartA() {
        assertTrue(parts(RED, Pose2.ofDegrees(-5.0, 70.0, 180)).contains(StartRules.Part.FIELD));
        assertTrue(StartRules.check(RED, Pose2.ofDegrees(-5.0, 70.0, 180)).get(0).message.contains("out of the field"));
    }

    /**
     * Situation: good and bad starts, both alliances, run through the route validator.
     * Expected: its START findings equal those of {@link StartRules}, one for one.
     */
    @Test
    public void theValidatorShowsExactlyWhatTheRuleFinds() {
        Pose2[] starts = {
                Pose2.ofDegrees(35.0, 8.6, -90), Pose2.ofDegrees(70.0, FRONT, -90), Pose2.ofDegrees(35.0, 20.0, -90),
                Pose2.ofDegrees(FRONT, 108.0, 180), Pose2.ofDegrees(FRONT, 48.0, 180), Pose2.ofDegrees(60.0, 70.0, 0),
                Pose2.ofDegrees(58.0, FRONT, -90), Pose2.ofDegrees(REAR, 112.0 + BioBuzzConstants.Robot.RIGHT_EXTENT_IN, 0),
        };
        for (Alliance alliance : Alliance.values()) {
            AllianceField field = alliance == Alliance.RED ? RED : BLUE;
            for (Pose2 red : starts) {
                AutoRoute route = AutoRoute.builder("x").start(red.x, red.y, red.headingDegrees()).waitSeconds(1).build()
                        .forAlliance(alliance);
                List<String> fromRule = new ArrayList<String>();
                for (StartRules.Finding f : StartRules.check(field, route.startPose())) {
                    fromRule.add((f.error ? "ERROR " : "WARN ") + f.message);
                }
                List<String> fromValidator = new ArrayList<String>();
                for (Issue i : RouteValidator.check(route)) {
                    if (i.rule == Rule.START_G304) {
                        assertEquals("the START findings are about step 1", 0, i.stepIndex);
                        fromValidator.add(i.severity + " " + i.message);
                    }
                }
                assertEquals(alliance + " " + red, fromRule, fromValidator);
            }
        }
    }
}
