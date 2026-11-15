package org.firstinspires.ftc.teamcode.autoshoot.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.FieldModel;
import org.firstinspires.ftc.teamcode.autoshoot.core.Footprint;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.core.Rect;
import org.firstinspires.ftc.teamcode.autoshoot.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.autoshoot.routes.Issue.Severity;

/**
 * Tests the FLOWER numbers from the CAD: plate, POLLEN stack, bottom ring hole (the SMALLER of CAD and manual), opening, wall bracket.
 * Checks that the constants, validator boxes and wiggle geometry agree, and that a start over the bracket is reported.
 */
public class FlowerCadNumbersTest {
    private static final double EPS = 1e-9;
    private final AllianceField red = new AllianceField(new FieldModel(), Alliance.RED);

    /**
     * Situation: the plate, POLLEN stack and wiggle numbers of the red-wall FLOWER.
     * Expected: plate edge 5.033 in from the wall, 5.95 in long; POLLEN line (press stop) 2.634 in out; chassis 5.533 in off the wall.
     */
    @Test
    public void thePlateAndThePressNumbersFollowFromTheCad() {
        assertEquals(5.033, BioBuzzConstants.Field.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN, 1e-9);
        assertEquals(5.95, BioBuzzConstants.Field.FLOWER_PLATE_ALONG_WALL_IN, EPS);
        Rect plate = red.flowerPlate(0);  // red wall: x is the distance from the wall, y runs along it
        assertEquals(0.0, plate.minX, EPS);
        assertEquals(5.033, plate.maxX, 1e-9);
        assertEquals(5.95, plate.maxY - plate.minY, 1e-9);
        assertEquals("the plate is centered on the POLLEN stack", BioBuzzConstants.Field.FLOWER_CENTERS_IN[0][1], (plate.minY + plate.maxY) / 2.0, 1e-9);
        assertEquals(2.634, BioBuzzConstants.Field.FLOWER_POLLEN_CENTER_FROM_WALL_IN, EPS);
        assertEquals("the FLOWER center is the POLLEN center line", BioBuzzConstants.Field.FLOWER_POLLEN_CENTER_FROM_WALL_IN,
                BioBuzzConstants.Field.FLOWER_CENTERS_IN[0][0], EPS);
        double pollenFar = BioBuzzConstants.Field.FLOWER_POLLEN_CENTER_FROM_WALL_IN + BioBuzzConstants.Auto.POLLEN_DIAMETER_IN / 2.0;
        assertEquals(4.034, pollenFar, 1e-9);
        // the wheel never goes nearer the wall than the middle of the ball
        assertEquals(2.634, red.flowerPressStopLineIn(), 1e-9);
        assertEquals(BioBuzzConstants.Field.FLOWER_POLLEN_CENTER_FROM_WALL_IN, red.flowerPressStopLineIn(), 1e-9);
        assertEquals(5.533, BioBuzzConstants.Field.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN + BioBuzzConstants.Auto.FLOWER_CHASSIS_CLEARANCE_IN, 1e-9);
        // press zone = the part of the plate nearer the wall than the stop line
        Rect zone = red.flowerPressZone(0);
        assertEquals(2.634, zone.maxX - zone.minX, 1e-9);
        assertEquals(5.95, zone.maxY - zone.minY, 1e-9);
    }

    /**
     * Situation: bottom ring hole (CAD 3.04 in, manual 2.79 in).
     * Expected: both kept; the SMALLER one is used for clearance, so a 2.8 in POLLEN is held.
     */
    @Test
    public void theBottomHoleUsesTheSmallerOfTheTwoDisagreeingFigures() {
        assertEquals(3.04, BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_CAD_IN, EPS);
        assertEquals(2.79, BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_MANUAL_IN, EPS);
        assertEquals(2.79, BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_PLANNING_IN, EPS);
        assertTrue(BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_PLANNING_IN <= BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_CAD_IN);
        assertTrue(BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_PLANNING_IN <= BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_MANUAL_IN);
        assertEquals(0.25, BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_CAD_IN - BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_PLANNING_IN, EPS);
        assertTrue("a POLLEN is wider than the manual's hole", BioBuzzConstants.Auto.POLLEN_DIAMETER_IN > BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_PLANNING_IN);
        assertTrue("and narrower than the CAD's", BioBuzzConstants.Auto.POLLEN_DIAMETER_IN < BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_CAD_IN);
    }

    /**
     * Situation: the retrieval opening, lip and middle ring. Expected: opening 3.55 in tall, 3.58 in deep (a 2.8 in POLLEN rolls out);
     * lip 0.354 in; the middle ring hole is at least 3.76 in (a 3.6 in NECTAR passes).
     */
    @Test
    public void theRetrievalOpeningTheLipAndTheMiddleRingMatchTheCad() {
        assertEquals(3.55, BioBuzzConstants.Field.FLOWER_RETRIEVAL_OPENING_HEIGHT_IN, EPS);
        assertEquals(3.58, BioBuzzConstants.Field.FLOWER_RETRIEVAL_OPENING_DEPTH_IN, EPS);
        assertTrue(BioBuzzConstants.Auto.POLLEN_DIAMETER_IN < BioBuzzConstants.Field.FLOWER_RETRIEVAL_OPENING_HEIGHT_IN);
        double nectar = 3.6;
        assertTrue("a NECTAR does not fit the bottom ring hole, whichever figure is right", nectar > BioBuzzConstants.Field.FLOWER_BOTTOM_HOLE_CAD_IN);
        assertTrue("it does fit the middle ring (second derivation: at least 3.76 in), so the bottom hole is what keeps it in",
                nectar < BioBuzzConstants.Field.FLOWER_MIDDLE_RING_HOLE_MIN_IN);
        assertEquals(0.354, BioBuzzConstants.Field.FLOWER_BOTTOM_RING_LIP_CAD_IN, EPS);
    }

    /**
     * Situation: the wall bracket. Expected: 1.67 in out, 6.67 in long, 11.437 to 11.837 in above the tile (below the robot's top);
     * it reaches 0.36 in past the plate each side (inside the 0.5 in margin).
     */
    @Test
    public void theWallBracketIsInsideTheRobotsHeightAndItsOverhangIsInsideTheMargin() {
        assertEquals(1.67, BioBuzzConstants.Field.FLOWER_BRACKET_PROTRUSION_IN, EPS);
        assertEquals(11.437, BioBuzzConstants.Field.FLOWER_BRACKET_BOTTOM_Z_IN, EPS);
        assertEquals(11.837, BioBuzzConstants.Field.FLOWER_BRACKET_TOP_Z_IN, EPS);
        assertTrue("a part of the robot that is taller than the bottom of the bracket can touch it",
                BioBuzzConstants.Robot.HEIGHT_IN > BioBuzzConstants.Field.FLOWER_BRACKET_BOTTOM_Z_IN);
        Rect bracket = red.flowerBracket(0);
        assertEquals(0.0, bracket.minX, EPS);
        assertEquals(1.67, bracket.maxX, 1e-9);
        assertEquals(6.67, bracket.maxY - bracket.minY, 1e-9);
        Rect plate = red.flowerPlate(0);
        double overhang = (bracket.maxY - bracket.minY - (plate.maxY - plate.minY)) / 2.0;
        assertEquals(0.36, overhang, 1e-9);
        assertTrue("the plate keep-out margin covers the bracket's overhang", BioBuzzConstants.Auto.FLOWER_KEEPOUT_MARGIN_IN >= overhang);
    }

    private static List<Issue> start(double x, double y, double headingDeg) {
        return RouteValidator.check(AutoRoute.builder("x").start(x, y, headingDeg).waitSeconds(1).build());
    }

    private static int count(List<Issue> issues, Severity severity) {
        int n = 0;
        for (Issue i : issues) {
            if (i.rule == Rule.START_G304 && i.severity == severity) {
                n++;
            }
        }
        return n;
    }

    /**
     * Situation: BACK to the red wall by the FLOWER: 0.18 in over the bracket end; 0.2 in farther along; 0.3 in over the PLATE.
     * Expected: first a WARN naming the bracket, no ERROR; second clean; third the G304.D ERROR.
     */
    @Test
    public void aStartOverTheEndOfTheBracketIsAWarnButOverThePlateIsAnError() {
        double bracketEnd = BioBuzzConstants.Field.FLOWER_CENTERS_IN[0][1] + BioBuzzConstants.Field.FLOWER_BRACKET_ALONG_WALL_IN / 2.0;
        double side = BioBuzzConstants.Robot.RIGHT_EXTENT_IN;  // facing +x the robot's right side is toward -y
        List<Issue> over = start(BioBuzzConstants.Robot.REAR_EXTENT_IN, bracketEnd - 0.18 + side, 0);
        assertEquals(over.toString(), 1, count(over, Severity.WARN));
        assertEquals(over.toString(), 0, count(over, Severity.ERROR));
        boolean named = false;
        for (Issue i : over) {
            named |= i.message.contains("wall bracket of FLOWER 1");
        }
        assertTrue(over.toString(), named);
        List<Issue> clear = start(BioBuzzConstants.Robot.REAR_EXTENT_IN, bracketEnd + 0.02 + side, 0);
        assertTrue(clear.toString(), clear.isEmpty());
        double plateEnd = BioBuzzConstants.Field.FLOWER_CENTERS_IN[0][1] + BioBuzzConstants.Field.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
        List<Issue> onPlate = start(BioBuzzConstants.Robot.REAR_EXTENT_IN, plateEnd - 0.3 + side, 0);
        assertEquals(onPlate.toString(), 1, count(onPlate, Severity.ERROR));
        Footprint fp = Footprint.of(Pose2.ofDegrees(BioBuzzConstants.Robot.REAR_EXTENT_IN, bracketEnd - 0.18 + side, 0));
        assertTrue(fp.overlaps(red.flowerBracket(0)));
        assertFalse(fp.overlaps(red.flowerPlate(0)));
    }
}
