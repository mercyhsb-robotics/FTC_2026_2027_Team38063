package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Tests {@link ConstantsCheck#checkLegalStart}: the TeleOp default start pose must be legal under G304 (the route validator's start rule).
 */
public class ConstantsCheckLegalStartTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double SIDE = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
    private static final FieldModel FIELD = new FieldModel();

    private static ConstantsCheck.Report check(Pose2 start) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkLegalStart(r, FIELD, "default start", start);
        return r;
    }

    private static boolean says(ConstantsCheck.Report r, String text) {
        for (String e : r.errors) {
            if (e.contains(text)) {
                return true;
            }
        }
        return false;
    }

    /**
     * The shipped TeleOp default start (front on the audience wall, middle of tile C1) in the check and in the whole INIT check.
     * Legal for both alliances (no error, no warning); INIT has no error about it.
     */
    @Test
    public void theShippedDefaultStartIsALegalG304Start() {
        Pose2 shipped = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN, AutoAimSettings.Positioning.DEFAULT_START_Y_IN,
                AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG);
        ConstantsCheck.Report r = check(shipped);
        assertTrue(r.errors.toString() + r.warnings, r.errors.isEmpty() && r.warnings.isEmpty());
        for (String e : ConstantsCheck.run().errors) {
            assertFalse(e, e.contains("is not a legal start"));
        }
    }

    /** Other team starts (front or back on the rear wall, a side on the red wall, a corner). Legal. */
    @Test
    public void otherLegalStartsAreAccepted() {
        Pose2[] starts = {Pose2.ofDegrees(35.0, FRONT, -90), Pose2.ofDegrees(61.5, FieldGeometry.SIZE_IN - FRONT, 90),
                Pose2.ofDegrees(SIDE, 30.0, 90), Pose2.ofDegrees(FRONT, SIDE, 180)};
        for (Pose2 p : starts) {
            ConstantsCheck.Report r = check(p);
            assertTrue(p + ": " + r.errors + r.warnings, r.errors.isEmpty() && r.warnings.isEmpty());
        }
    }

    /** A start touching no wall (20 in from the audience wall). An ERROR naming G304.C: it must touch a wall. */
    @Test
    public void aStartThatTouchesNoWallIsRejected() {
        ConstantsCheck.Report r = check(Pose2.ofDegrees(58.9, 30.0, -90));
        assertEquals(r.errors.toString(), 1, r.errors.size());
        assertTrue(r.errors.get(0), r.errors.get(0).contains("G304.C") && r.errors.get(0).contains("must touch a perimeter wall"));
    }

    /** Center of rotation at 8.0 in from the audience wall, so the front (8.639 in) pokes through it. An ERROR for G304.A. */
    @Test
    public void aStartThroughAWallIsRejected() {
        ConstantsCheck.Report r = check(Pose2.ofDegrees(58.9, 8.0, -90));
        assertEquals(r.errors.toString(), 1, r.errors.size());
        assertTrue(r.errors.get(0), r.errors.get(0).contains("G304.A") && r.errors.get(0).contains("sticks out of the field"));
    }

    /**
     * A start in the blue half (the red default moved over the center line).
     * An ERROR for G304.A naming the opponent half.
     */
    @Test
    public void aStartInTheOpponentHalfIsRejected() {
        ConstantsCheck.Report r = check(Pose2.ofDegrees(70.0, FRONT, -90));
        assertEquals(r.errors.toString(), 1, r.errors.size());
        assertTrue(r.errors.get(0), r.errors.get(0).contains("opponent half"));
    }

    /** A start in the red LOADING ZONE, and one on the red wall's FLOWER. An ERROR for G304.E and one for G304.D. */
    @Test
    public void aStartInTheLoadingZoneOrOnAFlowerIsRejected() {
        ConstantsCheck.Report zone = check(Pose2.ofDegrees(FRONT, 108.0, 180));
        assertEquals(zone.errors.toString(), 1, zone.errors.size());
        assertTrue(zone.errors.get(0), zone.errors.get(0).contains("G304.E") && zone.errors.get(0).contains("LOADING ZONE"));
        ConstantsCheck.Report flower = check(Pose2.ofDegrees(FRONT, 48.0, 180));
        assertEquals(flower.errors.toString(), 1, flower.errors.size());
        assertTrue(flower.errors.get(0), flower.errors.get(0).contains("G304.D") && flower.errors.get(0).contains("FLOWER 1"));
    }

    /** A start on the HIVE frame (so touching no wall either). An ERROR for G304.B among the two. */
    @Test
    public void aStartOnTheHiveIsRejected() {
        ConstantsCheck.Report r = check(Pose2.ofDegrees(60.0, 70.0, 0));
        assertTrue(r.errors.toString(), says(r, "G304.B") && says(r, "HIVE frame"));
    }

    /** A start 0.18 in over the end of a FLOWER wall bracket (clear of the plate). No ERROR, one warning naming it. */
    @Test
    public void standingOverABracketIsOnlyAWarning() {
        double bracketEnd = FieldGeometry.FLOWER_CENTERS_IN[0][1] + FieldGeometry.FLOWER_BRACKET_ALONG_WALL_IN / 2.0;
        ConstantsCheck.Report r = check(Pose2.ofDegrees(BioBuzzConstants.Robot.REAR_EXTENT_IN,
                bracketEnd - 0.18 + BioBuzzConstants.Robot.RIGHT_EXTENT_IN, 0));
        assertTrue(r.errors.toString(), r.errors.isEmpty());
        assertEquals(r.warnings.toString(), 1, r.warnings.size());
        assertTrue(r.warnings.get(0), r.warnings.get(0).contains("wall bracket"));
    }

    /**
     * A fault both alliances share (touching no wall).
     * Reported once, not per alliance; the message does not say "BLUE".
     */
    @Test
    public void aFaultBothAlliancesShareIsReportedOnce() {
        ConstantsCheck.Report r = check(Pose2.ofDegrees(40.0, 40.0, 0));
        assertEquals(r.errors.toString(), 1, r.errors.size());
        assertFalse(r.errors.get(0), r.errors.get(0).contains("BLUE alliance"));
    }
}
