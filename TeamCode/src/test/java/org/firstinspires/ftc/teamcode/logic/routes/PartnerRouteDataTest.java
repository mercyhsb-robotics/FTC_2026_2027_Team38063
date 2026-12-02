package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.junit.Test;

/** Tests the numbers that the partner route's text and start depend on, against what the code computes. */
public class PartnerRouteDataTest {
    private static AutoRoute route() {
        return RouteCatalog.byId(PartnerTipRoutes.PARTNER_REAR_SHOOT_PARK);
    }

    private static CellSpec rearCell() {
        return new AllianceField(new FieldModel(), Alliance.RED).cell(Side.REAR);
    }

    /** Situation: partner route placed 1 in and 3 degrees off, both alliances. Expected: every placement is legal and valid (G304.A). */
    @Test
    public void theStartKeepsThePlacementMarginForBothAlliances() {
        for (Alliance a : Alliance.values()) {
            StartRobustness.Report r = StartRobustness.check(route().forAlliance(a));
            assertTrue(a + ": " + r.summary(), r.placementSafe());
            assertTrue(a + " has no ERROR of its own", r.nominalErrors.isEmpty());
        }
    }

    /**
     * Situation: the partner-tip wait.
     * Expected: give-up time = latest the route allows, rounded down to a tenth of a second (later overruns AUTO; earlier misses a tip).
     */
    @Test
    public void theGiveUpTimeIsTheLatestTheRouteAllows() {
        AutoRoute r = route();
        RouteAnalysis a = r.analyze();
        RouteAnalysis.StepInfo wait = a.step(2);
        assertEquals(StepKind.WAIT_FOR_TIP, wait.step.kind());
        double giveUp = ((Step.WaitForTip) wait.step).giveUpSec();
        double latest = a.latestGiveUpSec(wait);
        assertTrue("give-up " + giveUp + " must not be later than " + latest, giveUp <= latest + 1e-9);
        assertTrue("give-up " + giveUp + " is more than 0.1 s earlier than the latest " + latest, giveUp > latest - 0.1 - 1e-9);
        assertTrue("and the slack for a slow partner is at least the minimum", a.partnerTipSlackSec() >= AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        assertTrue("the text says the give-up time", r.description().contains(String.format(Locale.ROOT, "%.1f s", giveUp)));
    }

    /**
     * Situation: where the robot shoots from.
     * Expected: before the wait it steps about 2 in toward the cell, to the anchor range (39.0 in); the start is outside the shot band.
     */
    @Test
    public void theShotIsFiredFromTwoInchesCloserThanTheStartAtTheAnchorRange() {
        AutoRoute r = route();
        RouteAnalysis a = r.analyze();
        assertEquals(StepKind.DRIVE, a.step(1).step.kind());
        RouteAnalysis.StepInfo shoot = a.step(3);
        assertEquals(StepKind.SHOOT, shoot.step.kind());
        Pose2 start = r.startPose();
        double move = start.distanceTo(shoot.shootPose);
        assertEquals("the note says about 2 in", 2.0, move, 0.2);
        assertTrue("a step of 3 in or less is a planned short move, not an implicit one", move <= AutoPlanning.Checker.IMPLICIT_MOVE_WARN_IN);
        double fromShot = RouteShotGeometry.standoff(shoot.shootPose, rearCell());
        double fromStart = RouteShotGeometry.standoff(start, rearCell());
        assertEquals("the anchor range", AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN, fromShot, 0.05);
        assertTrue("inside the band: " + fromShot, fromShot <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
        assertTrue("the start is farther than the anchor range: " + fromStart, fromStart > AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN + 1.0);
        String note = a.step(1).step.note();
        assertTrue(note, note.contains(String.format(Locale.ROOT, "start itself is %.1f in from the aim point", fromStart)));
        assertTrue(note, note.contains(String.format(Locale.ROOT, "launch point is %.1f in from the aim point", fromShot)));
        assertTrue(note, note.contains(String.format(Locale.ROOT, "Steps about %.0f in toward the cell", move)));
    }

    /** Situation: the park note's LOADING ZONE overlap and wall gap. Expected: the quoted numbers match the analysis. */
    @Test
    public void theParkNoteQuotesTheRealOverlap() {
        AutoRoute r = route();
        RouteAnalysis a = r.analyze();
        RouteAnalysis.StepInfo park = a.step(r.size() - 1);
        String note = park.step.note();
        assertTrue(note, note.contains(String.format(Locale.ROOT, "%.1f in (the zone is %.1f in deep)", a.parkOverlapIn(),
                FieldGeometry.RED_LOADING_ZONE_X_MAX_IN - FieldGeometry.RED_LOADING_ZONE_X_MIN_IN)));
        double wallGap = Footprint.of(((Step.Park) park.step).pose()).bounds().minX;
        assertTrue(note, note.contains(String.format(Locale.ROOT, "standing %.1f in off the wall", wallGap)));
    }
}
