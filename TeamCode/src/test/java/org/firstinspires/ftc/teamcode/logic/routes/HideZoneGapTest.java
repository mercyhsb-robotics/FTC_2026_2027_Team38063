package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Every HIDE route ends at least {@link HidePoses#ZONE_GAP_IN} clear of the LOADING ZONE, the same room the routes keep when
 * they drive past it, so a partner parked in the zone is never touched. The bigger wall gap after a long drive must not eat it.
 */
public class HideZoneGapTest {
    /** Situation: the end pose of every HIDE route (RED plan). Expected: zone gap at least ZONE_GAP_IN, both walls at least the normal gap. */
    @Test
    public void everyHideEndsClearOfTheZone() {
        int checked = 0;
        for (AutoRoute r : RouteCatalog.all()) {
            if (!r.id().endsWith("_hide")) {
                continue;
            }
            List<RouteAnalysis.StepInfo> steps = r.analyze().steps();
            Pose2 end = steps.get(steps.size() - 1).to;
            double gap = HidePoses.zoneGap(end);
            assertTrue(r.id() + " ends " + gap + " in from the LOADING ZONE", gap >= HidePoses.ZONE_GAP_IN - 1e-9);
            checked++;
        }
        assertTrue("some hides checked", checked > 10);
        Pose2 longDrive = HidePoses.longLegRearCorner(90.0);
        assertTrue(HidePoses.redWallGap(longDrive) > HidePoses.WALL_GAP_IN + 1.0);
        assertTrue(HidePoses.rearWallGap(longDrive) > HidePoses.WALL_GAP_IN + 1.0);
    }
}
