package org.firstinspires.ftc.teamcode.logic.render;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Map;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.StartPlacement;
import org.junit.Test;

/**
 * Tests that the gallery tells the drive team WHERE TO PUT THE ROBOT (in words they can follow with a tape measure to the robot's edges)
 * and draws where a start is legal (rule G304).
 */
public class GalleryStartWordsTest {
    /**
     * Situation: every route on the gallery page.
     * Expected: for both alliances the meta table has a "Place the robot" row with the {@code StartPlacement.placementText} words.
     */
    @Test
    public void everyRouteSaysWhereToPutTheRobotForBothAlliances() {
        String html = RouteGallery.debugIndexHtml(RouteCatalog.all());
        for (AutoRoute red : RouteCatalog.all()) {
            AutoRoute blue = red.forAlliance(Alliance.BLUE);
            String redWords = StartPlacement.placementText(red);
            String blueWords = StartPlacement.placementText(blue);
            assertTrue(red.id() + " RED", html.contains("<tr><th>Place the robot, RED</th><td>" + SvgWriter.esc(redWords) + "</td></tr>"));
            assertTrue(red.id() + " BLUE", html.contains("<tr><th>Place the robot, BLUE</th><td>" + SvgWriter.esc(blueWords) + "</td></tr>"));
            assertTrue(blueWords, blueWords.contains("blue wall") || blueWords.contains("audience wall") || blueWords.contains("rear wall"));
        }
    }

    /**
     * Situation: a start centered on tile B1 (route 5 as it was before 2026-12-04): front on the audience wall for RED, front on the rear wall for BLUE.
     * Expected: the BLUE words name the BLUE tile (E6, the half turn of B1) and the rear wall.
     */
    @Test
    public void theBlueWordsAreWorkedOutInTheBlueFrame() {
        AutoRoute garden = RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE_B1);
        String red = StartPlacement.placementText(garden);
        assertTrue(red, red.contains("Centered on tile B1"));
        String blue = StartPlacement.placementText(garden.forAlliance(Alliance.BLUE));
        assertTrue(blue, blue.contains("Centered on tile E6"));
        assertTrue(blue, blue.contains("rear wall"));
    }

    /**
     * Situation: the SVG files of the programmer gallery ({@code --debug}).
     * Expected: every one draws the legal start stretches ({@code g#start-bands}); the constant that asks for it is on.
     * (The print gallery leaves them out: the step list says where to start.)
     */
    @Test
    public void everyGalleryDiagramDrawsTheLegalStartStretches() {
        assertTrue(AutoPlanning.Diagram.RENDER_GALLERY_SHOWS_START_BANDS);
        Map<String, String> files = RouteGallery.buildDebug(RouteCatalog.all());
        int svgs = 0;
        for (Map.Entry<String, String> f : files.entrySet()) {
            if (f.getKey().endsWith(".svg")) {
                svgs++;
                assertTrue(f.getKey(), f.getValue().contains("id=\"start-bands\""));
                assertTrue(f.getKey(), f.getValue().contains("class=\"start-band\""));
            }
        }
        assertEquals(2 * RouteCatalog.all().size(), svgs);
    }
}
