package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.all;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.byId;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.parse;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;

/** The words on a BLUE diagram and gallery page describe the BLUE route (RED turned half a turn). */
public class BlueAllianceWordsTest {
    private static String tileOf(AutoRoute r) {
        return TileGrid.nameAt(r.startPose().x, r.startPose().y);
    }

    /** Each route's tile name is the tile its own start pose is in, for both alliances. */
    @Test
    public void everyRoutesStartTileIsTheTileOfItsStartPoseInBothFrames() {
        for (AutoRoute red : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                assertEquals(red.id() + " " + a, tileOf(r), r.startTile());
            }
        }
        assertEquals("E6", RemovedRoutes.byId("red_b1").forAlliance(Alliance.BLUE).startTile());
        assertEquals("D6", RemovedRoutes.byId("red_c1").forAlliance(Alliance.BLUE).startTile());
        assertEquals("F3", RouteCatalog.byId("red_leave_park").forAlliance(Alliance.BLUE).startTile());
        assertEquals("E1", RouteCatalog.byId("partner_b6_red_flower_tip_park").forAlliance(Alliance.BLUE).startTile());
    }

    /** The BLUE diagram of a B1 start names E6 and never B1. */
    @Test
    public void theBlueDiagramNamesTheBlueTile() throws Exception {
        Document d = parse(RouteSvgRenderer.renderDebug(RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE_B1), Alliance.BLUE));
        String subtitle = byId(d, "subtitle").getTextContent();
        assertTrue(subtitle, subtitle.contains("start tile E6"));
        assertFalse(subtitle, subtitle.contains("B1"));
        String desc = byId(d, "svg-desc").getTextContent();
        assertTrue(desc, desc.contains("starting in tile E6"));
        assertFalse(desc, desc.contains("B1"));
        boolean start = false;
        for (Element t : all(d, "text")) {
            if ("step-label".equals(t.getAttribute("class")) && t.getTextContent().startsWith("START ")) {
                assertEquals("START E6", t.getTextContent());
                start = true;
            }
        }
        assertTrue("a START label", start);
        // and the RED diagram still says B1
        String redSubtitle = byId(parse(RouteSvgRenderer.renderDebug(RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE_B1), Alliance.RED)), "subtitle").getTextContent();
        assertTrue(redSubtitle, redSubtitle.contains("start tile B1"));
    }

    /** No catalog title names a tile, an alliance, a side or a wall (both diagrams print it). */
    @Test
    public void noTitleUsesWordsThatAreOnlyTrueForRed() {
        Pattern tile = Pattern.compile("\\b[A-F][1-6]\\b");
        for (AutoRoute r : RouteCatalog.all()) {
            String t = r.title();
            assertFalse(r.id() + ": " + t, tile.matcher(t).find());
            for (String word : new String[] {"Red ", "red ", "left", "right", "rear", "audience", "Audience"}) {
                assertFalse(r.id() + " says '" + word + "': " + t, t.contains(word));
            }
        }
    }

    /** Step notes are written in RED words: only the RED tooltip carries them. */
    @Test
    public void theBlueTooltipsLeaveOutTheRedWordsOfTheNotes() {
        AutoRoute route = RouteCatalog.byId("partner_b6_red_flower_tip_park");
        String note = route.step(0).note();
        assertFalse(note.isEmpty());
        assertTrue(RouteSvgRenderer.renderDebug(route, Alliance.RED).contains(SvgWriter.esc(note)));
        assertFalse(RouteSvgRenderer.renderDebug(route, Alliance.BLUE).contains(SvgWriter.esc(note)));
    }

    /** The gallery page names both tiles and says how to read the words for BLUE. */
    @Test
    public void theGalleryNamesBothTilesAndSaysHowToReadTheRedWordsForBlue() {
        String html = RouteGallery.debugIndexHtml(RouteCatalog.all());
        assertFalse("a blue robot does not always start at the top", html.contains("so a blue robot starts at the top"));
        assertTrue(html.contains("a RED start on the audience wall (the bottom of the picture) becomes a BLUE start on the rear wall"));
        for (AutoRoute red : RouteCatalog.all()) {
            AutoRoute blue = red.forAlliance(Alliance.BLUE);
            assertTrue(red.id(), html.contains("<td>RED " + tileOf(red) + ", BLUE " + tileOf(blue) + "</td>"));
            assertTrue(red.id(), html.contains("start tile " + tileOf(red) + " is " + tileOf(blue) + " for BLUE"));
        }
        assertEquals("one key per route", RouteCatalog.all().size(), html.split("class=\"readingkey", -1).length - 1);
    }
}
