package org.firstinspires.ftc.teamcode.autoshoot.render;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayInputStream;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.List;

import javax.xml.parsers.DocumentBuilderFactory;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.autoshoot.routes.Issue;
import org.firstinspires.ftc.teamcode.autoshoot.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.autoshoot.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.autoshoot.routes.StartPoseSearch;
import org.firstinspires.ftc.teamcode.autoshoot.routes.TimingModel;
import org.firstinspires.ftc.teamcode.autoshoot.routes.Wall;
import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.NodeList;

/** Tests the optional start strips (rule G304) drawn along the own walls, under the route. */
public class RouteSvgStartBandsTest {
    private static final double S = BioBuzzConstants.Auto.RENDER_FIELD_SCALE_PX_PER_IN;
    private static final double SIZE = BioBuzzConstants.Field.SIZE_IN;
    private static final double FIELD_PX = SIZE * S;
    private static final double X0 = (BioBuzzConstants.Auto.RENDER_CANVAS_PX - FIELD_PX) / 2.0;
    private static final double Y_BOTTOM = BioBuzzConstants.Auto.RENDER_FIELD_TOP_PX + FIELD_PX;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    private static Document parse(String svg) throws Exception {
        DocumentBuilderFactory f = DocumentBuilderFactory.newInstance();
        f.setNamespaceAware(true);
        return f.newDocumentBuilder().parse(new ByteArrayInputStream(svg.getBytes(Charset.forName("UTF-8"))));
    }

    private static List<Element> bands(Document d) {
        List<Element> out = new ArrayList<Element>();
        NodeList nl = d.getElementsByTagName("rect");
        for (int i = 0; i < nl.getLength(); i++) {
            Element e = (Element) nl.item(i);
            if ("start-band".equals(e.getAttribute("class"))) {
                out.add(e);
            }
        }
        return out;
    }

    private static Element byId(Document d, String id) {
        NodeList nl = d.getElementsByTagName("*");
        for (int i = 0; i < nl.getLength(); i++) {
            Element e = (Element) nl.item(i);
            if (id.equals(e.getAttribute("id"))) {
                return e;
            }
        }
        return null;
    }

    private static String render(AutoRoute route, Alliance alliance, boolean bands) {
        AutoRoute own = route.forAlliance(alliance);
        List<Issue> issues = new RouteValidator().validate(own);
        return RouteSvgRenderer.render(route, alliance, issues, new TimingModel(), bands);
    }

    private static AutoRoute onTheAudienceWall() {
        return RouteCatalog.byId(RouteCatalog.WALL_SHOOT_PARK);
    }

    /** Route that starts on the red wall facing it; the FLOWER and the LOADING ZONE are the gaps between its three stretches. */
    private static AutoRoute onTheRedWall() {
        return AutoRoute.builder("red_wall").start(FRONT, 70.27, 180).waitSeconds(1).build();
    }

    /**
     * Situation: a route drawn with and without the strips.
     * Expected: the default (and false) has no {@code start-bands}; true gives valid XML that holds them.
     */
    @Test
    public void theStretchesAreDrawnOnlyWhenAskedFor() throws Exception {
        AutoRoute route = onTheAudienceWall();
        String plain = RouteSvgRenderer.render(route, Alliance.RED);
        assertFalse(plain.contains("start-band"));
        assertEquals("false is the default drawing", plain, RouteSvgRenderer.render(route, Alliance.RED, new RouteValidator().validate(route), new TimingModel(), false));
        String with = render(route, Alliance.RED, true);
        assertTrue(with.contains("id=\"start-bands\""));
        Document d = parse(with);
        assertNotNull(byId(d, "start-bands"));
        assertTrue(bands(d).size() >= 3);
        assertTrue("the gallery draws them (see RENDER_GALLERY_SHOWS_START_BANDS and GalleryStartWordsTest)", BioBuzzConstants.Auto.RENDER_GALLERY_SHOWS_START_BANDS);
    }

    private static double d(Element e, String attr) {
        return Double.parseDouble(e.getAttribute(attr));
    }

    /**
     * Situation: the audience-wall route for RED.
     * Expected: strips only on the red, audience and rear walls, at the StartPoseSearch stretch, scale and thickness.
     */
    @Test
    public void theStripsAreOnTheOwnWallsWhereTheSearchSaysAndOnlyThere() throws Exception {
        AutoRoute route = onTheAudienceWall();
        Document doc = parse(render(route, Alliance.RED, true));
        List<StartPoseSearch.Interval> expected = StartPoseSearch.legalIntervals(Alliance.RED, route.startPose().headingDegrees());
        List<Element> got = bands(doc);
        assertEquals(expected.size(), got.size());
        double thick = BioBuzzConstants.Auto.RENDER_START_BAND_THICKNESS_IN * S;
        for (int i = 0; i < got.size(); i++) {
            Element e = got.get(i);
            StartPoseSearch.Interval want = expected.get(i);
            assertEquals(want.wall.name(), e.getAttribute("data-wall"));
            assertEquals(want.fromIn, d(e, "data-from"), 0.01);
            assertEquals(want.toIn, d(e, "data-to"), 0.01);
            assertFalse("never on the blue wall", e.getAttribute("data-wall").equals("BLUE"));
            switch (want.wall) {
                case RED:
                    assertEquals(X0, d(e, "x"), 0.05);  // the left edge of the field
                    assertEquals(thick, d(e, "width"), 0.05);
                    assertEquals((want.toIn - want.fromIn) * S, d(e, "height"), 0.1);
                    assertEquals(Y_BOTTOM - want.toIn * S, d(e, "y"), 0.1);
                    break;
                case AUDIENCE:
                    assertEquals(Y_BOTTOM - thick, d(e, "y"), 0.05);
                    assertEquals(thick, d(e, "height"), 0.05);
                    assertEquals((want.toIn - want.fromIn) * S, d(e, "width"), 0.1);
                    assertEquals(X0 + want.fromIn * S, d(e, "x"), 0.1);
                    break;
                default:  // rear wall = top of the field
                    assertEquals(BioBuzzConstants.Auto.RENDER_FIELD_TOP_PX, d(e, "y"), 0.05);
                    assertEquals(X0 + want.fromIn * S, d(e, "x"), 0.1);
                    assertEquals((want.toIn - want.fromIn) * S, d(e, "width"), 0.1);
                    break;
            }
            assertEquals(RouteSvgRenderer.inkFor(Alliance.RED), e.getAttribute("fill"));
        }
        boolean red = false;
        boolean audience = false;
        boolean rear = false;
        for (Element e : got) {
            red |= e.getAttribute("data-wall").equals("RED");
            audience |= e.getAttribute("data-wall").equals("AUDIENCE");
            rear |= e.getAttribute("data-wall").equals("REAR");
        }
        assertTrue(red && audience && rear);
    }

    /**
     * Situation: a start on the red wall facing it.
     * Expected: three strips; the gaps are the FLOWER (bracket, robot width) and the LOADING ZONE (robot width).
     */
    @Test
    public void theGapsAreTheFlowerAndTheLoadingZone() throws Exception {
        Document doc = parse(render(onTheRedWall(), Alliance.RED, true));
        List<Element> onRed = new ArrayList<Element>();
        for (Element e : bands(doc)) {
            if (e.getAttribute("data-wall").equals("RED")) {
                onRed.add(e);
            }
        }
        assertEquals(3, onRed.size());
        double half = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
        for (Element e : onRed) {
            double from = d(e, "data-from");
            double to = d(e, "data-to");
            // Robot width centered on a stretch end must not reach the zone or the FLOWER bracket; 0.01 in = rounding slack.
            assertTrue(from + "-" + to, to + half <= BioBuzzConstants.Auto.RED_LOADING_ZONE_Y_MIN_IN + 0.01 || from - half >= BioBuzzConstants.Auto.RED_LOADING_ZONE_Y_MAX_IN - 0.01);
            double flowerY = BioBuzzConstants.Field.FLOWER_CENTERS_IN[0][1];
            double bracket = BioBuzzConstants.Field.FLOWER_BRACKET_ALONG_WALL_IN / 2.0;
            assertTrue(from + "-" + to, to + half <= flowerY - bracket + 0.01 || from - half >= flowerY + bracket - 0.01);
        }
    }

    /**
     * Situation: the BLUE drawing of the same route.
     * Expected: strips only on the blue, audience and rear walls, each a half turn of a red strip.
     */
    @Test
    public void theBlueDrawingHasTheHalfTurnedStripsOnTheBlueWalls() throws Exception {
        AutoRoute route = onTheAudienceWall();
        Document blue = parse(render(route, Alliance.BLUE, true));
        for (Element e : bands(blue)) {
            assertFalse("never on the red wall", e.getAttribute("data-wall").equals("RED"));
        }
        Document red = parse(render(route, Alliance.RED, true));
        List<Element> redBands = bands(red);
        List<Element> blueBands = bands(blue);
        assertEquals(redBands.size(), blueBands.size());
        for (Element r : redBands) {
            Wall w = Wall.valueOf(r.getAttribute("data-wall"));
            String turned = w == Wall.RED ? "BLUE" : w == Wall.AUDIENCE ? "REAR" : "AUDIENCE";
            boolean found = false;
            for (Element b : blueBands) {
                found |= b.getAttribute("data-wall").equals(turned) && Math.abs(d(b, "data-from") - (SIZE - d(r, "data-to"))) < 0.02
                        && Math.abs(d(b, "data-to") - (SIZE - d(r, "data-from"))) < 0.02;
            }
            assertTrue("no blue strip is the half turn of " + w + " " + r.getAttribute("data-from") + " to " + r.getAttribute("data-to"), found);
        }
    }

    /**
     * Situation: the drawing with strips.
     * Expected: strips come before the route (footprints draw on top); a legal start lies inside its audience-wall strip.
     */
    @Test
    public void theStartFootprintIsDrawnOnTopOfTheStrips() throws Exception {
        AutoRoute route = onTheAudienceWall();
        String svg = render(route, Alliance.RED, true);
        assertTrue(svg.indexOf("id=\"start-bands\"") < svg.indexOf("id=\"route\""));
        assertTrue(svg.indexOf("id=\"start-bands\"") < svg.indexOf("id=\"start-footprint\""));
        Pose2 start = route.startPose();
        boolean standsOnAStrip = false;
        for (Element e : bands(parse(svg))) {
            standsOnAStrip |= e.getAttribute("data-wall").equals("AUDIENCE") && d(e, "data-from") <= start.x && start.x <= d(e, "data-to");
        }
        assertTrue("the start (" + start + ") is inside a legal stretch of the audience wall", standsOnAStrip);
    }

    /**
     * Situation: every catalog route, both alliances.
     * Expected: the strips depend on the start heading only, so each picture renders with strips.
     */
    @Test
    public void everyCatalogRouteRendersWithTheStripsForBothAlliances() throws Exception {
        for (AutoRoute route : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                Document d = parse(render(route, a, true));
                assertTrue(route.id() + " " + a, bands(d).size() >= 2);
                assertNotNull(route.id() + " " + a, byId(d, "start-footprint"));
            }
        }
    }
}
