package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.RouteGalleryTest.rowValue;
import static org.firstinspires.ftc.teamcode.logic.render.RouteGalleryTest.section;
import static org.firstinspires.ftc.teamcode.logic.render.RouteGalleryTest.simple;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.all;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.parse;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.withClass;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FirstTip;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;

/** Programmer page: first tip, tip arithmetic, give-up words, steps and findings of each route. */
public class RouteGalleryTipsTest {
    // ---- who shoots the first tip, and the tip arithmetic ------------------------------------------------

    /** A partner route that waits at the rear wall for the partner's tip and then fires 4 POLLEN at the rear cell. */
    private static AutoRoute partnerRoute() {
        return AutoRoute.builder("partner_rear").title("Partner tips first").description("d").startTile("C6")
                .start(61.0, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90).partnerTipsFirst().waitForTip(20).shootUp(61.0, 130.0, 90, 4).build();
    }

    /** The catalog plus the routes removed on 2026-12-04 (two refused ones, a solver-posed volley), for tests that need those cases. */
    static List<AutoRoute> catalogAndRemoved() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>(RouteCatalog.all());
        routes.add(RemovedRoutes.redB1());
        routes.add(RemovedRoutes.redC1());
        routes.add(RemovedRoutes.wallShootPark());
        routes.add(RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE));
        return routes;
    }

    /** The catalog plus a test partner route and a plain one-volley SELF route (the catalog has none since 2026-12-16). */
    private static List<AutoRoute> catalogAndPartner() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>(RouteCatalog.all());
        routes.add(partnerRoute());
        routes.add(RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE));
        return routes;
    }

    @Test
    public void everyRouteShowsItsFirstTipAssumptionInTheSummaryAndInItsOwnSection() throws Exception {
        List<AutoRoute> routes = catalogAndPartner();
        Document page = parse(RouteGallery.debugIndexHtml(routes));
        List<Element> rows = withClass(page, "tr", "summary-row");
        assertEquals(routes.size(), rows.size());
        for (int i = 0; i < routes.size(); i++) {
            AutoRoute r = routes.get(i);
            assertEquals(r.id(), r.firstTipSummary(), rowValue(section(page, r.id()), "First tip"));
            assertTrue(r.id() + " summary row: " + rows.get(i).getTextContent(), rows.get(i).getTextContent().contains(r.firstTipSummary()));
        }
        assertEquals("we shoot the first tip", rowValue(section(page, RemovedRoutes.GARDEN_THREE), "First tip"));
        assertEquals("partner tips first, assumed at 12.0 s", rowValue(section(page, "partner_rear"), "First tip"));
    }

    @Test
    public void aPartnerRoutesPointsAreOursAndThePartnersTipIsShownSeparately() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndPartner()));
        Element partner = section(page, "partner_rear");
        // the robot ends off the rear wall (LEAVE 3) and tips nothing itself
        assertEquals("3 = LEAVE 3 + PARK 0 + our HIVE TIP 0", rowValue(partner, "Our AUTO points"));
        assertEquals("+20 for the alliance at 12.0 s: an assumption, shown here and NOT counted in our points",
                rowValue(partner, "Assumed partner tip"));
        assertEquals("0", rowValue(partner, "Our HIVE TIPs"));
        assertFalse(section(page, RemovedRoutes.GARDEN_THREE).getTextContent().contains("Assumed partner tip"));
        // if our own volley tips first, the row says the partner is not needed
        AutoRoute early = AutoRoute.builder("early").title("Early").description("d").startTile("C1").start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90)
                .partnerTipsFirst().shootUp(4).build();
        String voided = rowValue(section(parse(RouteGallery.debugIndexHtml(Collections.singletonList(early))), "early"), "Assumed partner tip");
        assertTrue(voided, voided.startsWith("none:"));
    }

    @Test
    public void everyPartnerRouteShowsTheLatestPartnerTipThatStillWorksAndOtherRoutesDoNot() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndPartner()));
        Element partner = section(page, "partner_rear");
        String slack = rowValue(partner, "Latest partner tip that works");
        // the wait gives up at 20 s and the camera needs the settle time after the tip: 19.5 s, 7.5 s of slack
        assertTrue(slack, slack.startsWith("19.5 s is the latest partner tip the route can still use (the real limit: tell the partner 19.2 s at the"
                + " latest, a little sooner for the camera's frame timing), 7.5 s of slack after the assumed 12.0 s."));
        assertTrue(slack, slack.contains("skips the volleys that need the tip"));
        boolean inSummary = false;
        for (Element row : withClass(page, "tr", "summary-row")) {
            if (row.getAttribute("data-route").equals("partner_rear")) {
                inSummary = row.getTextContent().contains("latest tip that works: 19.5 s");
            }
        }
        assertTrue("the summary row of the partner route carries the latest tip", inSummary);
        assertFalse(section(page, RemovedRoutes.GARDEN_THREE).getTextContent().contains("Latest partner tip"));
        // partner routes: this test's own and the catalog's partnerTipsFirst() routes
        Set<String> partnerIds = new HashSet<String>();
        partnerIds.add("partner_rear");
        for (AutoRoute r : RouteCatalog.all()) {
            if (r.firstTip() == FirstTip.PARTNER) {
                partnerIds.add(r.id());
            }
        }
        for (Element row : withClass(page, "tr", "summary-row")) {
            if (!partnerIds.contains(row.getAttribute("data-route"))) {
                assertFalse(row.getTextContent(), row.getTextContent().contains("latest tip that works"));
            }
        }
    }

    @Test
    public void everyPartnerRouteOfTheCatalogShowsItsSlackInTheGallery() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(RouteCatalog.all()));
        for (AutoRoute r : RouteCatalog.all()) {
            boolean hasRow = section(page, r.id()).getTextContent().contains("Latest partner tip that works");
            assertEquals(r.id(), r.firstTip() == FirstTip.PARTNER, hasRow);
        }
    }

    @Test
    public void theSlackTextSaysWhenARouteHasLittleOrNoSlackOrDoesNotDependOnThePartner() throws Exception {
        AutoRoute tight = AutoRoute.builder("tight").title("t").description("d").startTile("C6").start(61.0, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90)
                .partnerTipsFirst().waitForTip(13).shootUp(61.0, 130.0, 90, 4).build();
        AutoRoute broken = AutoRoute.builder("broken").title("t").description("d").startTile("C6").start(61.0, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90)
                .partnerTipsFirst().waitForTip(10).shootUp(61.0, 130.0, 90, 4).build();
        AutoRoute free = AutoRoute.builder("free").title("t").description("d").startTile("C6").start(61.0, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90)
                .partnerTipsFirst().driveConstant(61.0, 120, 90).build();
        Document page = parse(RouteGallery.debugIndexHtml(Arrays.asList(tight, broken, free)));
        String tightText = rowValue(section(page, "tight"), "Latest partner tip that works");
        assertTrue(tightText, tightText.contains("0.5 s of slack"));
        assertTrue(tightText, tightText.contains("less than 3.0 s"));
        String brokenText = rowValue(section(page, "broken"), "Latest partner tip that works");
        assertTrue(brokenText, brokenText.contains("2.5 s BEFORE the assumed 12.0 s"));
        assertTrue(brokenText, brokenText.contains("does not work with the assumed tip time"));
        String freeText = rowValue(section(page, "free"), "Latest partner tip that works");
        assertTrue(freeText, freeText.startsWith("any time"));
    }

    @Test
    public void aWaitForTipStepSaysThatTheCameraDecidesAndHowLateItMayGiveUp() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndPartner()));
        List<Element> notes = withClass(section(page, "partner_rear"), "div", "waitnote");
        assertEquals(1, notes.size());
        String text = notes.get(0).getTextContent();
        assertTrue(text, text.contains("after the camera has SEEN the HIVE tipped, never at a time"));
        assertTrue(text, text.contains("stops waiting at 20.0 s on the route clock"));
        assertTrue(text, text.contains("may wait until"));
        assertEquals(0, withClass(section(page, RemovedRoutes.GARDEN_THREE), "div", "waitnote").size());
    }

    @Test
    public void theTipArithmeticIsWorkedOutInPlainWordsPerVolley() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndPartner()));
        // the rule, once at the top of the page (FIRST's figures)
        String rule = "";
        for (Element p : all(page, "p")) {
            if (p.getTextContent().contains("A HIVE cell tips when")) {
                rule = p.getTextContent();
            }
        }
        assertTrue("the rule is explained on the page: " + rule, rule.contains("A HIVE cell tips when its POLLEN plus 5/3 POLLEN for every NECTAR add up to 8 POLLEN-equivalents"));
        assertTrue(rule, rule.contains("the FIRST tip needs only 3 POLLEN"));
        assertTrue(rule, rule.contains("each LATER tip needs 8 POLLEN"));
        assertTrue(rule, rule.contains("our pre-loads are the first tip: 3 of the 4 tip it"));
        assertTrue(rule, rule.contains("the partner's launches count for it"));
        assertTrue(rule, rule.contains("SEEN the tipped cell steady for 0.5 s, never because a time has passed"));
        assertFalse("the old team figure is gone", rule.contains("5 NECTAR, or 8 POLLEN"));
        // our pre-loads are the first tip: 3 NECTAR + the 3rd POLLEN, the 4th is the spare
        List<Element> garden = withClass(section(page, RemovedRoutes.GARDEN_THREE), "li", "tipline");
        assertEquals(1, garden.size());
        assertEquals("Step 2: the UP cell holds 3 NECTAR and 0 POLLEN of ours; this volley fires up to 4: 3 NECTAR x 5/3 + 3 POLLEN = 8 POLLEN-equivalents,"
                + " the 8 that tip a cell, so the HIVE tips on POLLEN 3 of the 4 and the camera stops the volley, but only about 0.85 s after the tip, so the next 1 POLLEN"
                + " is probably launched into the cell while it swings down and is spent; none stays in the robot as a spare (the spare makes the tip"
                + " reliable; it is not a POLLEN to carry on).",
                garden.get(0).getTextContent());
        // partner routes: the partner's tip, then our volley into the empty cell that came up
        List<Element> partner = withClass(section(page, "partner_rear"), "li", "tipline");
        assertEquals(2, partner.size());
        String partnerTip = partner.get(0).getTextContent();
        assertTrue(partnerTip, partnerTip.contains("partner's assumed tip at 12.0 s"));
        assertTrue(partnerTip, partnerTip.contains("the REAR cell comes up with no NECTAR"));
        assertTrue(partnerTip, partnerTip.contains("our robot needs 8 POLLEN there for the next tip (plan 8: no spare for an empty cell)"));
        assertTrue(partnerTip, partnerTip.contains("The robot sees it confirmed 0.5 s after the tip, at 12.5 s."));
        assertTrue(partner.get(1).getTextContent(), partner.get(1).getTextContent().contains("0 NECTAR and 0 POLLEN"));
        assertTrue(partner.get(1).getTextContent(), partner.get(1).getTextContent().contains("0 NECTAR x 5/3 + 4 POLLEN = 4 POLLEN-equivalents, short of the 8 that tip a cell, so no tip yet"));
        assertTrue(withClass(section(page, "red_leave_park"), "li", "tipline").get(0).getTextContent().contains("launches no POLLEN"));
        // two POLLEN do not tip the first HIVE (3 NECTAR + 2 POLLEN = 7 POLLEN-equivalents, one short)
        AutoRoute two = AutoRoute.builder("two").title("Two").description("d").startTile("C1").start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(2).build();
        String text = withClass(section(parse(RouteGallery.debugIndexHtml(Collections.singletonList(two))), "two"), "li", "tipline").get(0)
                .getTextContent();
        assertTrue(text, text.contains("3 NECTAR x 5/3 + 2 POLLEN = 7 POLLEN-equivalents, short of the 8 that tip a cell, so no tip yet (1 more POLLEN"));
    }

    @Test
    public void theTimedVolleysOfTheOldOpModesAreWorkedOutAsOnesThatCannotStop() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndRemoved()));
        String b1 = withClass(section(page, "red_b1"), "li", "tipline").get(0).getTextContent();
        assertTrue(b1, b1.contains("so the HIVE tips on POLLEN 3 of the 4; this volley is TIMED and cannot stop, so the last 1 goes into a cell that is already tipping down."));
        assertFalse(b1, b1.contains("stays in the robot"));
        // a camera-gated volley stops only after the camera has seen the tip, so the spare is probably spent
        String wall = withClass(section(page, "wall_shoot_park"), "li", "tipline").get(0).getTextContent();
        assertTrue(wall, wall.contains("the camera stops the volley, but only about 0.85 s after the tip, so the next 1 POLLEN is probably launched into the cell while it swings down"));
        assertFalse(wall, wall.contains("stays in the robot as the spare"));
    }

    @Test
    public void theSpareOfEveryRouteIsSaidInWordsAndNoSpareIsSaidLoudly() throws Exception {
        AutoRoute exact = AutoRoute.builder("exact").title("Exact").description("d").startTile("C1")
                .start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(3).build();
        AutoRoute none = AutoRoute.builder("none").title("None").description("d").startTile("C1")
                .start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(2).build();
        Document page = parse(RouteGallery.debugIndexHtml(Arrays.asList(exact, none)));
        String tight = rowValue(section(page, "exact"), "Our HIVE TIPs");
        assertTrue(tight, tight.contains("NO spare: exactly the minimum into a cell with NECTAR, which may not tip"));
        // the validator warns too (planning-margin rule)
        String findings = section(page, "exact").getTextContent();
        assertTrue(findings, findings.contains("plan a spare POLLEN for a cell that holds NECTAR"));
        assertTrue(findings, findings.contains("Plan 4 POLLEN"));
        assertEquals("0", rowValue(section(page, "none"), "Our HIVE TIPs"));
        Document catalog = parse(RouteGallery.debugIndexHtml(catalogAndRemoved()));
        assertTrue(rowValue(section(catalog, "wall_shoot_park"), "Our HIVE TIPs").contains("1 POLLEN to spare"));
    }

    @Test
    public void theEndsRowSaysWhyLeaveIsLostWhenTheRobotParksTouchingTheWall() throws Exception {
        // QA21: a robot that parks in the LOADING ZONE touching the wall keeps its PARK but loses its LEAVE
        double rear = BioBuzzConstants.Robot.REAR_EXTENT_IN;
        AutoRoute touching = AutoRoute.builder("touching").title("T").description("d").startTile("A3").start(BioBuzzConstants.Robot.FRONT_EXTENT_IN, 70.2702, 180)
                .driveLinear(rear, 106.0, 0).park(rear, 106.0, 0).build();
        AutoRoute off = AutoRoute.builder("off").title("O").description("d").startTile("A3").start(BioBuzzConstants.Robot.FRONT_EXTENT_IN, 70.2702, 180)
                .driveLinear(rear + 2.0, 106.0, 0).park(rear + 2.0, 106.0, 0).build();
        Document page = parse(RouteGallery.debugIndexHtml(Arrays.asList(touching, off)));
        String lost = rowValue(section(page, "touching"), "Ends");
        assertTrue(lost, lost.startsWith("LEAVE no (the robot ends 0.00 in from the red wall (x = 0)"));
        assertTrue(lost, lost.contains("touching any wall loses it, the one in the LOADING ZONE too: QA21"));
        assertTrue(lost, lost.contains("PARK yes"));
        assertEquals("5 = LEAVE 0 + PARK 5 + our HIVE TIP 0", rowValue(section(page, "touching"), "Our AUTO points"));
        // the same park 2 in off the wall keeps both, and says nothing about QA21
        String kept = rowValue(section(page, "off"), "Ends");
        assertTrue(kept, kept.startsWith("LEAVE yes, PARK yes"));
        assertFalse(kept, kept.contains("QA21"));
        assertEquals("8 = LEAVE 3 + PARK 5 + our HIVE TIP 0", rowValue(section(page, "off"), "Our AUTO points"));
        assertTrue(section(page, "touching").getTextContent().contains("LEAVE needs the robot off every wall at the end"));
    }

    @Test
    public void aRouteThatDependsOnATipSaysWhatItDoesWhenTheTipIsNeverConfirmed() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndPartner()));
        String text = rowValue(section(page, "partner_rear"), "If the tip is never confirmed");
        // the wait gives up at 20 s, the volley is left out, the robot stays put: no LEAVE, no PARK
        assertTrue(text, text.startsWith("the robot waits until 20.0 s, leaves 1 volley out (no camera, no shot) and carries on: it ends at "));
        assertTrue(text, text.contains("after 20.0 s with LEAVE no, PARK no: 0 points"));
        assertFalse(section(page, RemovedRoutes.GARDEN_THREE).getTextContent().contains("If the tip is never confirmed"));
        assertFalse(section(page, "red_leave_park").getTextContent().contains("If the tip is never confirmed"));
        // a safe drive off the wall after the volley keeps LEAVE and says so
        AutoRoute safe = AutoRoute.builder("safe").title("Safe").description("d").startTile("C6")
                .start(61.0, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90).partnerTipsFirst().waitForTip(20)
                .shootUp(61.0, 130.0, 90, 4).driveConstant(61.0, 112.0, 90).build();
        String kept = rowValue(section(parse(RouteGallery.debugIndexHtml(Collections.singletonList(safe))), "safe"), "If the tip is never confirmed");
        assertTrue(kept, kept.contains("with LEAVE yes, PARK no: 3 points"));
    }

    @Test
    public void aVolleyThatWaitsForTheCameraToConfirmOurOwnTipSaysSo() throws Exception {
        // two volleys from one pose: the second goes into the cell that came up with OUR tip and waits for the camera to see it steady
        AutoRoute two = AutoRoute.builder("two").title("Two").description("d").startTile("C1").start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90)
                .shootUp(58, 30, -90, 3).shootSide(Side.REAR, 58, 30, -90, 2).build();
        Document page = parse(RouteGallery.debugIndexHtml(Collections.singletonList(two)));
        List<Element> notes = withClass(section(page, "two"), "div", "confirmnote");
        assertEquals(1, notes.size());
        // the tip lands 0.5 s after the 3rd POLLEN leaves and is confirmed 0.5 s later: the robot waits 1.0 s
        assertTrue(notes.get(0).getTextContent(), notes.get(0).getTextContent().contains("stands here for 1.0 s until its camera has seen the cell that came up with its own tip steady"));
        assertTrue(notes.get(0).getTextContent(), notes.get(0).getTextContent().contains("never because a time has passed"));
        assertEquals(0, withClass(section(parse(RouteGallery.debugIndexHtml(catalogAndPartner())), RemovedRoutes.GARDEN_THREE), "div", "confirmnote").size());
    }

    @Test
    public void everyStepIsListedWithItsNote() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(RouteCatalog.all()));
        for (AutoRoute r : RouteCatalog.all()) {
            List<Element> steps = withClass(section(page, r.id()), "li", "step");
            assertEquals(r.id(), r.size(), steps.size());
            for (int i = 0; i < steps.size(); i++) {
                assertEquals(r.step(i).kind().name(), steps.get(i).getAttribute("data-kind"));
                if (!r.step(i).note().isEmpty()) {
                    assertTrue(r.id() + " step " + (i + 1), steps.get(i).getTextContent().contains(r.step(i).note()));
                }
            }
        }
    }

    @Test
    public void findingsAreListedWithTheirSeverityAndCleanRoutesSayOk() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndRemoved()));
        Element b1 = section(page, "red_b1");
        List<Element> issues = withClass(b1, "li", "issue");
        // its old start y 9.2 is more than the 8.639 in to the front edge (wedge tips): the start itself is legal now
        assertEquals("4 ERRORs and 2 WARNs (one WARN is the timed volley's 4th POLLEN)", 6, issues.size());
        int errors = 0;
        for (Element i : issues) {
            errors += i.getAttribute("data-severity").equals("ERROR") ? 1 : 0;
            assertTrue(i.getTextContent(), i.getTextContent().contains("step "));
        }
        assertEquals(4, errors);
        assertTrue("one shared list when red and blue agree", b1.getTextContent().contains("Same for RED and BLUE."));
        // wall_shoot_park has no ERROR; its one finding is the WARN that the spare is probably spent
        Element demo = section(page, "wall_shoot_park");
        assertEquals(0, withClass(demo, "li", "ok").size());
        assertEquals(1, withClass(demo, "li", "issue").size());
        assertEquals("WARN", withClass(demo, "li", "issue").get(0).getAttribute("data-severity"));
        AutoRoute clean = AutoRoute.builder("clean").title("Clean").description("d").startTile("B1").start(30, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90)
                .driveConstant(30, 60, -90).build();
        Element ok = section(parse(RouteGallery.debugIndexHtml(Collections.singletonList(clean))), "clean");
        assertEquals(1, withClass(ok, "li", "ok").size());
        assertEquals(0, withClass(ok, "li", "error").size());
    }

    @Test
    public void thePageIsSelfContainedAndFollowsTheReadersColourScheme() throws Exception {
        String html = RouteGallery.debugIndexHtml(RouteCatalog.all());
        assertTrue(html.contains("@media (prefers-color-scheme: dark)"));
        assertTrue(html.contains("color-scheme: light dark"));
        assertTrue(html.contains("var(--bg)"));
        assertTrue("the page uses the same inks as the diagrams", html.contains("--red: " + AutoPlanning.Diagram.RENDER_INK_RED)
                && html.contains("--blue: " + AutoPlanning.Diagram.RENDER_INK_BLUE));
        assertFalse("no scripts", html.contains("<script"));
        assertFalse("nothing is fetched from the internet", html.contains("http://") || html.contains("https://") || html.contains("//cdn"));
        assertFalse("no @import", html.contains("@import"));
        Document page = parse(html);
        assertEquals(1, all(page, "style").size());
        assertEquals(0, all(page, "link").size());
        assertEquals("charset and viewport meta", 2, all(page, "meta").size());
        // the only images are the route diagrams, next to the page (never absolute paths)
        for (Element img : all(page, "img")) {
            assertTrue(img.getAttribute("src"), img.getAttribute("src").matches("[A-Za-z0-9_-]+_(red|blue)\\.svg"));
        }
    }

    @Test
    public void markupInATitleOrNoteCannotBreakThePage() throws Exception {
        AutoRoute odd = AutoRoute.builder("odd").title("A & B <fast> \"auto\"").description("<b>x</b> & y").startTile("C1")
                .start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).waitSeconds(1).note("1 < 2 & 3 > 2").build();
        Document page = parse(RouteGallery.debugIndexHtml(Collections.singletonList(odd)));
        Element s = section(page, "odd");
        assertEquals("Route 1: A & B <fast> \"auto\"", all(s, "h2").get(0).getTextContent());
        assertEquals("A & B <fast> \"auto\"", withClass(s, "p", "fulltitle").get(0).getTextContent());
        assertTrue(s.getTextContent().contains("<b>x</b> & y"));
        assertTrue(s.getTextContent().contains("1 < 2 & 3 > 2"));
        assertEquals(0, all(s, "b").size());
    }

    @Test
    public void aGalleryOfOneRouteAndOfNoneStillWorks() throws Exception {
        assertEquals(1, withClass(parse(RouteGallery.debugIndexHtml(Collections.singletonList(simple("one", "One")))), "section", "route").size());
        Map<String, String> none = RouteGallery.build(Collections.<AutoRoute>emptyList());
        assertEquals(Collections.singleton("index.html"), none.keySet());
        assertEquals(0, withClass(parse(none.get("index.html")), "section", "route").size());
    }
}
