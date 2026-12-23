package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.FIELD;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.PRINT;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.PRINT_TEXT;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.badgeCircle;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.badges;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.both;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.check;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.fieldRect;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.inherited;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.isInside;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.join;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.key;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.robots;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.texts;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.viewBox;
import org.firstinspires.ftc.teamcode.logic.render.PrintPictures.TextBox;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.all;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.byId;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.hasClass;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.num;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.withClass;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;

/** Print pictures: no programmer text, readable words, header, legend and step list match the drawing. */
public class RouteSvgPrintWordsTest {
    // ---- no programmer text ------------------------------------------------------------------------

    private static final Pattern RULE_CODE = Pattern.compile("\\b(G|QA)\\d{2,3}\\b");

    /** No findings, rule codes, caveats, start strips, route ids or step labels on the field. */
    @Test
    public void thePrintStyleShowsNoProgrammerText() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                String svg = PRINT_TEXT.get(key(r, a));
                Document d = PRINT.get(key(r, a));
                String who = key(r, a);
                assertFalse(who + ": amber", svg.toLowerCase(Locale.ROOT).contains("#f9a825"));
                for (String cls : new String[] {"issue-mark", "issue-line", "start-band", "start-band-label", "step-label", "wiggle-label", "clock"}) {
                    assertTrue(who + ": " + cls, withClass(d, "*", cls).isEmpty());
                }
                for (String id : new String[] {"subtitle", "footer", "footer-metrics", "footer-pollen", "opponent-label", "opponent-side", "issue-marks",
                        "start-bands", "step-labels"}) {
                    assertNull(who + ": #" + id, byId(d, id));
                }
                for (TextBox t : texts(d)) {
                    String text = t.text;
                    for (String word : new String[] {"WARN", "ERROR", "Validator", "validator", "placeholder", "finding", "solver", "nominal", r.id()}) {
                        assertFalse(who + ": '" + text + "' says " + word, text.contains(word));
                    }
                    assertFalse(who + ": '" + text + "' has a rule code", RULE_CODE.matcher(text).find());
                }
                assertFalse(who + ": desc", RULE_CODE.matcher(byId(d, "svg-desc").getTextContent()).find());
            }
        }
    }

    // ---- words drawn once, readable sizes ----------------------------------------------------------

    /** No field word is drawn twice and no text has a stroke (copied PDF text stays readable). */
    @Test
    public void everyFieldWordIsDrawnOnce() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                Document d = e.getValue();
                String who = style.getKey() + " " + e.getKey();
                Set<String> seen = new LinkedHashSet<String>();
                for (String group : new String[] {"field", "structures", "route"}) {
                    for (Element t : all(byId(d, group), "text")) {
                        if (isInside(t, byId(d, "badges"))) {
                            continue;     // step numbers: one per step
                        }
                        check(problems, who + ": '" + t.getTextContent() + "' is drawn twice", seen.add(t.getTextContent()));
                    }
                }
                for (Element t : all(d, "text")) {
                    check(problems, who + ": '" + t.getTextContent() + "' has an outline", t.getAttribute("stroke").isEmpty()
                            && t.getAttribute("paint-order").isEmpty() && !hasClass(t, "label-halo"));
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** Smallest width (in) of a field picture in the booklet (DriveTeamBooklet.MIN_FIELD_WIDTH_IN). */
    private static final double BOOKLET_MIN_FIELD_WIDTH_IN = 4.65;

    /** Every map word prints at 9 pt or more at the smallest booklet size. */
    @Test
    public void fieldWordsPrintAtNinePointsOrMore() {
        double ptPerPx = BOOKLET_MIN_FIELD_WIDTH_IN * 72.0 / RouteSvgRenderer.FIELD_VIEW_WIDTH_PX;
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Document> e : FIELD.entrySet()) {
            for (Element t : all(e.getValue(), "text")) {
                if (isInside(t, byId(e.getValue(), "badges"))) {
                    continue;
                }
                double pt = Double.parseDouble(inherited(t, "font-size")) * ptPerPx;
                check(problems, e.getKey() + ": '" + t.getTextContent() + "' prints at " + String.format(Locale.ROOT, "%.2f", pt) + " pt", pt >= 9.0);
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** Situation: steps 10 and up on the map. Expected: the same circle as steps 1-9, smaller digits that stay well inside it. */
    @Test
    public void twoDigitStepNumbersFitTheSameCircle() {
        int twoDigits = 0;
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                List<Element> badges = badges(e.getValue());
                double r = num(badgeCircle(badges.get(0)), "r");
                double oneDigitSize = num(all(badges.get(0), "text").get(0), "font-size");
                for (Element b : badges) {
                    Element t = all(b, "text").get(0);
                    double size = num(t, "font-size");
                    assertEquals(e.getKey(), r, num(badgeCircle(b), "r"), 1e-9);
                    if (t.getTextContent().length() > 1) {
                        twoDigits++;
                        assertTrue(e.getKey() + ": " + t.getTextContent(), size < oneDigitSize);
                    }
                    double wd = TextMetrics.width(t.getTextContent(), size, true);
                    assertTrue(e.getKey() + ": '" + t.getTextContent() + "' is " + wd + " px in a " + 2 * r + " px circle", wd <= 0.8 * 2 * r);
                }
            }
        }
        assertTrue("some route has 10 or more steps", twoDigits > 0);
    }

    // ---- only if no tip ---------------------------------------------------------------------------

    /** No-tip shots and legs are gray and dashed, without numbers, only on such a route. */
    @Test
    public void noTipStepsAreDrawnGrayIncludingTheShotAndTheLegOut() {
        List<String> problems = new ArrayList<String>();
        int noTipShots = 0;
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (AutoRoute r : RouteCatalog.all()) {
                int lastNoTip = -1;
                for (int i = 0; i < r.size(); i++) {
                    lastNoTip = r.giveUpOnly(i) ? i : lastNoTip;
                }
                // the first leg the no-tip run drives after its last no-tip step (route 11 skips the step right after it)
                int firstOut = lastNoTip + 1;
                RouteAnalysis giveUp = r.analyze().giveUpPlan();
                while (lastNoTip >= 0 && giveUp != null && firstOut < r.size()
                        && (giveUp.step(firstOut).path == null || giveUp.step(firstOut).path.length() < 1.0)) {
                    firstOut++;
                }
                for (Alliance a : Alliance.values()) {
                    Document d = style.getValue().get(key(r, a));
                    String who = style.getKey() + " " + key(r, a);
                    for (Element g : withClass(byId(d, "route"), "g", "shoot-pose")) {
                        boolean noTip = r.giveUpOnly(Integer.parseInt(g.getAttribute("data-step")) - 1);
                        for (Element line : withClass(g, "line", "shot")) {
                            noTipShots += noTip ? 1 : 0;
                            check(problems, who + ": shot of step " + g.getAttribute("data-step") + " is " + line.getAttribute("stroke"),
                                    line.getAttribute("stroke").equals(noTip ? RouteSvgRenderer.P_NO_TIP : RouteSvgRenderer.P_SHOT)
                                            && hasClass(line, "no-tip") == noTip);
                        }
                    }
                    // the no-tip run's own legs after its volley: the first right after it, then only later steps, no numbers of their own
                    List<Element> legOut = withClass(byId(d, "route"), "g", "no-tip-leg");
                    check(problems, who + ": " + legOut.size() + " no-tip legs out", lastNoTip >= 0 ? !legOut.isEmpty() : legOut.isEmpty());
                    check(problems, who + ": the first no-tip leg out is not step " + (firstOut + 1),
                            legOut.isEmpty() || legOut.get(0).getAttribute("data-step").equals(Integer.toString(firstOut + 1)));
                    int prev = lastNoTip + 1;
                    for (Element g : legOut) {
                        int step = Integer.parseInt(g.getAttribute("data-step"));
                        check(problems, who + ": no-tip leg out is step " + step + " after step " + prev, step > prev && step <= r.size());
                        prev = step;
                        check(problems, who + ": a number on no-tip leg " + step, all(g, "text").isEmpty() && all(g, "circle").isEmpty());
                        for (Element p : all(g, "path")) {
                            check(problems, who + ": no-tip leg out is " + p.getAttribute("stroke"), p.getAttribute("stroke").equals(RouteSvgRenderer.P_NO_TIP)
                                    && !p.getAttribute("stroke-dasharray").isEmpty());
                        }
                    }
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
        assertTrue("some route has a no-tip volley", noTipShots > 0);
    }

    // ---- header and legend -------------------------------------------------------------------------

    /** Situation: every print picture. Expected: one title line "Route N - menu name" and one info line with the facts. */
    @Test
    public void theHeaderIsOneTitleLineAndOneInfoLine() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                Document d = PRINT.get(key(r, a));
                assertEquals("Route " + RouteCatalog.menuNumber(r.id()) + " \u00b7 " + RouteStepList.printName(RouteMenuNames.of(r)),
                        byId(d, "title").getTextContent());
                String info = byId(d, "info").getTextContent();
                RouteStepList steps = RouteStepList.of(r, a);
                for (String part : new String[] {a + " alliance", "Start tile " + steps.startTile(a), "Ends: " + steps.ending(), "s of 30 s",
                        steps.points() + " AUTO points"}) {
                    assertTrue(key(r, a) + ": " + info + " lacks " + part, info.contains(part));
                }
            }
        }
    }

    /** The legend icon each drawing shows, from what the route group holds. */
    private static Set<String> drawnSymbols(Document d) {
        Element route = byId(d, "route");
        Set<String> out = new LinkedHashSet<String>();
        out.add("badge");
        out.add("robot");
        out.add("front");
        if (!withClass(route, "g", "drive-leg").isEmpty()) {
            out.add("drive");
        }
        if (!withClass(route, "path", "no-tip").isEmpty()) {
            out.add("notip");
        }
        if (!withClass(route, "polyline", "control-handle").isEmpty()) {
            out.add("handle");
        }
        if (!withClass(route, "g", "heading-preview").isEmpty()) {
            out.add("heading");
        }
        // a short move: an approach leg, or the step to the spot the shot planner picks
        if (!withClass(route, "g", "approach").isEmpty() || !withClass(route, "line", "step-to-shot").isEmpty()) {
            out.add("approach");
        }
        if (!withClass(route, "line", "shot").isEmpty()) {
            out.add("shoot");
        }
        for (Element in : withClass(route, "g", "intake")) {
            out.add("FLOWER".equals(in.getAttribute("data-source")) ? "flower" : "intake");
        }
        if (!withClass(route, "g", "park-outline").isEmpty()) {
            out.add("park");
        }
        if (!withClass(route, "g", "end-outline").isEmpty()) {
            out.add("end");
        }
        out.add("up");
        out.add("down");
        return out;
    }

    /** Situation: every print picture. Expected: the legend lists exactly the symbols the diagram draws. */
    @Test
    public void theLegendListsOnlyTheSymbolsTheDiagramUses() throws Exception {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                Document d = PRINT.get(key(r, a));
                Set<String> legend = new LinkedHashSet<String>();
                for (Element item : withClass(byId(d, "legend"), "g", "legend-item")) {
                    legend.add(item.getAttribute("data-icon"));
                }
                assertEquals(key(r, a), new java.util.TreeSet<String>(drawnSymbols(d)), new java.util.TreeSet<String>(legend));
            }
        }
    }

    /** A robot outline is drawn only at the start and where the route ends. */
    @Test
    public void robotsAreDrawnOnlyAtTheStartAndTheEnd() {
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (AutoRoute r : RouteCatalog.all()) {
                for (Alliance a : Alliance.values()) {
                    Document d = style.getValue().get(key(r, a));
                    String who = style.getKey() + " " + key(r, a);
                    int parks = 0;
                    for (int i = 0; i < r.size(); i++) {
                        parks += r.step(i).kind() == StepKind.PARK ? 1 : 0;
                    }
                    int ends = parks + (r.step(r.size() - 1).kind() == StepKind.DRIVE ? 1 : 0);
                    assertEquals(who, 1 + ends, robots(d).size());
                    assertEquals(who, 1, withClass(byId(d, "start-footprint"), "polygon", "outline").size());
                    for (String group : new String[] {"shoot-pose", "intake"}) {
                        for (Element g : withClass(byId(d, "route"), "g", group)) {
                            assertTrue(who + ": robot at " + group + " step " + g.getAttribute("data-step"), withClass(g, "polygon", "outline").isEmpty());
                        }
                    }
                    assertTrue(who + ": shovel box", withClass(byId(d, "route"), "polygon", "shovel").isEmpty());
                }
            }
        }
    }

    /** Situation: the wall and alliance area labels. Expected: letter spacing 0.04 em or less, so "WALL" never prints as "WAL L". */
    @Test
    public void wallAndAreaLabelsAreTrackedLightly() {
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                int labels = 0;
                for (String cls : new String[] {"wall-label", "area-label"}) {
                    for (Element t : withClass(e.getValue(), "text", cls)) {
                        labels++;
                        String spacing = inherited(t, "letter-spacing");
                        double em = spacing.isEmpty() ? 0.0 : Double.parseDouble(spacing) / Double.parseDouble(inherited(t, "font-size"));
                        assertTrue(style.getKey() + " " + e.getKey() + ": '" + t.getTextContent() + "' spacing " + spacing, em <= 0.04 + 1e-9);
                    }
                }
                assertEquals(style.getKey() + " " + e.getKey() + ": REAR WALL, AUDIENCE and both ALLIANCE AREAs", 4, labels);
            }
        }
    }

    /** Situation: the field-only picture for the booklet. Expected: no title, legend or step list; the documented viewBox size. */
    @Test
    public void theFieldOnlyPictureIsJustTheField() {
        for (Map.Entry<String, Document> e : FIELD.entrySet()) {
            Document d = e.getValue();
            assertNull(byId(d, "title"));
            assertNull(byId(d, "legend"));
            assertNull(byId(d, "steps"));
            assertNotNull(byId(d, "badges"));
            double[] vb = viewBox(d);
            assertEquals(RouteSvgRenderer.FIELD_VIEW_WIDTH_PX, vb[2] - vb[0], 0.01);
            assertEquals(RouteSvgRenderer.FIELD_VIEW_HEIGHT_PX, vb[3] - vb[1], 0.01);
            double[] field = fieldRect(d);
            assertTrue(e.getKey(), field[0] > vb[0] && field[2] < vb[2] && field[1] > vb[1] && field[3] < vb[3]);
        }
    }

    /** Situation: the same route in RED and BLUE. Expected: the same step numbers on both, so one step list serves a page with both. */
    @Test
    public void redAndBlueHaveTheSameStepsSoOneListServesBoth() {
        for (AutoRoute r : RouteCatalog.all()) {
            RouteStepList red = RouteStepList.of(r, Alliance.RED);
            RouteStepList blue = RouteStepList.of(r, Alliance.BLUE);
            RouteStepList shared = RouteStepList.forBoth(r, new TimingModel());
            assertEquals(red.lines().size(), blue.lines().size());
            for (int i = 1; i < red.lines().size(); i++) {
                // one alliance's list names only its own tiles; the shared list adds "(BLUE: F1)" after a RED tile or wall
                assertEquals(r.id() + " step " + (i + 1), sameWords(red.lines().get(i).fullText()), sameWords(blue.lines().get(i).fullText()));
                assertEquals(sameWords(red.lines().get(i).fullText()), sameWords(shared.lines().get(i).fullText()));
                assertEquals(red.lines().get(i).fullText(), shared.lines().get(i).fullText().replaceAll(" \\(BLUE: [^)]*\\)", ""));
            }
            String start = shared.lines().get(0).text;
            assertTrue(start, start.startsWith("Start ") && start.contains("(BLUE: "));
            assertTrue(start, start.contains(red.startTile(Alliance.RED)) && start.contains(red.startTile(Alliance.BLUE)));
            // the full placing words are on the place line, once per page
            String place = shared.placeText();
            assertTrue(place, place.contains("RED") && place.contains("BLUE"));
            assertFalse("one sentence: no capital after the semicolon: " + place, place.matches(".*; [A-Z][a-z].*"));
        }
    }

    /** Step words with the tile names and the end wall names (rear, audience) left out. */
    private static String sameWords(String text) {
        return text.replaceAll(" \\(BLUE: [^)]*\\)", "").replaceAll("\\b[A-F][1-6]\\b", "T").replaceAll("\\b(rear|audience)\\b", "end");
    }

    private static final Pattern NUMBERS_IN_PARENS = Pattern.compile("\\(\\s*-?\\d+\\.\\d+\\s*,");

    /** Every numbered step is a short fragment (48 characters at most). */
    @Test
    public void theStepWordsAreShortFragments() {
        for (AutoRoute r : RouteCatalog.all()) {
            java.util.List<RouteStepList> lists = java.util.Arrays.asList(RouteStepList.forBoth(r, new TimingModel()),
                    RouteStepList.of(r, Alliance.RED), RouteStepList.of(r, Alliance.BLUE));
            for (RouteStepList list : lists) {
                for (RouteStepList.Line line : list.lines()) {
                    assertTrue(r.id() + ": \"" + line.text + "\" is longer than 48", line.text.length() <= 48);
                    assertFalse(r.id() + ": a fragment has no end period: " + line.text, line.text.endsWith("."));
                }
            }
        }
    }

    /** Situation: every step of every route. Expected: plain words: no step kind in capitals, no coordinates, no degrees, no ids. */
    @Test
    public void theStepWordsArePlain() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (RouteStepList.Line line : RouteStepList.of(r, Alliance.RED).lines()) {
                String t = line.fullText();
                for (String kind : new String[] {"DRIVE ", "INTAKE ", "SHOOT ", "WAIT_FOR_TIP", "PARK at", "START at", " deg", "constant", "linear", "curve("}) {
                    assertFalse(r.id() + ": " + t, t.contains(kind));
                }
                assertFalse(r.id() + ": " + t, NUMBERS_IN_PARENS.matcher(t).find());
                assertFalse(r.id() + ": " + t, RULE_CODE.matcher(t).find());
                assertTrue(r.id() + ": " + t, Character.isUpperCase(t.charAt(0)));
            }
        }
    }
}
