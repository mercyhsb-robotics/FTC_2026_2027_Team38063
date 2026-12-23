package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.FIELD;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.PRINT;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.badgeCircle;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.badges;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.both;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.boxHitsPolygon;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.check;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.checkNot;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.distanceToBox;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.distanceToPolygon;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.fieldRect;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.isInside;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.join;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.key;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.overlap;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.robots;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.segmentDistance;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.texts;
import static org.firstinspires.ftc.teamcode.logic.render.PrintPictures.viewBox;
import org.firstinspires.ftc.teamcode.logic.render.PrintPictures.TextBox;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.all;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.byId;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.hasClass;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.num;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.withClass;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;

/** Print pictures: nothing overlaps or clips, step numbers and the inset sit clear. Every route and alliance. */
public class RouteSvgPrintStyleTest {
    // ---- nothing clips -----------------------------------------------------------------------------

    /** Situation: every print and field-only picture. Expected: every text line is inside the viewBox, with a little room. */
    @Test
    public void everyTextIsInsideThePicture() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                double[] vb = viewBox(e.getValue());
                for (TextBox t : texts(e.getValue())) {
                    check(problems, style.getKey() + " " + e.getKey() + ": " + t + " is outside the picture " + vb[0] + " " + vb[1] + " " + vb[2] + " " + vb[3],
                            t.box[0] >= vb[0] + 1 && t.box[1] >= vb[1] + 1 && t.box[2] <= vb[2] - 1 && t.box[3] <= vb[3] - 1);
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** Situation: every print picture. Expected: no two text lines overlap (boxes estimated from the font size and the letters). */
    @Test
    public void noTwoTextsOverlap() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Document> e : PRINT.entrySet()) {
            List<TextBox> texts = texts(e.getValue());
            for (int i = 0; i < texts.size(); i++) {
                for (int j = i + 1; j < texts.size(); j++) {
                    checkNot(problems, e.getKey() + ": " + texts.get(i) + " overlaps " + texts.get(j), overlap(texts.get(i).box, texts.get(j).box, 0.5));
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** No field label crosses a robot, a pick-up ring or the field border. */
    @Test
    public void fieldLabelsCrossNoRobotAndNotTheBorder() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Document> e : PRINT.entrySet()) {
            Document d = e.getValue();
            double[] field = fieldRect(d);
            List<double[][]> robots = robots(d);
            List<double[]> rings = rings(d);
            for (TextBox t : texts(d)) {
                if (byId(d, "badges") != null && isInside(t.element, byId(d, "badges"))) {
                    continue;
                }
                boolean inside = t.box[0] >= field[0] + 1.5 && t.box[2] <= field[2] - 1.5 && t.box[1] >= field[1] + 1.5 && t.box[3] <= field[3] - 1.5;
                boolean outside = !overlap(t.box, field, 1.5);
                check(problems, e.getKey() + ": " + t + " crosses the field border", inside || outside);
                if (inside) {
                    // FLOWER, GARDEN and LOADING ZONE keep one place and are drawn over the robots with a white outline
                    for (double[][] robot : hasHalo(t.element) ? new ArrayList<double[][]>() : robots) {
                        checkNot(problems, e.getKey() + ": " + t + " crosses a robot outline", boxHitsPolygon(t.box, robot));
                    }
                    for (double[] ring : hasHalo(t.element) ? new ArrayList<double[]>() : rings) {   // rings stop at the walls
                        checkNot(problems, e.getKey() + ": " + t + " is crossed by a pick-up ring", ringCrossesBox(ring, t.box));
                    }
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** Every dashed pick-up ring as {cx, cy, r} (a full circle, or a path cut at the walls that keeps its centre and size). */
    private static List<double[]> rings(Document d) {
        List<double[]> out = new ArrayList<double[]>();
        for (Element c : withClass(d, "circle", "intake-ring")) {
            out.add(new double[] {num(c, "cx"), num(c, "cy"), num(c, "r")});
        }
        for (Element p : withClass(d, "path", "intake-ring")) {
            out.add(new double[] {num(p, "data-cx"), num(p, "data-cy"), num(p, "data-r")});
        }
        return out;
    }

    /** True if the ring's line runs through the box. */
    private static boolean ringCrossesBox(double[] ring, double[] b) {
        double near = distanceToBox(ring[0], ring[1], b);
        double far = 0.0;
        for (double x : new double[] {b[0], b[2]}) {
            for (double y : new double[] {b[1], b[3]}) {
                far = Math.max(far, Math.hypot(x - ring[0], y - ring[1]));
            }
        }
        return near < ring[2] && far > ring[2];
    }

    /** True if the text has a small white box behind it, so it reads over a robot. */
    private static boolean hasHalo(Element t) {
        Node parent = t.getParentNode();
        return parent instanceof Element && hasClass((Element) parent, "label-backed") && !withClass(parent, "rect", "label-back").isEmpty();
    }

    // ---- step numbers ------------------------------------------------------------------------------

    /** Step numbers are inside the field and clear of each other, of texts and of robots. */
    @Test
    public void stepNumbersAreInsideTheFieldApartAndClearOfLabelsAndRobots() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                Document d = e.getValue();
                String who = style.getKey() + " " + e.getKey();
                double[] field = fieldRect(d);
                List<Element> badges = badges(d);
                List<TextBox> texts = texts(d);
                List<double[][]> robots = robots(d);
                for (int i = 0; i < badges.size(); i++) {
                    Element c = badgeCircle(badges.get(i));
                    double x = num(c, "cx");
                    double y = num(c, "cy");
                    double r = num(c, "r");
                    check(problems, who + ": step " + (i + 1) + " is clipped by the field edge",
                            x - r >= field[0] + 2 && x + r <= field[2] - 2 && y - r >= field[1] + 2 && y + r <= field[3] - 2);
                    for (int j = i + 1; j < badges.size(); j++) {
                        Element o = badgeCircle(badges.get(j));
                        double gap = Math.hypot(x - num(o, "cx"), y - num(o, "cy"));
                        check(problems, who + ": steps " + (i + 1) + " and " + (j + 1) + " are " + gap + " px apart", gap >= 2 * r + 3);
                    }
                    for (TextBox t : texts) {
                        if (isInside(t.element, badges.get(i))) {
                            continue;
                        }
                        check(problems, who + ": step " + (i + 1) + " covers " + t, distanceToBox(x, y, t.box) >= r + 1);
                    }
                    for (double[][] robot : robots) {
                        check(problems, who + ": step " + (i + 1) + " covers a robot", distanceToPolygon(x, y, robot) >= r + 1);
                    }
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** No two leaders cross, no number sits on another leader, none is longer than 160 px. */
    @Test
    public void leaderLinesNeverCrossOrRunUnderANumber() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                String who = style.getKey() + " " + e.getKey();
                List<Element> badges = badges(e.getValue());
                for (int i = 0; i < badges.size(); i++) {
                    double[] p = leader(badges.get(i));
                    Element c = badgeCircle(badges.get(i));
                    if (p != null) {
                        check(problems, who + ": step " + (i + 1) + " leader is " + Math.hypot(p[2] - p[0], p[3] - p[1]) + " px",
                                Math.hypot(p[2] - p[0], p[3] - p[1]) < 160.0);
                    }
                    for (int j = 0; j < badges.size(); j++) {
                        double[] q = leader(badges.get(j));
                        if (j == i || q == null) {
                            continue;
                        }
                        check(problems, who + ": step " + (i + 1) + " sits on the leader of step " + (j + 1),
                                segmentDistance(num(c, "cx"), num(c, "cy"), new double[] {q[0], q[1]}, new double[] {q[2], q[3]}) >= num(c, "r"));
                        if (p != null && j > i) {
                            check(problems, who + ": leaders of steps " + (i + 1) + " and " + (j + 1) + " cross", !segmentsCross(p, q));
                        }
                    }
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** The leader line of a badge {x1, y1, x2, y2}, or null if it has none. */
    private static double[] leader(Element badge) {
        List<Element> l = withClass(badge, "line", "leader");
        return l.isEmpty() ? null : new double[] {num(l.get(0), "x1"), num(l.get(0), "y1"), num(l.get(0), "x2"), num(l.get(0), "y2")};
    }

    /** True if two segments {x1, y1, x2, y2} cross (touching ends do not count). */
    private static boolean segmentsCross(double[] p, double[] q) {
        double d1 = (q[2] - q[0]) * (p[1] - q[1]) - (q[3] - q[1]) * (p[0] - q[0]);
        double d2 = (q[2] - q[0]) * (p[3] - q[1]) - (q[3] - q[1]) * (p[2] - q[0]);
        double d3 = (p[2] - p[0]) * (q[1] - p[1]) - (p[3] - p[1]) * (q[0] - p[0]);
        double d4 = (p[2] - p[0]) * (q[3] - p[1]) - (p[3] - p[1]) * (q[2] - p[0]);
        return d1 * d2 < 0 && d3 * d4 < 0;
    }

    /** Situation: every print picture. Expected: the step list has items 1..N, the field has numbers 1..N, the same N as the route. */
    @Test
    public void theStepListNumbersMatchTheNumbersOnTheField() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                Document d = PRINT.get(key(r, a));
                List<Element> items = withClass(byId(d, "steps"), "g", "step-item");
                List<Element> badges = badges(d);
                assertEquals(key(r, a), r.size(), items.size());
                assertEquals(key(r, a), r.size(), badges.size());
                for (int i = 0; i < r.size(); i++) {
                    String n = Integer.toString(i + 1);
                    assertEquals(n, items.get(i).getAttribute("data-step"));
                    assertEquals(n, badges.get(i).getAttribute("data-step"));
                    assertEquals(n, withClass(items.get(i), "text", "step-number").get(0).getTextContent());
                    assertEquals(n, all(badges.get(i), "text").get(0).getTextContent());
                    assertEquals(badges.get(i).getAttribute("data-kind"), items.get(i).getAttribute("data-kind"));
                    StringBuilder words = new StringBuilder();
                    for (Element t : withClass(items.get(i), "text", "step-text")) {
                        words.append(t.getTextContent()).append(' ');
                    }
                    assertTrue(key(r, a) + " step " + n + ": " + words, words.toString().trim().endsWith(" s)"));
                }
                // the partner line, only on a route that needs the partner's tip, and route 12
                Element partner = byId(d, "partner-note");
                RouteAnalysis analysis = r.forAlliance(a).analyze();
                assertEquals(key(r, a), analysis.partnerTipAssumed() || r.id().equals(PartnerTeamRoutes.M_AND_MS_FIRST), partner != null);
                if (partner != null && analysis.partnerTipAssumed() && !Double.isInfinite(analysis.latestPartnerTipSec())) {
                    assertTrue(partner.getTextContent(), partner.getTextContent().replaceAll("\\s+", " ").contains("Partner's tip must be COMPLETE by "));
                }
            }
        }
    }

    // ---- the enlarged inset ------------------------------------------------------------------------

    /** The box {x0, y0, x1, y1} of a rect. */
    private static double[] rect(Element r) {
        return new double[] {num(r, "x"), num(r, "y"), num(r, "x") + num(r, "width"), num(r, "y") + num(r, "height")};
    }

    /** Routes 3, 4, 5, 7 and 8 get a "x2" inset over the crowded spot, with their numbers inside; no other route does. */
    @Test
    public void crowdedShotSpotsGetAnEnlargedInset() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (AutoRoute r : RouteCatalog.all()) {
                int menu = RouteCatalog.menuNumber(r.id());
                for (Alliance a : Alliance.values()) {
                    Document d = style.getValue().get(key(r, a));
                    String who = style.getKey() + " " + key(r, a);
                    Element inset = byId(d, "inset");
                    // route 11 (2026-12-18) is route 5's GARDEN SWEEP sibling: the same crowded start corner
                    boolean crowded = menu == 3 || menu == 4 || menu == 5 || menu == 7 || menu == 8 || menu == 11;
                    check(problems, who + (crowded ? ": no inset" : ": an inset it does not need"), (inset != null) == crowded);
                    if (inset == null) {
                        continue;
                    }
                    Set<String> steps = new LinkedHashSet<String>(java.util.Arrays.asList(inset.getAttribute("data-steps").split(" ")));
                    check(problems, who + ": only " + steps + " in the inset", steps.size() >= 5);
                    double[] frame = rect(withClass(inset, "rect", "inset-frame").get(0));
                    double[] area = rect(withClass(inset, "rect", "inset-area").get(0));
                    double[] field = fieldRect(d);
                    check(problems, who + ": inset outside the field", frame[0] >= field[0] && frame[2] <= field[2] && frame[1] >= field[1] && frame[3] <= field[3]);
                    check(problems, who + ": inset on its own area", !overlap(frame, area, 0.0));
                    check(problems, who + ": inset is about 2x", Math.abs((frame[2] - frame[0]) / (area[2] - area[0]) - 2.0) < 0.01);
                    Element art = withClass(inset, "g", "inset-art").get(0);
                    check(problems, who + ": words in the inset", all(art, "text").isEmpty());
                    for (Element e : all(art, "*")) {
                        check(problems, who + ": id or class in the inset", e.getAttribute("id").isEmpty() && e.getAttribute("class").isEmpty());
                    }
                    // the two links: corner of the area to the same corner of the frame, light gray, solid
                    List<Element> links = withClass(inset, "line", "inset-link");
                    check(problems, who + ": " + links.size() + " link lines", links.size() == 2);
                    List<double[][]> linkEnds = new ArrayList<double[][]>();
                    for (Element l : links) {
                        double[] p = {num(l, "x1"), num(l, "y1")};
                        double[] q = {num(l, "x2"), num(l, "y2")};
                        linkEnds.add(new double[][] {p, q});
                        boolean matching = false;
                        for (int k = 0; k < 4; k++) {
                            double ax = k == 1 || k == 2 ? area[2] : area[0];
                            double ay = k >= 2 ? area[3] : area[1];
                            double fx = k == 1 || k == 2 ? frame[2] : frame[0];
                            double fy = k >= 2 ? frame[3] : frame[1];
                            matching |= Math.hypot(p[0] - ax, p[1] - ay) < 0.1 && Math.hypot(q[0] - fx, q[1] - fy) < 0.1;
                        }
                        check(problems, who + ": a link line not corner to matching corner", matching);
                        check(problems, who + ": link line is " + l.getAttribute("stroke"),
                                l.getAttribute("stroke").equals(RouteSvgRenderer.P_NO_TIP) && l.getAttribute("stroke-dasharray").isEmpty());
                    }
                    // the "x2" tag: inside the frame, on a white box without an outline
                    List<Element> tags = withClass(inset, "g", "inset-tag");
                    check(problems, who + ": " + tags.size() + " x2 tags", tags.size() == 1);
                    for (Element g : tags) {
                        Element t = all(g, "text").get(0);
                        Element back = withClass(g, "rect", "label-back").get(0);
                        double[] tb = rect(back);
                        check(problems, who + ": the tag says '" + t.getTextContent() + "'", t.getTextContent().equals("\u00d72"));
                        check(problems, who + ": the tag's box is not white or has an outline",
                                back.getAttribute("fill").equals("#ffffff") && back.getAttribute("stroke").isEmpty());
                        check(problems, who + ": the tag is outside the frame", tb[0] >= frame[0] && tb[2] <= frame[2] && tb[1] >= frame[1] && tb[3] <= frame[3]);
                        double wd = TextMetrics.width(t.getTextContent(), num(t, "font-size"), true);
                        check(problems, who + ": the tag's box is narrower than its text", tb[2] - tb[0] >= wd);
                    }
                    for (Element b : badges(d)) {
                        Element c = badgeCircle(b);
                        double[] box = {num(c, "cx") - num(c, "r"), num(c, "cy") - num(c, "r"), num(c, "cx") + num(c, "r"), num(c, "cy") + num(c, "r")};
                        boolean in = box[0] >= frame[0] && box[2] <= frame[2] && box[1] >= frame[1] && box[3] <= frame[3];
                        boolean step = steps.contains(b.getAttribute("data-step"));
                        check(problems, who + ": step " + b.getAttribute("data-step") + (step ? " is not in the inset" : " is on the inset"),
                                step ? in : !overlap(box, frame, 1.0));
                        for (double[][] l : linkEnds) {
                            check(problems, who + ": a link line runs under step " + b.getAttribute("data-step"),
                                    segmentDistance(num(c, "cx"), num(c, "cy"), l[0], l[1]) > num(c, "r"));
                        }
                        for (Element g : tags) {
                            check(problems, who + ": step " + b.getAttribute("data-step") + " is on the x2 tag",
                                    !overlap(box, rect(withClass(g, "rect", "label-back").get(0)), 0.0));
                        }
                    }
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** Situation: route 6 (two steps: leave and park). Expected: no inset (nothing crowded). */
    @Test
    public void aRouteWithFewStepsHasNoInset() {
        for (AutoRoute r : RouteCatalog.all()) {
            if (r.size() < 6) {
                for (Alliance a : Alliance.values()) {
                    assertNull(key(r, a), byId(FIELD.get(key(r, a)), "inset"));
                    assertNull(key(r, a), byId(PRINT.get(key(r, a)), "inset"));
                }
            }
        }
    }
}
