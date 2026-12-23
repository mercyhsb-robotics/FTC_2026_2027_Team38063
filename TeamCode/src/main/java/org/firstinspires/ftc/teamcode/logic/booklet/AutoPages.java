package org.firstinspires.ftc.teamcode.logic.booklet;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.Page;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;
import org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteSet;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.analysis;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.badge;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.buttonName;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.esc;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.inlineSvg;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.sec;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.stepHtml;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.stepTime;

/** The auto pages: choosing the auto, the route index, the route key and one page per route. */
final class AutoPages {
    private AutoPages() {
    }

    /** {name, first, last} of each picker set (SELF TIP, PARTNER TIP, NO TIP, TEAM ROUTES), in menu order. */
    static List<String[]> groups(List<AutoRoute> routes) {
        List<String[]> out = new ArrayList<String[]>();
        for (int i = 0; i < routes.size(); i++) {
            String g = RouteSet.groupOf(routes.get(i));
            if (out.isEmpty() || !out.get(out.size() - 1)[0].equals(g)) {
                out.add(new String[] {g, String.valueOf(i + 1), String.valueOf(i + 1)});
            } else {
                out.get(out.size() - 1)[2] = String.valueOf(i + 1);
            }
        }
        return out;
    }

    /** The menu numbers of one picker set, in menu order (a set need not be one block of the menu). */
    static List<Integer> group(List<AutoRoute> routes, String name) {
        List<Integer> out = new ArrayList<Integer>();
        for (int i = 0; i < routes.size(); i++) {
            if (RouteSet.groupOf(routes.get(i)).equals(name)) {
                out.add(i + 1);
            }
        }
        if (out.isEmpty()) {
            throw new IllegalStateException("no route set " + name);
        }
        return out;
    }

    static Page chooseGuide(List<AutoRoute> routes, TimingModel timing, String teamPages) {
        List<Integer> tip1 = group(routes, RouteSet.SELF_TIP.title);
        List<Integer> tip2 = group(routes, RouteSet.PARTNER_TIP.title);
        List<Integer> noShot = group(routes, RouteSet.NO_TIP.title);
        int m2 = RouteCatalog.menuNumber(PartnerTeamRoutes.M2);
        int wb = RouteCatalog.menuNumber(PartnerTeamRoutes.WATER_BEARS);
        int mm = RouteCatalog.menuNumber(PartnerTeamRoutes.M_AND_MS);
        double[] tipBy = tipByRange(routes, timing, tip2);
        StringBuilder b = new StringBuilder("<div class=\"cols2 wide-left\">\n<div>\n<h2>Pick the First Row That Is True</h2>\n<ol class=\"pick\">\n");
        // shooter and camera first: every TEAM ROUTE shoots, and a route that waits for a tip needs the camera
        pick(b, "Our shooter is broken", esc(RouteSet.NO_TIP.title), shortRange(noShot));
        pick(b, "Our camera does not work", esc(RouteSet.SELF_TIP.title), shortRange(tip1) + " (or " + RouteSet.NO_TIP.title + " " + shortRange(noShot) + ")");
        pick(b, "Partner is <b>COASTSIDE CIRCUITS</b>", "Route " + wb + " WATER BEARS", "");
        pick(b, "Partner is <b>MERCY MECHS</b>", "Route " + mm + " M&amp;Ms", "");
        pick(b, "Partner is <b>TEAM M</b>", "Route " + m2 + " M\u00b2", "");
        pick(b, "Partner tips our HIVE first, COMPLETE by " + sec(tipBy[0]) + "\u2013" + sec(tipBy[1]) + " s", esc(RouteSet.PARTNER_TIP.title), shortRange(tip2));
        pick(b, "Anything else", esc(RouteSet.SELF_TIP.title), shortRange(tip1));
        b.append("</ol>\n<ul class=\"tips\">\n");
        b.append("<li><b>Partner parks at our HIVE end?</b> Press <b>").append(esc(buttonName(Controls.MENU_PARK_SIDE_BUTTON)))
                .append("</b>: we park LEFT, at the corner end (not on TEAM ROUTES: their park is agreed).</li>\n");
        b.append("<li><b>A TEAM ROUTE?</b> Read the partner's page together (").append(esc(teamPages)).append(").</li>\n");
        // the AUTO park guard (RouteExecutor)
        b.append("<li><b>Running late?</b> AUTO drops extra shots, pick-ups and the tip wait to still park. "
                + "Never the volley that tips the HIVE, never a partner hold.</li>\n");
        b.append("</ul>\n</div>\n<div>\n<h2>On the Auto Route Picker</h2>\n<ol class=\"flow\">\n");
        flow(b, "Autonomous: <b>\"Auto Route Picker\"</b>. 30 s timer ON. INIT.");
        flow(b, "<span class=\"cap\">LB</span><span class=\"cap\">RB</span> set &nbsp; <span class=\"cap\">D-pad \u2195</span> route");
        flow(b, "<span class=\"cap\">D-pad \u2190</span> RED &nbsp; <span class=\"cap\">D-pad \u2192</span> BLUE");
        flow(b, "<span class=\"cap\">" + esc(buttonName(Controls.MENU_PARK_SIDE_BUTTON)) + "</span> park LEFT / RIGHT (as you see it): the <span class=\"ds\">Park</span> line.");
        flow(b, "Place the robot as the <span class=\"ds\">Start</span> line says. Hands off.");
        flow(b, "<span class=\"ds\">Gyro: OK</span> and <span class=\"ds\">&gt;&gt;&gt; READY</span>: stand back, PLAY.");
        b.append("</ol>\n<p class=\"if\"><span class=\"ds\">&gt;&gt;&gt; REFUSED</span>: the robot will not move. Fix the reason or pick another route.</p>\n");
        b.append("<h2>Which Route in the Set</h2>\n<ul class=\"tips\">\n");
        // FLOWERS named for RED (BLUE turns the field half a turn)
        AutoRoute flower1 = RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK);
        AutoRoute garden1 = RouteCatalog.byId(SelfTipRoutes.GARDEN_BANK_PARK);
        b.append("<li><b>SELF TIP:</b> both our FLOWERS free \u2192 ").append(RouteCatalog.menuNumber(flower1.id()))
                .append(" (ends ").append(endText(flower1, timing)).append("). Partner wants a FLOWER \u2192 ").append(RouteCatalog.menuNumber(garden1.id()))
                .append(" (GARDEN, ends ").append(endText(garden1, timing)).append(").</li>\n");
        AutoRoute rear = RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK);
        AutoRoute side = RouteCatalog.byId(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        AutoRoute garden2 = RouteCatalog.byId(PartnerTipRoutes.B6_GARDEN_TIP_PARK);
        b.append("<li><b>PARTNER TIP:</b> rear FLOWER free (BLUE: audience) \u2192 ")
                .append(RouteCatalog.menuNumber(rear.id())).append(", tip by ").append(esc(tipBy(analysis(rear, timing))))
                .append("; SIDE FLOWER free \u2192 ").append(RouteCatalog.menuNumber(side.id())).append(", by ").append(esc(tipBy(analysis(side, timing))))
                .append("; no FLOWER free \u2192 ").append(RouteCatalog.menuNumber(garden2.id())).append(" (GARDEN), by ")
                .append(esc(tipBy(analysis(garden2, timing)))).append(". Tip later? ").append(esc(RouteSet.SELF_TIP.title))
                .append(", and they do not shoot our HIVE first.</li>\n");
        b.append("</ul>\n</div>\n</div>\n");
        return new Page("choose-guide", "Choosing the Auto", "Choosing the auto", b.toString());
    }

    /** When a route ends, as the Auto Route Picker says it: "about 23 s"; "at 29.7 s" if it ends within {@link #TIGHT_END_SEC} of AUTO's end. */
    private static String endText(AutoRoute r, TimingModel timing) {
        double t = RouteStepList.forBoth(r, timing).seconds();
        return tightEnd(t) ? "at " + sec(t) + " s" : "about " + RouteStepList.aboutSeconds(t) + " s";
    }

    /** A route that ends this close to the end of AUTO (s) shows its exact end time: rounded, 29.7 s would read as 30 s. */
    static final double TIGHT_END_SEC = 1.0;

    private static boolean tightEnd(double seconds) {
        return seconds > GameRules.AUTO_DURATION_SEC - TIGHT_END_SEC;
    }

    /** The index's time column: "23 s", or "29.7 s" for a tight end. */
    private static String indexTime(double seconds) {
        return (tightEnd(seconds) ? sec(seconds) : String.valueOf(RouteStepList.aboutSeconds(seconds))) + " s";
    }

    /** Menu numbers in short: runs of neighbours as "1\u20132", the rest by commas, e.g. "1\u20132, 10". */
    static String shortRange(List<Integer> g) {
        StringBuilder b = new StringBuilder();
        for (int k = 0; k < g.size(); ) {
            int end = k;
            while (end + 1 < g.size() && g.get(end + 1) == g.get(end) + 1) {
                end++;
            }
            b.append(b.length() == 0 ? "" : ", ").append(g.get(k)).append(end > k ? "\u2013" + g.get(end) : "");
            k = end + 1;
        }
        return b.toString();
    }

    private static void pick(StringBuilder b, String whenHtml, String whatHtml, String detail) {
        b.append("<li><span class=\"when\">").append(whenHtml).append("</span><span class=\"arrow\">\u2192</span><span class=\"what\">")
                .append(whatHtml).append(detail.isEmpty() ? "" : " <span class=\"det\">" + esc(detail) + "</span>").append("</span></li>\n");
    }

    static void flow(StringBuilder b, String html) {
        b.append("<li>").append(html).append("</li>\n");
    }

    /** Earliest and latest "tip COMPLETE by" time (s) of a group of routes. */
    private static double[] tipByRange(List<AutoRoute> routes, TimingModel timing, List<Integer> g) {
        double lo = Double.POSITIVE_INFINITY;
        double hi = Double.NEGATIVE_INFINITY;
        for (int i : g) {
            RouteAnalysis a = analysis(routes.get(i - 1), timing);
            if (a.partnerTipAssumed() && !Double.isInfinite(a.latestPartnerTipSec())) {
                double t = PartnerTeamRoutes.quotedLatestTip(a);
                lo = Math.min(lo, t);
                hi = Math.max(hi, t);
            }
        }
        return new double[] {lo, hi};
    }

    /** A route index with more rows than this gets less padding per row (class "dense"). */
    static final int DENSE_INDEX_ROWS = 9;

    static Page routeIndex(List<AutoRoute> routes, TimingModel timing, int firstRoute, int wbPage, int mmPage, int m2Page) {
        StringBuilder b = new StringBuilder("<table class=\"index").append(routes.size() > DENSE_INDEX_ROWS ? " dense" : "")
                .append("\">\n<thead><tr><th class=\"n\">#</th><th>Route</th>")
                .append("<th>Start (RED / BLUE)</th><th>Time (about)</th><th class=\"n\">Points</th><th>Partner Tip Complete By</th><th>No Tip Seen</th>")
                .append("<th class=\"n\">Page</th></tr></thead>\n<tbody>\n");
        String lastGroup = "";
        for (int i = 0; i < routes.size(); i++) {
            AutoRoute r = routes.get(i);
            RouteStepList s = RouteStepList.forBoth(r, timing);
            String g = RouteSet.groupOf(r);
            b.append("<tr").append(g.equals(lastGroup) ? "" : " class=\"first\"").append("><td class=\"n\">").append(i + 1).append("</td><td>")
                    .append(esc(RouteStepList.printName(s.menuName()))).append("</td><td>").append(esc(s.startTile(Alliance.RED))).append(" / ")
                    .append(esc(s.startTile(Alliance.BLUE))).append("</td><td>")
                    .append(esc(indexTime(s.seconds()))).append("</td><td class=\"n\">").append(s.points()).append("</td><td>")
                    .append(esc(tipBy(analysis(r, timing)))).append(esc(teamPageMark(r, wbPage, mmPage, m2Page))).append("</td><td>").append(esc(noTipText(analysis(r, timing))))
                    .append("</td><td class=\"n\">")
                    .append(firstRoute + i).append("</td></tr>\n");
            lastGroup = g;
        }
        b.append("</tbody>\n</table>\n");
        b.append("<p class=\"caption\">Points are ours only: LEAVE ").append(GameRules.LEAVE_POINTS).append(", PARK ")
                .append(GameRules.PARK_POINTS).append(", our tip ").append(GameRules.TIP_POINTS).append(".</p>\n");
        return new Page("route-index", "All " + routes.size() + " Autos at a Glance", "Choosing the auto", b.toString());
    }

    /** What a route that waits for the partner does with no tip seen: "Parks, 8 points"; "\u2013" for the other routes. */
    private static String noTipText(RouteAnalysis a) {
        if (!a.partnerTipAssumed() || a.giveUpPlan() == null) {
            return "\u2013";
        }
        if (a.noTipVolley() != null) {
            // route 5: shoots its pre-loads into the start UP cell instead (only if the camera sees it UP)
            return "Shoots " + ((Step.Shoot) a.noTipVolley().step).count() + " if UP, parks, " + a.giveUpPlan().points() + " points";
        }
        return "Parks, " + a.giveUpPlan().points() + " points";
    }

    /** A partner team route: ", more: page 10" (its partner page says what else the partner must do); "" for the other routes. */
    private static String teamPageMark(AutoRoute r, int wbPage, int mmPage, int m2Page) {
        int page = teamPage(r, wbPage, mmPage, m2Page);
        return page > 0 ? " (page " + page + ")" : "";
    }

    /** The PARTNER TEAMS page of a team route; 0 for the other routes. */
    private static int teamPage(AutoRoute r, int wbPage, int mmPage, int m2Page) {
        return r.id().equals(PartnerTeamRoutes.WATER_BEARS) ? wbPage : r.id().equals(PartnerTeamRoutes.M_AND_MS) ? mmPage
                : r.id().equals(PartnerTeamRoutes.M2) ? m2Page : 0;
    }

    /** "\u2013" (none), "Any time" or "19.1 s". */
    static String tipBy(RouteAnalysis a) {
        if (!a.partnerTipAssumed()) {
            return "\u2013";
        }
        return Double.isInfinite(a.latestPartnerTipSec()) ? "Any time" : sec(PartnerTeamRoutes.quotedLatestTip(a)) + " s";
    }

    /** The key of every symbol on the route pictures, once, before the route pages. */
    static Page routeKey(List<AutoRoute> routes, TimingModel timing) {
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n<h2>Symbols</h2>\n<div class=\"legend key\">");
        b.append(inlineSvg(RouteSvgRenderer.renderKey(routes, Alliance.RED, timing, 1), "key")).append("</div>\n</div>\n<div>\n");
        b.append("<h2>How to Read It</h2>\n<ul class=\"plain big\">\n");
        b.append("<li>Each route page shows the route twice: <b>RED</b> left, <b>BLUE</b> right (turned half a turn). Step words are for RED: "
                + "for BLUE, swap rear/audience and up/down.</li>\n");
        b.append("<li>The <b>numbers</b> on the field are the steps below the pictures, with seconds of AUTO.</li>\n");
        // the drive line colors of RouteSvgRenderer
        b.append("<li>Drive line color is the speed: <b>purple</b> slow, <b>gold</b> half, <b>green</b> full speed.</li>\n");
        // the FLOWER collect (BioBuzzConstants.Shovel)
        b.append("<li>A FLOWER collect: shovel out, in slowly ").append(sec(BioBuzzConstants.Shovel.driveInMaxIn()))
                .append(" in (").append(sec(BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN))
                .append(" rolls), intake on, shovel jogs ").append(sec(BioBuzzConstants.Shovel.jogDeg()))
                .append(" deg ").append(times(BioBuzzConstants.Shovel.jogCount())).append(", wiggles back and in ")
                .append(times(BioBuzzConstants.Shovel.wiggleCount())).append(", out")
                .append(BioBuzzConstants.Shovel.sideWiggleIn() > 0.0 ? ", side to side" : "").append(", shovel in.</li>\n");
        // the GARDEN slide onto the side wall (Auto.GARDEN_SEAT_*)
        String seat = BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC > 0.0 ? "GARDEN: it slides onto the side wall first. " : "";
        if (BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT > 0) {
            // GARDEN_WIGGLE_BACK_IN is in inches
            b.append("<li>").append(seat).append("<b>(wiggle)</b>: at the GARDEN wall, back up ").append(sec(BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN))
                    .append(" in and drive in again.</li>\n");
        } else if (!seat.isEmpty()) {
            b.append("<li>").append(seat.trim()).append("</li>\n");
        }
        b.append("<li><b>(").append(RouteStepList.NO_SHOT_SKIP).append(")</b>: no tip seen, so no shot before it: the robot is still full and skips this pick-up.</li>\n");
        // route 5: steps it runs only with no tip seen
        b.append("<li><b>(").append(RouteStepList.NO_TIP_ONLY).append(")</b>: runs only with no tip seen (gray dashes). It shoots only if the camera sees that cell UP.</li>\n");
        b.append("</ul>\n</div>\n</div>\n");
        return new Page("route-key", "Reading a Route Page", "Route pages", b.toString());
    }

    /** 1 -> "once", 2 -> "twice", 3 -> "3 times". */
    private static String times(int n) {
        return n == 1 ? "once" : n == 2 ? "twice" : n + " times";
    }

    static Page routePage(AutoRoute route, TimingModel timing, int wbPage, int mmPage, int m2Page) {
        int n = RouteCatalog.menuNumber(route.id());
        RouteStepList steps = RouteStepList.forBoth(route, timing);
        StringBuilder b = new StringBuilder();
        String end = steps.ending().equals("PARK") ? "" : "<span class=\"lbl\">Ends:</span> <b>" + esc(steps.ending()) + "</b>&nbsp;&nbsp;|&nbsp;&nbsp;";
        String pollen = steps.pointsText().endsWith(" + scored POLLEN") ? " + scored POLLEN" : "";
        // a tight end gets its exact time and spare seconds, as on the index
        String facts = end + (tightEnd(steps.seconds()) ? "Ends " + sec(steps.seconds()) + " s of " + Math.round(GameRules.AUTO_DURATION_SEC)
                + " (" + sec(GameRules.AUTO_DURATION_SEC - steps.seconds()) + " s spare)" : "About " + RouteStepList.aboutSeconds(steps.seconds()) + " s")
                + "&nbsp;&nbsp;|&nbsp;&nbsp;<b>" + steps.points() + "</b> AUTO points"
                + esc(pollen);
        b.append("<p class=\"place\"><span class=\"lbl\">Place:</span> ").append(stepHtml(steps.placeText())).append("</p>\n");
        b.append("<div class=\"pair\">\n");
        for (Alliance a : new Alliance[] {Alliance.RED, Alliance.BLUE}) {
            b.append("<figure class=\"").append(a.name().toLowerCase(Locale.ROOT)).append("\"><figcaption>").append(a).append(" alliance")
                    .append(" <span>(start tile ").append(esc(steps.startTile(a))).append(")</span></figcaption>")
                    .append(inlineSvg(RouteSvgRenderer.renderField(route, a, timing), "r" + n + a.name().toLowerCase(Locale.ROOT).charAt(0)))
                    .append("</figure>\n");
        }
        b.append("</div>\n");
        if (!steps.partnerNote().isEmpty()) {
            b.append("<p class=\"partner-note\"><span class=\"lbl\">Partner:</span> ").append(esc(steps.partnerNoteShort()))
                    .append(esc(teamNote(route, wbPage, mmPage, m2Page))).append("</p>\n");
        }
        // one step list for both pictures, 3 columns filled top to bottom
        b.append("<p class=\"steps-head\"><b>Steps</b> <i>RED words \u00b7 BLUE: swap rear/audience, up/down</i></p>\n");
        b.append("<ol class=\"steps\" style=\"--rows: ").append((steps.lines().size() + 2) / 3).append("\">\n");
        for (RouteStepList.Line l : steps.lines()) {
            b.append(l.noTip ? "<li class=\"notip\">" : "<li>").append(badge(l)).append("<span class=\"stx\">").append(stepHtml(l.text)).append("</span><span class=\"t\">")
                    .append(esc(stepTime(l))).append("</span></li>\n");
        }
        b.append("</ol>\n");
        // the number leads the title: drivers pick a route by its number
        return new Page("route-" + n, n + " \u00b7 " + RouteStepList.printName(steps.menuName()), "Route " + n, "<div class=\"route-layout\">\n" + b + "</div>\n", facts);
    }

    /** What the partner of a team route must also do (times from the same code as its partner page); "" for other routes. */
    private static String teamNote(AutoRoute route, int wbPage, int mmPage, int m2Page) {
        if (route.id().equals(PartnerTeamRoutes.M2)) {
            PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(PartnerTeamRoutes.M2);
            return " Gray dotted box: TEAM M's spot, in it by " + sec(f.partnerInSpotBySec) + " s, coming in from our alliance wall's side (page " + m2Page + ").";
        }
        if (route.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
            PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(PartnerTeamRoutes.WATER_BEARS);
            return " Gray dotted box: COASTSIDE CIRCUITS, parked by " + sec(f.partnerParkedBySec) + " s (page " + wbPage + ").";
        }
        if (route.id().equals(PartnerTeamRoutes.M_AND_MS)) {
            return " Gray dotted box: MERCY MECHS, parked by " + sec(PartnerTeamRoutes.T18233_PARKED_BY_SEC) + " s (page " + mmPage + ").";
        }
        return "";
    }
}
