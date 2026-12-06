package org.firstinspires.ftc.teamcode.logic.booklet;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Binding;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Control;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.OpMode;
import org.firstinspires.ftc.teamcode.logic.booklet.MarkdownText.Numbers;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;
import org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer;
import org.firstinspires.ftc.teamcode.logic.render.TextMetrics;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.ParkPoses;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteSet;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * The drive team booklet: one HTML file (US Letter landscape, one topic per page) for the drive team, alliance partners and judges.
 * Every number comes from the code (routes, timing, buttons, constants). The match-day words are copied from their only home,
 * README.md (plus docs/AUTOS.md and docs/CONTROLS.md), at build time. {@code tools/render-booklet.sh} writes it and prints it to PDF.
 */
public final class DriveTeamBooklet {
    /** Team name on every page (BIOBUZZ is the game, not the team). */
    public static final String TEAM = "Mercy Bears 38063";
    /** The game line: the locked game name. */
    public static final String GAME = "BIOBUZZ presented by RTX";
    /** The branded footer on every page but the cover; the page number is printed at its right. */
    public static final String FOOTER = TEAM + "  |  Drive Team Booklet  |  " + GAME;

    /** Printable page (in): US Letter landscape less the {@link #MARGIN_IN} print margin on every side. */
    static final double MARGIN_IN = 0.3;
    static final double PAGE_W_IN = 11.0 - 2 * MARGIN_IN;
    static final double PAGE_H_IN = 8.5 - 2 * MARGIN_IN - 0.04;

    /** Page title size (pt): one size on every page. */
    static final double TITLE_PT = 24.0;

    /**
     * The smallest a field picture may print (in, its width): its smallest words (18 px of the {@link RouteSvgRenderer#FIELD_VIEW_WIDTH_PX}
     * wide picture) then still print at 7.7 pt or more.
     */
    static final double MIN_FIELD_WIDTH_IN = 4.65;

    /** Width (px) of the legend drawing on a route page (printed the page width: its 14.5 px text is about 8.1 pt). */
    static final double LEGEND_WIDTH_PX = 1340.0;

    /** The Mercy palette (Mercy Presentation Standard, section 3). */
    static final String DARK_BLUE = "#00205F";
    static final String LIGHT_BLUE = "#ACC9EA";
    static final String MEDIUM_BLUE = "#2388DB";
    static final String DARK_GRAY = "#474747";
    static final String CARD_BLUE = "#E6EFF9";
    static final String RULE_BLUE = "#DEE9F7";
    static final String STATUS = "#7A3B3B";

    private DriveTeamBooklet() {
    }

    /** The repository text files the booklet copies words from. */
    public static final class Sources {
        final String readme;
        final String autos;
        final String controls;

        /** README.md, docs/AUTOS.md and docs/CONTROLS.md as text. */
        public Sources(String readme, String autos, String controls) {
            this.readme = readme;
            this.autos = autos;
            this.controls = controls;
        }
    }

    /** One printed page. */
    public static final class Page {
        /** Short id, e.g. "route-3", "controller-biobuzz-1" (an HTML id, never printed). */
        public final String id;
        /** The title printed at the top. */
        public final String title;
        /** The small label beside the title, e.g. "CHECKLIST". */
        public final String kicker;
        final String body;
        /** Short facts printed on the chip line, at the right (HTML), or "". */
        final String facts;
        /** The page number (1 = the cover). */
        public int number;

        Page(String id, String title, String kicker, String body) {
            this(id, title, kicker, body, "");
        }

        Page(String id, String title, String kicker, String body, String facts) {
            this.id = id;
            this.title = title;
            this.kicker = kicker;
            this.body = body;
            this.facts = facts;
        }
    }

    /** The whole booklet as HTML. */
    public static String html(Sources src) {
        return html(pages(src, new TimingModel()));
    }

    /** Every page, numbered, in the printed order. */
    public static List<Page> pages(Sources src, TimingModel timing) {
        List<AutoRoute> routes = RouteCatalog.all();
        List<Page> pages = new ArrayList<Page>();
        pages.add(null);  // the cover, written last (it lists the page numbers)
        pages.add(matchChecklist(src));
        pages.add(eventChecklist(src));
        pages.add(controllerPage(src, OpMode.BIOBUZZ_ROBOT, 1));
        pages.add(controllerPage(src, OpMode.BIOBUZZ_ROBOT, 2));
        pages.add(controllerPage(src, OpMode.MANUAL_TELEOP, 1));
        int guideAt = pages.size();
        pages.add(null);    // names the PARTNER TEAMS pages: written once they have numbers
        Page index = new Page("route-index", "All 36 Autos at a Glance", "Choosing the auto", "");
        pages.add(index);
        int partnerAt = pages.size();
        pages.add(null);
        int m2At = pages.size();
        pages.add(null);    // the PARTNER TEAMS pages name their route page: written once the route pages have numbers
        pages.add(null);
        int firstRoute = pages.size() + 1;
        for (AutoRoute r : routes) {
            pages.add(routePage(r, timing, m2At + 1, m2At + 2));
        }
        pages.add(driverStationPage(src));
        pages.add(troubleshootingPage(src));
        pages.add(judgesPage(src, routes, timing));
        pages.add(matchLogPage());
        for (int i = 0; i < pages.size(); i++) {
            if (pages.get(i) != null) {
                pages.get(i).number = i + 1;
            }
        }
        // pages that name other page numbers
        String teamPages = "TEAM M: page " + (m2At + 1) + ", COASTSIDE CIRCUITS: page " + (m2At + 2);
        pages.set(guideAt, chooseGuide(src, routes, timing, teamPages));
        pages.set(partnerAt, partnerPage(routes, timing, teamPages));
        pages.set(m2At, partnerTeamPage(PartnerTeamRoutes.M2, "TEAM M", timing, firstRoute));
        pages.set(m2At + 1, partnerTeamPage(PartnerTeamRoutes.WATER_BEARS, "COASTSIDE CIRCUITS", timing, firstRoute));
        for (int at : new int[] {guideAt, partnerAt, m2At, m2At + 1}) {
            pages.get(at).number = at + 1;
        }
        Page filled = routeIndex(routes, timing, firstRoute, m2At + 1, m2At + 2);
        filled.number = index.number;
        pages.set(pages.indexOf(index), filled);
        // words copied from the README that point to a page of this booklet get its number
        int messages = -1;
        int log = -1;
        int trouble = -1;
        for (Page p : pages) {
            if (p != null && p.id.equals("driver-station")) {
                messages = p.number;
            }
            if (p != null && p.id.equals("troubleshooting")) {
                trouble = p.number;
            }
            if (p != null && p.id.equals("match-log")) {
                log = p.number;
            }
        }
        for (int i = 1; i < pages.size(); i++) {
            Page p = pages.get(i);
            String body = p.body.replace("the Driver Station messages page", "the Driver Station messages page (page " + messages + ")")
                    .replace("the last page of the drive team booklet", "page " + log)
                    .replace("their PARTNER TEAMS page", "their page (" + teamPages + ")");
            // README links between its sections ("table below", "Camera check") name the booklet page they are on
            if (p.id.equals("troubleshooting")) {
                body = body.replace("<span class=\"ds\">Stopped:</span> line.", "<span class=\"ds\">Stopped:</span> line (page " + messages + ").");
            }
            if (p.id.equals("driver-station")) {
                body = body.replace("Camera check after the match", "Camera check (page " + trouble + ") after the match");
            }
            if (!body.equals(p.body)) {
                Page q = new Page(p.id, p.title, p.kicker, body, p.facts);
                q.number = p.number;
                pages.set(i, q);
            }
        }
        Page cover = cover(pages, firstRoute, routes);
        cover.number = 1;
        pages.set(0, cover);
        return Collections.unmodifiableList(pages);
    }

    /** The pages as one printable HTML document (US Letter landscape, Roboto from docs/booklet/fonts). */
    public static String html(List<Page> pages) {
        StringBuilder h = new StringBuilder(2 * 1024 * 1024);
        h.append("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\" />\n");
        h.append("<title>").append(esc(TEAM)).append(" - Drive Team Booklet</title>\n<style>\n").append(CSS).append("</style>\n</head>\n<body>\n");
        for (Page p : pages) {
            h.append("<section class=\"page\" id=\"").append(esc(p.id)).append("\" data-page=\"").append(p.number).append("\" data-title=\"")
                    .append(esc(p.title)).append("\">\n");
            if (p.id.equals("cover")) {
                h.append("<div class=\"content\">\n").append(p.body).append("</div>\n</section>\n");
                continue;
            }
            h.append("<div class=\"band\"></div>\n<header>");
            if (!p.kicker.isEmpty()) {
                h.append("<span class=\"chip\">").append(esc(p.kicker.toUpperCase(Locale.ROOT))).append("</span>");
            }
            if (!p.facts.isEmpty()) {
                h.append("<span class=\"facts\">").append(p.facts).append("</span>");
            }
            h.append("<h1>").append(esc(p.title)).append("</h1></header>\n<div class=\"title-rule\"></div>\n");
            h.append("<div class=\"content\">\n").append(p.body).append("</div>\n");
            h.append("<footer><span class=\"ft\">").append(esc(FOOTER).replace("  |  ", "&nbsp;&nbsp;|&nbsp;&nbsp;")).append("</span><span class=\"pg\">")
                    .append(p.number).append("</span></footer>\n</section>\n");
        }
        h.append("<script>\n").append(OVERFLOW_CHECK).append("</script>\n</body>\n</html>\n");
        return h.toString();
    }

    /** True if a page title fits on one line at {@link #TITLE_PT} (Roboto Bold): titles are never made smaller to fit. */
    static boolean titleFits(Page p) {
        return TextMetrics.width(p.title, TITLE_PT, true) <= PAGE_W_IN * 72.0 - 4.0;
    }

    // ------------------------------------------------------------------------------------------------ cover and checklists

    private static Page cover(List<Page> pages, int firstRoute, List<AutoRoute> routes) {
        StringBuilder b = new StringBuilder();
        b.append(hexagons());
        b.append("<div class=\"cover-block\">\n<span class=\"chip\">DRIVE TEAM</span>\n<p class=\"cover-title\">Drive Team Booklet</p>\n");
        b.append("<p class=\"cover-sub\">").append(esc(GAME)).append("&nbsp;&nbsp;|&nbsp;&nbsp;2026–27</p>\n");
        b.append("<p class=\"cover-program\"><i>FIRST</i> Tech Challenge</p>\n<p class=\"cover-team\">").append(esc(TEAM)).append("</p>\n");
        b.append("<p class=\"cover-note\">Made from the robot code: routes, points, and buttons match it. Times are <i>estimates</i> until ")
                .append("measured on the robot. Print again after a code change.</p>\n</div>\n");
        b.append("<div class=\"contents\">\n<p class=\"cover-label\">CONTENTS</p>\n<table class=\"toc\">\n");
        int lastRoute = firstRoute + routes.size() - 1;
        for (Page p : pages) {
            if (p == null || p.id.startsWith("route-") && !p.id.equals("route-index")) {
                if (p != null && p.number == firstRoute) {
                    tocRow(b, firstRoute + "–" + lastRoute, "Route pages: one per auto, RED and BLUE");
                    for (String[] g : groups(routes)) {
                        tocRow(b, (firstRoute + Integer.parseInt(g[1]) - 1) + "–" + (firstRoute + Integer.parseInt(g[2]) - 1),
                                "<span class=\"sub\">" + esc(g[0]) + " (" + range(g) + ")</span>", true);
                    }
                }
                continue;
            }
            tocRow(b, String.valueOf(p.number), p.title);
        }
        b.append("</table>\n</div>\n");
        return new Page("cover", TEAM + " - Drive Team Booklet", "", b.toString());
    }

    /**
     * The Mercy hexagon cluster (decorative): 7 flat-top hexagons with 1/16 in gaps, the ring alternating Light Blue fills and Medium
     * Blue outlines around a Medium Blue center (as tools/mps_deck.py _hexes of the presentation standard). Sizes in 1/100 in.
     */
    static String hexagons() {
        double w = 140.0;
        double h = w * Math.sqrt(3) / 2.0;
        double wc = w + 2 * 6.25 / Math.sqrt(3);
        double hc = wc * Math.sqrt(3) / 2.0;
        double bw = 1.5 * wc + w;
        double bh = 2 * hc + h;
        double cx = bw / 2.0 + 4.0;
        double cy = bh / 2.0 + 4.0;
        double[][] ring = {{0, -hc}, {0.75 * wc, -hc / 2}, {0.75 * wc, hc / 2}, {0, hc}, {-0.75 * wc, hc / 2}, {-0.75 * wc, -hc / 2}};
        StringBuilder outlines = new StringBuilder();
        StringBuilder fills = new StringBuilder();
        for (int i = 0; i < ring.length; i++) {
            String hex = hexPath(cx + ring[i][0], cy + ring[i][1], w);
            if (i % 2 == 0) {
                fills.append("<path d=\"").append(hex).append("\" fill=\"").append(LIGHT_BLUE).append("\"/>");
            } else {
                outlines.append("<path d=\"").append(hex).append("\" fill=\"none\" stroke=\"").append(MEDIUM_BLUE).append("\" stroke-width=\"3.1\"/>");
            }
        }
        fills.append("<path d=\"").append(hexPath(cx, cy, w)).append("\" fill=\"").append(MEDIUM_BLUE).append("\"/>");
        return "<svg class=\"hexes\" viewBox=\"0 0 " + ControllerSvg.n(bw + 8.0) + " " + ControllerSvg.n(bh + 8.0) + "\" aria-hidden=\"true\">"
                + outlines + fills + "</svg>\n";
    }

    /** A flat-top regular hexagon {@code w} wide around (cx, cy). */
    private static String hexPath(double cx, double cy, double w) {
        double h = w * Math.sqrt(3) / 2.0;
        double[][] p = {{-w / 2, 0}, {-w / 4, -h / 2}, {w / 4, -h / 2}, {w / 2, 0}, {w / 4, h / 2}, {-w / 4, h / 2}};
        StringBuilder d = new StringBuilder();
        for (int i = 0; i < p.length; i++) {
            d.append(i == 0 ? "M" : " L").append(ControllerSvg.n(cx + p[i][0])).append(' ').append(ControllerSvg.n(cy + p[i][1]));
        }
        return d.append(" Z").toString();
    }

    private static void tocRow(StringBuilder b, String number, String title) {
        tocRow(b, number, esc(title), true);
    }

    private static void tocRow(StringBuilder b, String number, String titleHtml, boolean html) {
        b.append("<tr><td class=\"pg\">").append(esc(number)).append("</td><td>").append(titleHtml).append("</td></tr>\n");
    }

    private static Page matchChecklist(Sources src) {
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n");
        b.append("<h2>Before Every Match</h2>\n");
        b.append(md(MarkdownText.section(src.readme, "Before every match"), Numbers.TICK));
        b.append("</div>\n<div>\n<h2>After the Auto (BioBuzzRobot)</h2>\n");
        b.append(md(MarkdownText.section(src.readme, "After the auto"), Numbers.TICK));
        b.append("<h2>During TeleOp</h2>\n").append(md(MarkdownText.section(src.readme, "During TeleOp"), Numbers.TICK));
        b.append("<h2>After the Match</h2>\n").append(md(MarkdownText.section(src.readme, "After the match"), Numbers.TICK));
        b.append("</div>\n</div>\n");
        return new Page("checklist-match", "Match Checklist", "Checklist", b.toString());
    }

    private static Page eventChecklist(Sources src) {
        String matchDay = MarkdownText.intro(MarkdownText.section(src.readme, "Match day"));
        StringBuilder b = new StringBuilder("<div class=\"safety\">").append(md(matchDay, Numbers.PLAIN)).append("</div>\n");
        b.append("<h2>Before an Event</h2>\n<div class=\"cols2 flow\">\n");
        b.append(md(MarkdownText.section(src.readme, "Before an event"), Numbers.TICK));
        b.append("</div>\n");
        // the rest of the page: lines to write on (what went wrong at this event, what to bring next time)
        b.append("<h2>Notes for This Event</h2>\n<div class=\"write-lines\">");
        for (int i = 0; i < 6; i++) {
            b.append("<div></div>");
        }
        b.append("</div>\n");
        return new Page("checklist-event", "Before an Event and Safety", "Checklist", b.toString());
    }

    private static String md(String markdown, Numbers numbers) {
        return MarkdownText.toHtml(markdown, numbers);
    }

    // ------------------------------------------------------------------------------------------------ controllers

    private static Page controllerPage(Sources src, OpMode opMode, int pad) {
        List<Binding> rows = ControllerBindings.forPad(opMode, pad);
        StringBuilder b = new StringBuilder();
        b.append("<div class=\"controller\">").append(inlineSvg(ControllerSvg.draw(rows, null), "pad-" + opMode.name().toLowerCase(Locale.ROOT)
                + "-" + pad)).append("</div>\n");
        b.append("<ul class=\"notes\">\n");
        b.append("<li><b>Hold</b> = keep it pressed. <b>Press</b> = one quick press. <b>INIT</b> = after you press INIT, before PLAY.</li>\n");
        if (pad == 1) {
            b.append("<li>Connect gamepad 1: press <b>Menu and A</b> together.</li>\n");
            List<String> pad2 = new ArrayList<String>();
            for (Binding r : ControllerBindings.forPad(opMode, 2)) {
                if (!pad2.contains(r.control.shortName)) {
                    pad2.add(r.control.shortName);
                }
            }
            if (!pad2.isEmpty()) {
                b.append("<li>Gamepad 2 (optional) can also use: ").append(esc(join(pad2, ", "))).append(". Connect it: press <b>Menu and B</b> ")
                        .append("together (never Menu and A: it takes over driving).</li>\n");
            }
        } else {
            b.append("<li>Connect gamepad 2: press <b>Menu and B</b> together. Never press Menu and A on the second pad: it takes over driving.</li>\n");
            b.append("<li>Gamepad 1 still drives. Once connected, gamepad 2 has only the labelled controls; the gray ones do nothing (Menu "
                    + "only connects it, with B). The labelled ones work the same on both gamepads.</li>\n");
        }
        List<String> notes = new ArrayList<String>();
        List<String> names = new ArrayList<String>();
        for (Binding r : rows) {
            if (r.note.isEmpty()) {
                continue;
            }
            String name = r.control.shortName + (r.phase == ControllerBindings.Phase.INIT ? " in INIT" : "");
            int same = notes.indexOf(r.note);
            if (same >= 0) {
                // "D-pad left in INIT" + "D-pad right in INIT" -> "D-pad left / right in INIT"
                String other = names.get(same);
                String common = r.phase == ControllerBindings.Phase.INIT && other.endsWith(" in INIT") ? " in INIT" : "";
                String a = other.substring(0, other.length() - common.length());
                String c = name.substring(0, name.length() - common.length());
                if (a.startsWith("D-pad ") && c.startsWith("D-pad ")) {
                    c = c.substring("D-pad ".length());
                }
                names.set(same, a + " / " + c + common);
            } else {
                notes.add(r.note);
                names.add(name);
            }
        }
        for (int i = 0; i < notes.size(); i++) {
            // a note may name screen words in `backticks`: printed in the same box as the other pages
            b.append("<li><b>").append(esc(names.get(i))).append(":</b> ").append(MarkdownText.inline(notes.get(i))).append("</li>\n");
        }
        String heading = opMode == OpMode.BIOBUZZ_ROBOT ? "\"BioBuzzRobot\" (the competition TeleOp)" : "\"Manual TeleOp\" (the backup TeleOp)";
        String section = MarkdownText.section(src.controls, heading);
        for (String line : section.split("\n")) {
            boolean padOneOnly = line.contains("Not used") || line.contains("View") || line.contains("D-pad") || line.contains("stick");
            if (line.startsWith("- ") && !line.contains("LEGACY drive") && (pad == 1 || !padOneOnly)) {
                b.append("<li>").append(MarkdownText.inline(withoutSettings(line.substring(2)))).append("</li>\n");
            }
        }
        List<String> unused = new ArrayList<String>();
        for (Control c : ControllerBindings.unused(opMode)) {
            if (c != Control.GUIDE) {
                unused.add(c == Control.LEFT_STICK_BUTTON ? "left stick press" : c == Control.RIGHT_STICK_BUTTON ? "right stick press" : c.shortName);
            }
        }
        if (pad == 1 && !unused.isEmpty() && !section.contains("- Not used:")) {
            b.append("<li>Not used: ").append(esc(join(unused, ", "))).append(".</li>\n");
        }
        b.append("</ul>\n");
        String who = pad == 1 ? "Gamepad 1 (Driver)" : "Gamepad 2 (Optional)";
        return new Page("controller-" + (opMode == OpMode.BIOBUZZ_ROBOT ? "biobuzz" : "manual") + "-" + pad,
                opMode.driverStationName + ": " + who, "Controllers: " + opMode.role, b.toString());
    }

    /** Leaves out "(`Setting.NAME`, `OTHER`)" brackets: the page is for drivers, the settings are in docs/CONTROLS.md. */
    private static String withoutSettings(String md) {
        return md.replaceAll("\\s*\\(`[A-Za-z_.*]+`(?:, `[A-Za-z_.*]+`)*\\)", "");
    }

    // ------------------------------------------------------------------------------------------------ choosing the auto

    /** {name, first, last} of each menu group (TIP 1, TIP 2, NO SHOT, PARTNER TEAMS), from the menu names. */
    static List<String[]> groups(List<AutoRoute> routes) {
        List<String[]> out = new ArrayList<String[]>();
        for (int i = 0; i < routes.size(); i++) {
            String g = groupOf(routes.get(i));
            if (out.isEmpty() || !out.get(out.size() - 1)[0].equals(g)) {
                out.add(new String[] {g, String.valueOf(i + 1), String.valueOf(i + 1)});
            } else {
                out.get(out.size() - 1)[2] = String.valueOf(i + 1);
            }
        }
        return out;
    }

    /** "TIP 1", "TIP 2", "NO SHOT" (the menu name's first word), or "PARTNER TEAMS" ({@link RouteSet}). */
    static String groupOf(AutoRoute r) {
        return RouteSet.groupOf(r);
    }

    private static String[] group(List<AutoRoute> routes, String name) {
        for (String[] g : groups(routes)) {
            if (g[0].equals(name)) {
                return g;
            }
        }
        throw new IllegalStateException("no route group " + name);
    }

    private static String range(String[] g) {
        return g[1].equals(g[2]) ? "route " + g[1] : "routes " + g[1] + "\u2013" + g[2];
    }

    private static Page chooseGuide(Sources src, List<AutoRoute> routes, TimingModel timing, String teamPages) {
        String[] tip1 = group(routes, "TIP 1");
        String[] tip2 = group(routes, "TIP 2");
        String[] noShot = group(routes, "NO SHOT");
        int m2 = RouteCatalog.menuNumber(PartnerTeamRoutes.M2);
        int wb = RouteCatalog.menuNumber(PartnerTeamRoutes.WATER_BEARS);
        int basic = RouteCatalog.menuNumber(SelfTipRoutes.ANCHOR_SHOOT_PARK);
        int leave = RouteCatalog.menuNumber(SelfTipRoutes.LEAVE_PARK);
        double[] tipBy = tipByRange(routes, timing, tip2);
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n<h2>Ask These Questions in Order</h2>\n<ol class=\"flow-q\">\n");
        question(b, "Is the partner TEAM M or COASTSIDE CIRCUITS?",
                "TEAM M: <b>route " + m2 + "</b>. COASTSIDE CIRCUITS: <b>route " + wb + "</b>. Both are in set "
                        + esc(RouteSet.TEAM_ROUTES.title) + ". Read their page together (" + esc(teamPages) + ").");
        question(b, "Is our shooter broken?",
                "<b>NO SHOT, " + range(noShot) + "</b>" + inSet(RouteSet.NO_TIP) + ": the robot only leaves the wall and parks or hides. Route " + leave
                        + " starts at tile " + startTile(RouteCatalog.byId(SelfTipRoutes.LEAVE_PARK)) + ", the same start as the basic TIP 1 auto (route "
                        + basic + ").");
        question(b, "Does the partner shoot into our HIVE first and tip it?",
                "No, or not sure: <b>TIP 1, " + range(tip1) + "</b>" + inSet(RouteSet.SELF_TIP) + ". Our 4 pre-loads tip it; we wait for nobody. Route " + basic
                        + " (SHOOT 4, PARK) is the basic one.<br/>Yes: <b>TIP 2, " + range(tip2) + "</b>" + inSet(RouteSet.PARTNER_TIP) + ". Ask when their tip is done. It must be "
                        + "before the route's <b>tip by</b> time (" + sec(tipBy[0]) + "\u2013" + sec(tipBy[1]) + " s, see the list on the next page).");
        question(b, "Does our Limelight camera work?",
                "If not, only TIP 1 and NO SHOT routes: the Auto Route Picker refuses the routes that wait for the tip, and a second volley "
                        + "needs the camera too.");
        question(b, "Does the partner need the whole LOADING ZONE?",
                "Pick the <b>HIDE</b> twin: the route right after the PARK route in the list, the same steps, but it hides at the end "
                        + "(no PARK points)" + hideCrossings(routes, timing) + ".");
        question(b, "Look at both pictures on the route page.",
                "The BLUE route is the RED one turned half a turn, not a mirror image. Agree on where both robots drive.");
        b.append("</ol>\n</div>\n<div>\n<h2>At the Field</h2>\n");
        b.append(md(MarkdownText.section(src.readme, "Choosing the auto"), Numbers.TICK));
        b.append("</div>\n</div>\n");
        return new Page("choose-guide", "Choosing the Auto", "Choosing the auto", b.toString());
    }

    /** " (set NO TIP)": the picker set that holds a group, for the answers. */
    private static String inSet(RouteSet set) {
        return " (set " + esc(set.title) + ")";
    }

    private static void question(StringBuilder b, String q, String answerHtml) {
        b.append("<li><p class=\"q\">").append(esc(q)).append("</p><p class=\"a\">").append(answerHtml).append("</p></li>\n");
    }

    /** Earliest and latest "tip by" time (s) of a group of routes. */
    private static double[] tipByRange(List<AutoRoute> routes, TimingModel timing, String[] g) {
        double lo = Double.POSITIVE_INFINITY;
        double hi = Double.NEGATIVE_INFINITY;
        for (int i = Integer.parseInt(g[1]); i <= Integer.parseInt(g[2]); i++) {
            RouteAnalysis a = analysis(routes.get(i - 1), timing);
            if (a.partnerTipAssumed() && !Double.isInfinite(a.latestPartnerTipSec())) {
                double t = PartnerTeamRoutes.quotedLatestTip(a);
                lo = Math.min(lo, t);
                hi = Math.max(hi, t);
            }
        }
        return new double[] {lo, hi};
    }

    private static Page routeIndex(List<AutoRoute> routes, TimingModel timing, int firstRoutePage, int m2Page, int wbPage) {
        StringBuilder b = new StringBuilder("<table class=\"index\">\n<thead><tr><th class=\"n\">#</th><th>Menu Name on the Driver Station</th>")
                .append("<th>Start Tile (RED / BLUE)</th><th>Ends</th><th>Time</th><th class=\"n\">AUTO Points</th><th>Partner Tips By</th>")
                .append("<th class=\"n\">Page</th></tr></thead>\n<tbody>\n");
        String lastGroup = "";
        for (int i = 0; i < routes.size(); i++) {
            AutoRoute r = routes.get(i);
            RouteStepList s = RouteStepList.forBoth(r, timing);
            String g = groupOf(r);
            b.append("<tr").append(g.equals(lastGroup) ? "" : " class=\"first\"").append("><td class=\"n\">").append(i + 1).append("</td><td>")
                    .append(esc(s.menuName())).append("</td><td>").append(esc(s.startTile(Alliance.RED))).append(" / ")
                    .append(esc(s.startTile(Alliance.BLUE))).append("</td><td>").append(esc(s.ending())).append("</td><td>")
                    .append(esc(upperFirst(s.timeText().replace(" of 30 s", "")))).append("</td><td class=\"n\">").append(s.points()).append("</td><td>")
                    .append(esc(tipBy(analysis(r, timing)))).append(esc(teamPageMark(r, m2Page, wbPage))).append("</td><td class=\"n\">")
                    .append(firstRoutePage + i).append("</td></tr>\n");
            lastGroup = g;
        }
        b.append("</tbody>\n</table>\n");
        b.append("<p class=\"caption\">Times are <i>estimates</i> from speeds not yet measured on the robot: compare routes with them, but do not ")
                .append("trust them to the second. Points are our robot's only (LEAVE ").append(GameRules.LEAVE_POINTS).append(", PARK ")
                .append(GameRules.PARK_POINTS).append(", ").append(GameRules.TIP_POINTS)
                .append(" for a HIVE tip our volley makes); POLLEN in the HIVE and a partner's tip are not counted. Tip-by times already keep ")
                .append(sec(PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC)).append(" s to spare. Route 35 is M\u00b2 (the Driver Station writes M^2).</p>\n");
        return new Page("route-index", "All " + routes.size() + " Autos at a Glance", "Choosing the auto", b.toString());
    }

    /**
     * What partners must know about the HIDE routes, after "it ends out of the zone": ", and never enters it" if no HIDE route touches
     * our LOADING ZONE, else which ones cross it on the way and when.
     */
    static String hideCrossings(List<AutoRoute> routes, TimingModel timing) {
        List<String> cross = new ArrayList<String>();
        int hides = 0;
        for (int i = 0; i < routes.size(); i++) {
            AutoRoute r = routes.get(i);
            if (!RouteStepList.forBoth(r, timing).ending().equals("HIDE")) {
                continue;
            }
            hides++;
            double[] t = PartnerTeamRoutes.timesInOwnLoadingZone(analysis(r, timing));
            if (!Double.isNaN(t[0])) {
                cross.add("route " + (i + 1) + " at " + sec(t[0]) + "\u2013" + sec(t[1]) + " s");
            }
        }
        if (cross.isEmpty()) {
            return ", and never enters it";
        }
        return " (" + join(cross, ", ") + (cross.size() == 1 ? " crosses" : " cross") + " the zone on the way"
                + (cross.size() < hides ? "; the others never enter it)" : ")");
    }

    /** A partner team route: ", more: page 10" (its partner page says what else the partner must do); "" for the other routes. */
    private static String teamPageMark(AutoRoute r, int m2Page, int wbPage) {
        if (r.id().equals(PartnerTeamRoutes.M2)) {
            return " (page " + m2Page + ")";
        }
        return r.id().equals(PartnerTeamRoutes.WATER_BEARS) ? " (page " + wbPage + ")" : "";
    }

    /** "\u2013" (none), "Any time" or "19.1 s". */
    private static String tipBy(RouteAnalysis a) {
        if (!a.partnerTipAssumed()) {
            return "\u2013";
        }
        return Double.isInfinite(a.latestPartnerTipSec()) ? "Any time" : sec(PartnerTeamRoutes.quotedLatestTip(a)) + " s";
    }

    // ------------------------------------------------------------------------------------------------ partners

    private static Page partnerPage(List<AutoRoute> routes, TimingModel timing, String teamPages) {
        String[] tip1 = group(routes, "TIP 1");
        String[] tip2 = group(routes, "TIP 2");
        String[] noShot = group(routes, "NO SHOT");
        String[] teams = group(routes, "PARTNER TEAMS");
        double zoneFree = FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - Footprint.of(ParkPoses.LOW_FACING_FIELD).bounds().maxY;
        double parkDepth = Footprint.of(ParkPoses.LOW_FACING_FIELD).bounds().maxY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n");
        b.append("<h2>Our Robot</h2>\n<ul>\n");
        b.append("<li>A mecanum robot, ").append(oneDecimal(BioBuzzConstants.Robot.LENGTH_IN)).append(" \u00d7 ")
                .append(oneDecimal(BioBuzzConstants.Robot.WIDTH_IN)).append(" in. Intake at the front, shooter and camera at the back.</li>\n");
        b.append("<li>Starts with ").append(GameRules.PRELOAD_POLLEN).append(" POLLEN and holds at most ").append(GameRules.POLLEN_CAPACITY)
                .append(" balls (POLLEN and NECTAR together). It shoots into the UP cell of our HIVE from about ").append(Math.round(BioBuzzConstants.Shooter.TUNER_START_RANGE_IN))
                .append(" in away.</li>\n");
        b.append("<li>Its camera (Limelight) sees the HIVE tags: it knows where it is and which cell is UP, and it sees the HIVE tip.</li>\n");
        b.append("<li>").append(routes.size()).append(" autos. We pick one with you before the match.</li>\n</ul>\n");
        b.append("<h2>What We Can Do in AUTO</h2>\n<table class=\"md autos\">\n<tr><th>Autos</th><th>What Our Robot Does</th><th>What We Need From You</th></tr>\n");
        AutoRoute basic = RouteCatalog.byId(SelfTipRoutes.ANCHOR_SHOOT_PARK);
        b.append("<tr><td><b>TIP 1</b><br/>").append(range(tip1)).append("</td><td>Shoots its ").append(GameRules.PRELOAD_POLLEN)
                .append(" pre-loads from tile ").append(startTile(basic)).append(" (BLUE: ")
                .append(RouteStepList.of(basic, Alliance.BLUE).startTile(Alliance.BLUE)).append(")")
                .append(" and tips our HIVE. Then parks, hides, or picks up POLLEN.</td><td>Do not shoot into our HIVE before we do.</td></tr>\n");
        b.append("<tr><td><b>TIP 2</b><br/>").append(range(tip2)).append("</td><td>Waits until our camera sees YOUR tip, then shoots ")
                .append(GameRules.PRELOAD_POLLEN).append(" into the cell that came up.</td><td>Tip our HIVE first, by the time in the table, ")
                .append("and tell us when.</td></tr>\n");
        b.append("<tr><td><b>NO SHOT</b><br/>").append(range(noShot)).append("</td><td>Only leaves the wall and parks or hides.</td>")
                .append("<td>Nothing.</td></tr>\n");
        b.append("<tr><td><b>PARTNER TEAMS</b><br/>").append(range(teams)).append("</td><td>Made for TEAM M and COASTSIDE CIRCUITS.</td>")
                .append("<td>See their pages (").append(esc(teamPages)).append(").</td></tr>\n</table>\n");
        b.append("<h2>Where We Park</h2>\n<ul>\n");
        b.append("<li><b>PARK</b>: at the end of our LOADING ZONE nearer the HIVE, about ").append(oneDecimal(parkDepth))
                .append(" in into it. About ").append(oneDecimal(zoneFree)).append(" in of the zone stay free for you at the other end (").append(range(teams))
                .append(" park differently: see their page).</li>\n");
        b.append("<li><b>HIDE</b>: if you need the whole LOADING ZONE, we pick the HIDE twin: it ends out of the zone")
                .append(hideCrossings(routes, timing)).append(".</li>\n</ul>\n");
        b.append("</div>\n<div>\n<h2>TIP 2: When You Tip Our HIVE</h2>\n");
        b.append("<table class=\"md tight\">\n<tr><th class=\"n\">#</th><th>Auto</th><th>We Start</th><th class=\"n\">We Are Ready At</th><th class=\"n\">You Tip By</th></tr>\n");
        for (int i = Integer.parseInt(tip2[1]); i <= Integer.parseInt(tip2[2]); i++) {
            AutoRoute r = routes.get(i - 1);
            RouteAnalysis a = analysis(r, timing);
            b.append("<tr><td class=\"n\">").append(i).append("</td><td>").append(esc(RouteMenuNames.of(r).replace("TIP 2: ", "")))
                    .append("</td><td>").append(esc(startTile(r))).append("</td><td class=\"n\">").append(sec(PartnerTeamRoutes.waitStart(a)))
                    .append(" s</td><td class=\"n\"><b>").append(esc(tipBy(a))).append("</b></td></tr>\n");
        }
        b.append("</table>\n<p class=\"caption\">Tiles for RED (BLUE is turned half a turn: B6 becomes E1). Seconds from the start of AUTO. ")
                .append("Tip-by times already keep ").append(sec(PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC)).append(" s to spare. ")
                .append("If our camera does not see the tip in time, our robot skips its shot and still parks (PARK routes) or hides (HIDE routes).</p>\n");
        b.append("<h2>Tell Us Before the Match</h2>\n<ul class=\"ticks\">\n");
        for (String q : new String[] {"Does your auto shoot into our HIVE? When is your tip done (seconds of AUTO)?",
                "Where do you start, and where do you drive?", "Where do you park? Do you need the whole LOADING ZONE?",
                "Does your robot need any area at a certain time?"}) {
            b.append("<li><span class=\"box\"></span>").append(esc(q)).append("</li>\n");
        }
        b.append("</ul>\n</div>\n</div>\n");
        return new Page("partner", "For Our Alliance Partner", "Alliance partner", b.toString());
    }

    /** A partner timeline with more rows than this gets the smaller words (class "dense"). */
    static final int DENSE_TIMELINE_ROWS = 18;

    private static Page partnerTeamPage(String id, String partner, TimingModel timing, int firstRoutePage) {
        AutoRoute route = RouteCatalog.byId(id);
        int n = RouteCatalog.menuNumber(id);
        PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(id);
        RouteStepList steps = RouteStepList.forBoth(route, timing);
        boolean m2 = id.equals(PartnerTeamRoutes.M2);
        StringBuilder b = new StringBuilder();
        b.append("<p class=\"meta\">").append(esc(steps.title())).append(". Start: RED tile ").append(esc(steps.startTile(Alliance.RED)))
                .append(", BLUE tile ").append(esc(steps.startTile(Alliance.BLUE))).append(". Ends: ").append(esc(steps.ending())).append(", ")
                .append(esc(steps.timeText())).append(". Pictures: page ").append(firstRoutePage + n - 1).append(".<br/><b>Cells, FLOWERs and ")
                .append("walls are named for RED. For BLUE, swap rear and audience</b> (the BLUE route is the RED one turned half a turn).</p>\n");
        List<String> must = new ArrayList<String>();
        List<String> mustNot = new ArrayList<String>();
        double sure = Math.max(0.0, f.giveUpSec - f.latestTipToTellSec - PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC);
        boolean lateTipSafe = m2 && Double.isNaN(f.noLateTipUntilSec);
        must.add("Tip our HIVE by <b>" + sec(f.latestTipToTellSec) + " s</b> at the latest (planned: " + sec(f.tipSec) + " s, " + clock(f.tipSec)
                + "). Our robot waits until " + sec(f.giveUpSec) + " s: its camera needs about " + sec(sure)
                + " s to be sure of a tip, and the tip-by time keeps " + sec(PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC) + " s to spare."
                + (lateTipSafe ? " A later tip is safe for our robot: it only skips its shot." : ""));
        if (m2) {
            must.add("Be <b>fully in your spot</b> in front of the rear FLOWER by <b>" + sec(f.partnerInSpotBySec) + " s</b> ("
                    + clock(f.partnerInSpotBySec) + "). Come into it from the side wall's side (RED: red wall, BLUE: blue wall), not straight up "
                    + "past the HIVE's corner.");
            must.add("After the tip, shoot your next 4 into the rear cell (BLUE: audience cell) as usual: we shoot only " + f.shots + " of our "
                    + GameRules.PRELOAD_POLLEN + " POLLEN there, so it holds " + (f.shots + 4) + " and does not tip.");
            must.add("Park at the corner end of the LOADING ZONE (by about " + sec(PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC) + " s): ours parks only "
                    + oneDecimal(f.parkDepthIn) + " in into the HIVE end, so " + oneDecimal(f.zoneFreeIn) + " in stay free for you.");
            mustNot.add("Put an 8th POLLEN into the rear cell (BLUE: audience cell) before <b>" + sec(f.outOfRearSpillSec) + " s</b>: until "
                    + "then our robot is where that cell's POLLEN would land.");
            mustNot.add("Come into your spot before <b>" + sec(f.spotClearBySec) + " s</b>: our robot starts and shoots from its right edge "
                    + "(the edge nearer the center line) and is out of it by " + sec(f.spotClearSec) + " s.");
            mustNot.add("Come into your spot straight up past the HIVE's corner: from <b>" + sec(f.approachFromSec) + " s</b> ("
                    + sec(f.approachFromAfterGiveUpSec) + " s if our robot gave up waiting for the tip) to <b>" + sec(f.approachUntilSec)
                    + " s</b> our robot is right beside your way in. It holds between the HIVE and your spot until <b>" + sec(f.holdUntilSec)
                    + " s</b>, then crosses right below your spot toward our alliance wall and goes down the side corridor (between the HIVE "
                    + "and our alliance wall).");
            if (!lateTipSafe) {
                mustNot.add("Tip late: if you have not tipped by " + sec(f.latestTipToTellSec) + " s, do not tip until <b>" + sec(f.noLateTipUntilSec)
                        + " s</b> (our robot has given up and is where that cell's POLLEN would land).");
            }
        } else {
            must.add("Be <b>parked by " + sec(f.partnerParkedBySec) + " s</b> (" + clock(f.partnerParkedBySec) + "): at the zone's HIVE end, "
                    + "against our alliance wall (RED: red wall, BLUE: blue wall), reaching no more than <b>" + oneDecimal(f.partnerZoneDepthIn) + " in</b> into the zone.");
            mustNot.add("Still be crossing to the zone at " + sec(f.partnerParkedBySec) + " s: our robot drives through your crossing from "
                    + sec(f.inPartnerCrossingSec) + " s.");
            mustNot.add("Reach more than " + oneDecimal(f.partnerZoneDepthIn) + " in into the zone: our robot parks " + oneDecimal(f.parkGapIn)
                    + " in from you, on the rear-wall side (BLUE: the audience-wall side).");
        }
        b.append("<div class=\"cols2 boxes\">\n<div class=\"box-must\"><h3>").append(esc(partner)).append(" Must</h3>\n<ul>\n");
        for (String s : must) {
            b.append("<li>").append(s).append("</li>\n");
        }
        b.append("</ul>\n</div>\n<div class=\"box-must\"><h3>").append(esc(partner)).append(" Must Not</h3>\n<ul>\n");
        for (String s : mustNot) {
            b.append("<li>").append(s).append("</li>\n");
        }
        b.append("</ul>\n</div>\n</div>\n");
        List<Object[]> rows = new ArrayList<Object[]>();
        for (RouteStepList.Line l : steps.lines()) {
            // what our drive team must watch at a FLOWER (4 POLLEN held) is on the route page, not for the partner
            String text = RouteStepList.withoutDriveTeamNotes(l.text);
            if (l.number == 1) {
                text = "Start in tile " + steps.startTile(Alliance.RED) + " (BLUE: " + steps.startTile(Alliance.BLUE) + ")";
            }
            rows.add(new Object[] {l.startSec, l.endSec, "", step(l.number, text)});
        }
        if (m2) {
            rows.add(new Object[] {0.0, PartnerTeamRoutes.TEAM_M_FIRST_VOLLEY_END_SEC, "First volley into the audience cell", ""});
            rows.add(new Object[] {f.tipSec, f.tipSec, "HIVE tipped: the rear cell is UP", ""});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_CORRIDOR_FROM_SEC, PartnerTeamRoutes.TEAM_M_CORRIDOR_TO_SEC,
                    "Drives up our side corridor (between the HIVE and our alliance wall)", ""});
            rows.add(new Object[] {f.partnerInSpotBySec, f.partnerInSpotBySec,
                    "<b>Fully in its spot</b> in front of the rear FLOWER", ""});
            rows.add(new Object[] {f.spotClearSec, f.spotClearSec, "", event("Out of TEAM M's spot")});
            rows.add(new Object[] {f.approachFromSec, f.approachFromSec, "", event("Beside TEAM M's way into its spot until "
                    + sec(f.approachUntilSec) + " s")});
            rows.add(new Object[] {f.outOfRearSpillSec, f.outOfRearSpillSec, "", event("Out of where the rear cell's POLLEN land")});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_FOURTH_REAR_SHOT_SEC, PartnerTeamRoutes.TEAM_M_FOURTH_REAR_SHOT_SEC,
                    "4th shot into the rear cell at the earliest (" + (f.shots + 4) + " POLLEN: no tip)", ""});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_REAR_TIP_SEC, PartnerTeamRoutes.TEAM_M_REAR_TIP_SEC,
                    "Their 8th POLLEN tips the rear cell (our robot is far away)", ""});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC, PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC,
                    "<b>Parked</b> at the corner end of the LOADING ZONE", ""});
        } else {
            rows.add(new Object[] {f.tipSec, f.tipSec, "HIVE tipped: the rear cell is UP", ""});
            rows.add(new Object[] {PartnerTeamRoutes.COASTSIDE_CROSSING_FROM_SEC, f.partnerParkedBySec,
                    "Crossing: drives past the rear-wall end of the HIVE into our LOADING ZONE", ""});
            rows.add(new Object[] {f.partnerParkedBySec, f.partnerParkedBySec, "<b>Parked</b> at the zone's HIVE end", ""});
            rows.add(new Object[] {f.inPartnerCrossingSec, f.inPartnerCrossingSec, "", event("Enters the crossing of COASTSIDE CIRCUITS")});
        }
        // by start time; at the same start a single moment ("0") before a span ("0 to 5"), then the partner before our robot
        Collections.sort(rows, (x, y) -> {
            int c = Double.compare((Double) x[0], (Double) y[0]);
            if (c != 0) {
                return c;
            }
            boolean xSpan = (Double) x[1] - (Double) x[0] >= 0.05;
            boolean ySpan = (Double) y[1] - (Double) y[0] >= 0.05;
            if (xSpan != ySpan) {
                return xSpan ? 1 : -1;
            }
            boolean xOurs = ((String) x[2]).isEmpty();
            boolean yOurs = ((String) y[2]).isEmpty();
            return xOurs == yOurs ? 0 : xOurs ? 1 : -1;
        });
        // the partner and our robot at the same times share one row
        for (int i = rows.size() - 1; i > 0; i--) {
            Object[] a = rows.get(i - 1);
            Object[] c = rows.get(i);
            boolean sameTime = Math.abs((Double) a[0] - (Double) c[0]) < 0.05 && Math.abs((Double) a[1] - (Double) c[1]) < 0.05;
            if (sameTime && ((String) a[3]).isEmpty() && ((String) c[2]).isEmpty()) {
                a[3] = c[3];
                rows.remove(i);
            }
        }
        // a long timeline: a little smaller words, so the page still fits
        b.append("<h2>Timeline</h2>\n<table class=\"md timeline").append(rows.size() > DENSE_TIMELINE_ROWS ? " dense" : "")
                .append("\">\n<tr><th>Match Clock</th><th>AUTO (s)</th><th>").append(esc(partner))
                .append(" (From Their Match Video)</th><th>Our Robot (Plan)</th></tr>\n");
        for (Object[] r : rows) {
            double t0 = (Double) r[0];
            double t1 = (Double) r[1];
            boolean span = t1 - t0 >= 0.05;
            b.append("<tr><td>").append(span ? clock(t0) + "\u2013" + clock(t1) : clock(t0)).append("</td><td>")
                    .append(span ? sec(t0) + "\u2013" + sec(t1) : sec(t0)).append("</td><td>").append(r[2]).append("</td><td>").append(r[3])
                    .append("</td></tr>\n");
        }
        b.append("</table>\n");
        b.append("<p class=\"caption\">Match clock: AUTO starts at 2:30 and ends at 2:00, so AUTO second = 150 - the clock in seconds. ")
                .append("Our robot shoots only after its camera has seen the tip (gives up at ").append(sec(f.giveUpSec)).append(" s).</p>\n");
        String title = "Route " + n + " " + RouteStepList.printName(RouteMenuNames.of(route).split(":")[0]) + " with " + partner;
        return new Page("partner-" + (m2 ? "m2" : "water-bears"), title, "Alliance partner", b.toString());
    }

    /** A numbered step: its number badge and its words, the words lined up after the badge when they wrap. */
    private static String step(int number, String text) {
        return "<div class=\"st\">" + badge(number) + "<span class=\"stx\">" + stepHtml(text) + "</span></div>";
    }

    /** A step number in a column of fixed width, so the words of every step start at the same place. */
    static String badge(int number) {
        return "<span class=\"bcol\"><span class=\"badge" + (number >= 10 ? " two" : "") + "\">" + number + "</span></span>";
    }

    /** Step words as HTML: a tile name never breaks from the word "tile" or "BLUE:" in front of it. */
    static String stepHtml(String text) {
        return esc(text).replaceAll("(tile|BLUE:|BLUE|RED|corner|to|in) ([A-F][1-6])\\b", "$1&nbsp;$2");
    }

    /** Something that happens with no step of its own (bold, the same on both partner pages). */
    private static String event(String text) {
        return "<span class=\"ev\">" + esc(text) + "</span>";
    }

    // ------------------------------------------------------------------------------------------------ route pages

    private static Page routePage(AutoRoute route, TimingModel timing, int m2Page, int wbPage) {
        int n = RouteCatalog.menuNumber(route.id());
        RouteStepList steps = RouteStepList.forBoth(route, timing);
        StringBuilder b = new StringBuilder();
        String facts = "<span class=\"lbl\">Ends:</span> <b>" + esc(steps.ending()) + "</b>&nbsp;&nbsp;|&nbsp;&nbsp;"
                + esc(upperFirst(steps.timeText())) + "&nbsp;&nbsp;|&nbsp;&nbsp;<b>" + steps.points() + "</b>"
                + esc(steps.pointsText().substring(String.valueOf(steps.points()).length()));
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
                    .append(esc(teamNote(route, m2Page, wbPage))).append("</p>\n");
        }
        // one list for both pictures, in 3 columns (filled top to bottom); the time at the right of each step
        boolean full = false;
        for (RouteStepList.Line l : steps.lines()) {
            full |= RouteStepList.holdsFourAtFlower(l.text);
        }
        b.append("<p class=\"steps-head\"><b>Steps</b> <i>(the same for RED and BLUE; times in seconds from the start of AUTO)</i>")
                .append(full ? "<span class=\"full\">" + esc(RouteStepList.FULL_NOTE) + "</span>" : "").append("</p>\n");
        b.append("<ol class=\"steps\" style=\"--rows: ").append((steps.lines().size() + 2) / 3).append("\">\n");
        for (RouteStepList.Line l : steps.lines()) {
            b.append("<li>").append(badge(l.number)).append("<span class=\"stx\">").append(stepHtml(l.text)).append("</span><span class=\"t\">")
                    .append(esc(l.timeText().replace("-", "\u2013"))).append("</span></li>\n");
        }
        b.append("</ol>\n");
        b.append("<div class=\"legend\">").append(inlineSvg(RouteSvgRenderer.renderLegend(route, Alliance.RED, timing, LEGEND_WIDTH_PX), "lg" + n))
                .append("</div>\n");
        return new Page("route-" + n, steps.title(), "Route " + n, "<div class=\"route-layout\">\n" + b + "</div>\n", facts);
    }

    /**
     * A partner team route: what the partner must also do (the times are on its partner page, from the same code), after the tip-by
     * line. "" for the other routes.
     */
    static String teamNote(AutoRoute route, int m2Page, int wbPage) {
        if (route.id().equals(PartnerTeamRoutes.M2)) {
            PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(PartnerTeamRoutes.M2);
            return " TEAM M: be in your spot by " + sec(f.partnerInSpotBySec) + " s, coming from the side wall's side (page " + m2Page + ").";
        }
        if (route.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
            PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(PartnerTeamRoutes.WATER_BEARS);
            return " COASTSIDE CIRCUITS: parked by " + sec(f.partnerParkedBySec) + " s (page " + wbPage + ").";
        }
        return "";
    }

    // ------------------------------------------------------------------------------------------------ messages, judges, log

    private static Page driverStationPage(Sources src) {
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n<h2>Auto Route Picker (AUTO)</h2>\n");
        String ds = MarkdownText.section(src.autos, "On the Driver Station");
        StringBuilder kept = new StringBuilder();
        for (String line : ds.split("\n")) {
            if (!line.startsWith("The buttons are in")) {
                kept.append(line).append('\n');
            }
        }
        b.append(md(kept.toString(), Numbers.PLAIN));
        b.append("</div>\n<div>\n<h2>BioBuzzRobot: Waiting and Stopped</h2>\n");
        b.append(md(MarkdownText.section(src.readme, "Waiting and Stopped"), Numbers.PLAIN));
        b.append("</div>\n</div>\n");
        return new Page("driver-station", "Driver Station Messages", "At the field", b.toString());
    }

    private static Page troubleshootingPage(Sources src) {
        String trouble = MarkdownText.intro(MarkdownText.section(src.readme, "Troubleshooting"));
        StringBuilder b = new StringBuilder(md(trouble, Numbers.PLAIN));
        b.append("<h2>Camera Check</h2>\n").append(md(MarkdownText.section(src.readme, "Camera check"), Numbers.PLAIN));
        return new Page("troubleshooting", "Quick Troubleshooting", "At the field", "<div class=\"trouble\">" + b + "</div>\n");
    }

    private static Page judgesPage(Sources src, List<AutoRoute> routes, TimingModel timing) {
        String intro = MarkdownText.section(src.readme, "Team 38063 BIOBUZZ robot code (FTC 2026-27)");
        StringBuilder robot = new StringBuilder();
        for (String line : intro.split("\n")) {
            if (line.trim().isEmpty() && robot.length() > 0) {
                break;
            }
            robot.append(line).append('\n');
        }
        int errors = 0;
        for (AutoRoute r : routes) {
            for (Issue i : RouteValidator.check(r)) {
                if (i.isError()) {
                    errors++;
                }
            }
        }
        StringBuilder b = new StringBuilder("<div class=\"cols2 judges\">\n<div>\n<h2>The Robot</h2>\n");
        b.append(md(robot.toString(), Numbers.PLAIN));
        b.append("<ul>\n<li>Size: ").append(oneDecimal(BioBuzzConstants.Robot.LENGTH_IN)).append(" \u00d7 ").append(oneDecimal(BioBuzzConstants.Robot.WIDTH_IN))
                .append(" in. It may control at most ").append(GameRules.POLLEN_CAPACITY).append(" balls, POLLEN and NECTAR together.</li>\n");
        b.append("<li>Shooter: a flywheel and a feeder. The feeder pushes a POLLEN in only when the flywheel is fast enough: by hand it aims for ")
                .append(BioBuzzConstants.Shooter.MANUAL_TARGET_TPS).append(" speed-sensor counts per second and only feeds once the flywheel is ")
                .append("above ").append(BioBuzzConstants.Shooter.MANUAL_MIN_TPS).append(" counts per second.</li>\n</ul>\n");
        b.append("<h2>Sensors</h2>\n<ul>\n");
        b.append("<li><b>Limelight 3A camera</b> (back): reads the AprilTags on the HIVE. It tells the robot where it is on the field, which ")
                .append("cell is UP, and when the HIVE tips.</li>\n");
        b.append("<li><b>goBILDA Pinpoint</b> odometry (two free-spinning tracking wheels) and <b>Pedro Pathing</b>: the robot knows how far it drove and ")
                .append("follows planned paths.</li>\n");
        b.append("<li><b>Gyro</b> (IMU) for field-centric driving, and the <b>flywheel speed sensor</b>.</li>\n</ul>\n");
        b.append("</div>\n<div>\n<h2>AUTO (First 30 s)</h2>\n<ul>\n");
        b.append("<li>").append(routes.size()).append(" autos on the Driver Station menu, in groups: ");
        List<String> gs = new ArrayList<String>();
        for (String[] g : groups(routes)) {
            gs.add(g[0] + " (" + (Integer.parseInt(g[2]) - Integer.parseInt(g[1]) + 1) + ")");
        }
        b.append(esc(join(gs, ", "))).append(". We pick one with our alliance partner before each match.</li>\n");
        b.append("<li>Each auto is one entry in the code. From it a laptop program simulates the drive, estimates the time and points, ")
                .append("draws the pictures in this booklet, and checks the route against the game rules: walls, the HIVE, the FLOWERs, the ")
                .append("center line, POLLEN held and the 30 s. ").append(errors == 0 ? "All " + routes.size() + " pass with no error." : errors
                        + " errors are still open.").append("</li>\n");
        b.append("<li>When the partner tips our HIVE first, the robot waits until its camera <b>sees</b> the tip, never just for a time.</li>\n");
        b.append("</ul>\n<h2>TELEOP</h2>\n<ul>\n");
        b.append("<li><b>Auto-score:</b> the driver holds <b>").append(esc(buttonName(Controls.SHOOT_BUTTON)))
                .append("</b>; the robot drives to a safe spot in front of the UP cell, aims with the camera and shoots every POLLEN it holds.</li>\n");
        b.append("<li><b>Park assist:</b> the driver holds <b>").append(esc(buttonName(Controls.PARK_BUTTON)))
                .append("</b>; the robot drives into our LOADING ZONE at the end.</li>\n");
        b.append("<li>Field-centric driving (stick up = away from the driver). A backup TeleOp drives and shoots by hand if a sensor fails.</li>\n");
        b.append("</ul>\n");
        // how we test: in the right column, which has the room
        b.append("<h2>How We Test</h2>\n<ul>\n");
        b.append("<li>Unit tests on a laptop (no robot needed) check the route plans, the shot planner, the safety limits and that the ")
                .append("team docs match the code.</li>\n");
        b.append("<li>\"00 Robot Check\" tests every motor, servo and sensor, robot on blocks, after a change to a part or a cable.</li>\n");
        b.append("<li>The drawings, buttons and points in this booklet are made from the code. The times are estimates from speeds we have ")
                .append("not measured on the robot yet.</li>\n</ul>\n");
        b.append("</div>\n</div>\n");
        return new Page("judges", "Robot at a Glance for Judges", "Judges", b.toString());
    }

    private static Page matchLogPage() {
        StringBuilder b = new StringBuilder("<table class=\"log\">\n<thead><tr>");
        String[] cols = {"Match", "Alliance<br/>(RED / BLUE)", "Partner Team", "Auto Picked<br/>(Route #)", "Partner Tip<br/>Time Seen",
                "AUTO Result<br/>(Tip, LEAVE, PARK, HIDE)", "Final Score", "Problems, Driver Station Lines, and Notes"};
        for (String c : cols) {
            b.append("<th>").append(c).append("</th>");
        }
        b.append("</tr></thead>\n<tbody>\n");
        for (int i = 0; i < 15; i++) {
            b.append("<tr>");
            for (int c = 0; c < cols.length; c++) {
                b.append("<td></td>");
            }
            b.append("</tr>\n");
        }
        b.append("</tbody>\n</table>\n<p class=\"caption\">Write every PROBLEM line word for word. After the event, give this page to the ")
                .append("programmers.</p>\n");
        return new Page("match-log", "Match Log", "Notes", b.toString());
    }

    // ------------------------------------------------------------------------------------------------ helpers

    /** The Xbox name of a button set in Controls, e.g. "D-pad up". */
    private static String buttonName(org.firstinspires.ftc.teamcode.config.Button b) {
        return b == null ? "(not set)" : Control.of(b).shortName;
    }

    private static RouteAnalysis analysis(AutoRoute r, TimingModel timing) {
        AutoRoute red = r.forAlliance(Alliance.RED);
        return RouteAnalysis.of(red, new org.firstinspires.ftc.teamcode.logic.field.FieldModel(), timing);
    }

    private static String startTile(AutoRoute r) {
        return RouteStepList.of(r, Alliance.RED).startTile(Alliance.RED);
    }

    /**
     * An SVG ready to sit inside the page: no fixed size (CSS sets the width) and every id given {@code prefix}, so the many pictures on
     * one page do not share ids.
     */
    static String inlineSvg(String svg, String prefix) {
        String s = svg.replaceFirst("<\\?xml[^>]*>\\s*", "");
        s = s.replaceAll("(?s)<title>.*?</title>\\s*", "");  // hover notes of the steps: never printed, and too technical
        int end = s.indexOf('>');
        String root = s.substring(0, end).replaceAll("\\s(width|height)=\"[^\"]*\"", "");
        s = root + s.substring(end);
        s = s.replaceAll("id=\"([^\"]+)\"", "id=\"" + prefix + "-$1\"");
        s = s.replace("url(#", "url(#" + prefix + "-");
        s = s.replaceAll("href=\"#", "href=\"#" + prefix + "-");
        java.util.regex.Matcher m = java.util.regex.Pattern.compile("aria-labelledby=\"([^\"]+)\"").matcher(s);
        StringBuffer sb = new StringBuffer();
        while (m.find()) {
            StringBuilder ids = new StringBuilder();
            for (String id : m.group(1).trim().split("\\s+")) {
                ids.append(ids.length() == 0 ? "" : " ").append(prefix).append('-').append(id);
            }
            m.appendReplacement(sb, "aria-labelledby=\"" + ids + "\"");
        }
        m.appendTail(sb);
        return sb.toString().trim();
    }

    /** AUTO seconds as the match clock: 8.5 -> "2:21.5" (AUTO starts at 2:30). */
    static String clock(double autoSec) {
        double left = 150.0 - autoSec;
        int min = (int) Math.floor(left / 60.0 + 1e-9);
        double s = left - 60.0 * min;
        String ss = sec(s);
        if (s < 10.0 - 1e-9) {
            ss = "0" + ss;
        }
        return min + ":" + ss;
    }

    static String sec(double v) {
        String s = String.format(Locale.ROOT, "%.1f", v);
        return s.endsWith(".0") ? s.substring(0, s.length() - 2) : s;
    }

    private static String oneDecimal(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    private static String join(List<String> parts, String sep) {
        StringBuilder sb = new StringBuilder();
        for (String p : parts) {
            sb.append(sb.length() == 0 ? "" : sep).append(p);
        }
        return sb.toString();
    }

    static String esc(String s) {
        return MarkdownText.esc(s);
    }

    private static String upperFirst(String s) {
        return s.isEmpty() ? s : Character.toUpperCase(s.charAt(0)) + s.substring(1);
    }

    /** Marks a page whose content is taller than the page (the render script reads the mark with a headless browser). */
    private static final String OVERFLOW_CHECK = "window.addEventListener('load', function () {\n"
            + "  var bad = [];\n"
            + "  document.querySelectorAll('section.page').forEach(function (p) {\n"
            + "    var c = p.querySelector('.content');\n"
            + "    if (c && c.scrollHeight > c.clientHeight + 1) { p.setAttribute('data-overflow', 'yes'); bad.push(p.getAttribute('data-page')); }\n"
            + "  });\n"
            + "  document.body.setAttribute('data-overflow-pages', bad.join(' '));\n"
            + "});\n";

    /** Least height (in) of the two field pictures: they print at least {@link #MIN_FIELD_WIDTH_IN} wide. */
    static double minFieldHeightIn() {
        return MIN_FIELD_WIDTH_IN * RouteSvgRenderer.FIELD_VIEW_HEIGHT_PX / RouteSvgRenderer.FIELD_VIEW_WIDTH_PX;
    }

    private static final String CSS = ""
            + "@font-face { font-family: 'Roboto'; src: url('fonts/Roboto-Regular.ttf') format('truetype'); font-weight: normal; font-style: normal; }\n"
            + "@font-face { font-family: 'Roboto'; src: url('fonts/Roboto-Bold.ttf') format('truetype'); font-weight: bold; font-style: normal; }\n"
            + "@font-face { font-family: 'Roboto'; src: url('fonts/Roboto-Italic.ttf') format('truetype'); font-weight: normal; font-style: italic; }\n"
            + "@font-face { font-family: 'Roboto'; src: url('fonts/Roboto-BoldItalic.ttf') format('truetype'); font-weight: bold; font-style: italic; }\n"
            + "@page { size: 11in 8.5in; margin: 0.3in; }\n"
            + "@page :first { margin: 0; }\n"
            + "* { box-sizing: border-box; }\n"
            + "html, body { margin: 0; padding: 0; }\n"
            + "body { font-family: Roboto, Helvetica, Arial, sans-serif; font-size: 10pt; line-height: 1.22; color: #000000; -webkit-print-color-adjust: exact; print-color-adjust: exact; }\n"
            + ".page { position: relative; width: 10.4in; height: 7.86in; overflow: hidden; page-break-after: always; break-after: page; }\n"
            + ".page:last-of-type { page-break-after: auto; break-after: auto; }\n"
            + ".band { position: absolute; top: 0; left: 0; right: 0; height: 0.125in; background: " + DARK_BLUE + "; }\n"
            + ".page > header { position: absolute; top: 0.21in; left: 0; right: 0; }\n"
            + ".chip { display: inline-block; background: " + LIGHT_BLUE + "; color: " + DARK_BLUE + "; font-weight: bold; font-size: 8pt; letter-spacing: 0.05em; height: 0.21in; line-height: 0.21in; padding: 0 0.125in; border-radius: 0.105in; white-space: nowrap; }\n"
            + ".page > header h1 { font-size: 24pt; font-weight: bold; color: " + DARK_BLUE + "; margin: 0.03in 0 0; line-height: 1.15; white-space: nowrap; }\n"
            + ".title-rule { position: absolute; top: 0.86in; left: 0; right: 0; height: 0.0625in; background: " + LIGHT_BLUE + "; border-radius: 0.03125in; }\n"
            + ".content { position: absolute; top: 1.02in; bottom: 0.34in; left: 0; right: 0; overflow: hidden; }\n"
            + ".content > :last-child { margin-bottom: 0; }\n"
            + ".page > footer { position: absolute; bottom: 0; left: 0; right: 0; height: 0.25in; border-top: 0.75pt solid " + RULE_BLUE + "; font-size: 8pt; font-weight: bold; display: flex; justify-content: space-between; align-items: flex-end; }\n"
            + "h2 { font-size: 12pt; font-weight: bold; color: " + DARK_BLUE + "; margin: 7pt 0 3pt; line-height: 1.15; }\n"
            + "h2:first-child { margin-top: 0; }\n"
            + "h3 { font-size: 11pt; font-weight: bold; color: " + DARK_BLUE + "; margin: 0 0 3pt; }\n"
            + "p { margin: 0 0 4pt; }\n"
            + "b, strong { color: " + DARK_BLUE + "; }\n"
            + "ul, ol { margin: 0 0 4pt; padding-left: 16pt; }\n"
            + "li { margin: 0 0 2.5pt; }\n"
            + "li::marker { color: " + MEDIUM_BLUE + "; }\n"
            + "i, em { font-style: italic; }\n"
            + ".caption { font-size: 8pt; font-style: italic; margin-top: 3pt; }\n"
            + ".small { font-size: 8.5pt; }\n"
            + ".lbl { font-weight: bold; color: " + DARK_BLUE + "; }\n"
            + ".ds { font-family: Roboto, Helvetica, Arial, sans-serif; font-style: italic; background: " + CARD_BLUE + "; padding: 0 3pt; border-radius: 3pt; white-space: nowrap; margin: 0 1pt; }\n"
            + ".write-lines div { height: 0.3in; border-bottom: 0.75pt solid " + DARK_GRAY + "; }\n"
            + "ul.ticks, ol.ticks { list-style: none; padding-left: 0; }\n"
            + ".ticks > li { position: relative; padding-left: 19pt; margin-bottom: 4pt; }\n"
            + ".box { position: absolute; left: 0; top: 0.5pt; width: 11pt; height: 11pt; border: 1.3pt solid " + DARK_BLUE + "; border-radius: 2.5pt; background: #FFFFFF; }\n"
            + ".num { font-weight: bold; color: " + DARK_BLUE + "; }\n"
            + "ul.ticks.sub { margin: 2pt 0 1pt; padding-left: 0; }\n"
            + ".ticks.sub > li { padding-left: 15pt; margin-bottom: 1.5pt; }\n"
            + ".ticks.sub .box { width: 9pt; height: 9pt; top: 1pt; }\n"
            + ".cols2 { display: flex; gap: 0.3in; }\n"
            + ".cols2 > div { flex: 1 1 0; min-width: 0; }\n"
            + ".cols2.flow { display: block; columns: 2; column-gap: 0.3in; }\n"
            + ".cols2.flow li { break-inside: avoid; }\n"
            + "table { border-collapse: collapse; }\n"
            + "table.md, table.index, table.log { width: 100%; }\n"
            + "table.md { font-size: 9pt; margin-bottom: 5pt; }\n"
            + "th { background: " + DARK_BLUE + "; color: #FFFFFF; font-weight: bold; text-align: left; vertical-align: middle; }\n"
            + "th b { color: #FFFFFF; }\n"
            + "table.md th, table.md td { padding: 2pt 0.08in; vertical-align: top; text-align: left; border-bottom: 0.75pt solid " + RULE_BLUE + "; }\n"
            + "table.md th { vertical-align: middle; }\n"
            + "table tbody tr:nth-child(even) td, table.md tr:nth-child(odd) td { background: " + CARD_BLUE + "; }\n"
            + "table.md tr:nth-child(even) td { background: #FFFFFF; }\n"
            + ".pair figcaption { white-space: nowrap; }\n"
            + "table th:first-child { border-top-left-radius: 3pt; }\n"
            + "table th:last-child { border-top-right-radius: 3pt; }\n"
            + "table.tight td, table.tight th { padding: 1.2pt 0.08in; }\n"
            + "td.n, th.n { text-align: right; }\n"
            + "table.autos td:first-child { white-space: nowrap; }\n"
            + "#cover { width: 11in; height: 8.5in; background: " + DARK_BLUE + "; color: #FFFFFF; }\n"
            + "#cover .content { top: 0; bottom: 0; }\n"
            + "#cover b { color: #FFFFFF; }\n"
            + ".hexes { position: absolute; right: 0.6in; top: 1.1in; width: 3.7in; }\n"
            + ".cover-block { position: absolute; left: 0.6in; top: 0.75in; width: 6.3in; }\n"
            + ".cover-title { font-size: 44pt; font-weight: bold; margin: 0.14in 0 0; line-height: 1.05; }\n"
            + ".cover-sub { font-size: 16pt; margin: 0.06in 0 0.16in; }\n"
            + ".cover-program { font-size: 13pt; font-weight: bold; margin: 0; }\n"
            + ".cover-team { font-size: 13pt; margin: 0.03in 0 0; }\n"
            + ".cover-note { font-size: 9pt; font-style: italic; margin: 0.16in 0 0; max-width: 5.6in; }\n"
            + ".cover-label { font-size: 8pt; font-weight: bold; letter-spacing: 0.05em; margin: 0 0 3pt; }\n"
            + ".contents { position: absolute; left: 0.6in; top: 3.85in; width: 6.3in; }\n"
            + "table.toc { width: 100%; font-size: 9.5pt; }\n"
            + "table.toc td { padding: 1.3pt 4pt; border-bottom: 0.75pt solid rgba(255,255,255,0.18); background: none !important; color: #FFFFFF; }\n"
            + "table.toc td.pg { width: 0.75in; text-align: right; font-weight: bold; padding-right: 12pt; }\n"
            + "table.toc .sub { padding-left: 12pt; }\n"
            + ".safety { background: " + CARD_BLUE + "; border-radius: 0.08in; padding: 0.1in 0.18in; margin-bottom: 7pt; }\n"
            + ".safety p { margin: 0; }\n"
            + ".controller { margin-bottom: 2pt; }\n"
            + ".controller svg { display: block; margin: 0 auto; width: 100%; height: 3.75in; }\n"
            + "ul.notes { columns: 2; column-gap: 0.3in; font-size: 9pt; padding-left: 13pt; margin-top: 4pt; }\n"
            + "ul.notes li { break-inside: avoid; }\n"
            + "ol.flow-q { padding-left: 18pt; }\n"
            + "ol.flow-q > li { margin-bottom: 6pt; font-weight: bold; color: " + DARK_BLUE + "; }\n"
            + ".q { margin: 0 0 1pt; font-weight: bold; color: " + DARK_BLUE + "; }\n"
            + ".a { margin: 0; font-weight: normal; color: #000000; border-left: 2pt solid " + MEDIUM_BLUE + "; padding-left: 6pt; }\n"
            + "table.index { font-size: 8.5pt; line-height: 1.1; }\n"
            + "table.index th { font-size: 8.5pt; padding: 2pt 0.08in; line-height: 1.1; }\n"
            + "table.index td { padding: 0.6pt 0.08in; border-bottom: 0.75pt solid " + RULE_BLUE + "; }\n"
            + "table.index tr.first td { border-top: 1.5pt solid " + DARK_BLUE + "; }\n"
            + ".boxes .box-must { background: " + CARD_BLUE + "; border-radius: 0.08in; padding: 0.07in 0.16in; }\n"
            + ".boxes ul { padding-left: 13pt; margin: 0; }\n"
            + ".boxes { font-size: 9pt; line-height: 1.18; }\n"
            + "table.timeline td:first-child, table.timeline td:nth-child(2) { white-space: nowrap; }\n"
            + "table.timeline td:nth-child(3) { width: 34%; }\n"
            + "table.timeline td:nth-child(4) { width: 50%; }\n"
            + "table.timeline { font-size: 8.5pt; line-height: 1.15; }\n"
            + "table.timeline td { padding: 0.8pt 0.08in; vertical-align: middle; }\n"
            + "table.timeline .stx { line-height: 11pt; }\n"
            + "table.timeline .bcol { width: 15pt; }\n"
            + "table.timeline .badge { min-width: 11pt; height: 11pt; border-radius: 5.5pt; line-height: 9pt; }\n"
            + "table.timeline.dense td { padding: 0.3pt 0.08in; }\n"
            + "table.timeline.dense { font-size: 8pt; line-height: 1.1; }\n"
            + "table.timeline.dense .badge { min-width: 10pt; height: 10pt; border-radius: 5pt; line-height: 8pt; }\n"
            + "table.timeline.dense .stx { line-height: 10pt; }\n"
            + ".st { display: flex; align-items: flex-start; }\n"
            + ".ev { font-weight: bold; color: " + DARK_BLUE + "; }\n"
            + "#driver-station .content { font-size: 9.5pt; }\n"
            + ".route-layout { height: 100%; display: flex; flex-direction: column; }\n"
            + ".route-layout > * { flex: none; }\n"
            + ".page > header .facts { position: absolute; top: 0; right: 0; height: 0.21in; line-height: 0.21in; font-size: 9pt; white-space: nowrap; }\n"
            + ".place { font-size: 9pt; margin: 0 0 1pt; white-space: nowrap; overflow: hidden; }\n"
            + ".route-layout > .pair { flex: 1 1 auto; min-height: " + String.format(Locale.ROOT, "%.2f", minFieldHeightIn()) + "in; display: flex; justify-content: space-between; gap: 0.1in; margin-top: 2pt; }\n"
            + ".pair figure { position: relative; margin: 0; flex: 1 1 0; min-width: 0; display: flex; }\n"
            + ".pair figcaption { position: absolute; top: 0; left: 0; font-weight: bold; font-size: 9pt; line-height: 1.15; }\n"
            + ".pair figcaption span { font-weight: normal; font-style: italic; }\n"
            + ".pair figure.red figcaption { color: " + org.firstinspires.ftc.teamcode.config.AutoPlanning.Diagram.RENDER_INK_RED + "; }\n"
            + ".pair figure.blue figcaption { color: " + org.firstinspires.ftc.teamcode.config.AutoPlanning.Diagram.RENDER_INK_BLUE + "; }\n"
            + ".pair svg { display: block; flex: 1 1 0; min-width: 0; width: 100%; height: 100%; }\n"
            + ".partner-note { font-size: 8.5pt; line-height: 1.2; background: " + CARD_BLUE + "; border-radius: 0.06in; padding: 2pt 0.125in; margin: 3pt 0 2pt; }\n"
            + ".steps-head { font-size: 9pt; color: " + DARK_BLUE + "; margin: 3pt 0 1pt; }\n"
            + ".steps-head i { color: #000000; font-size: 8pt; }\n"
            + ".steps-head .full { float: right; font-size: 8pt; font-style: italic; color: " + STATUS + "; }\n"
            + "ol.steps { list-style: none; padding: 0; margin: 0 0 1pt; display: grid; grid-auto-flow: column; grid-template-rows: repeat(var(--rows), auto); grid-template-columns: repeat(3, minmax(0, 1fr)); column-gap: 0.22in; row-gap: 1pt; font-size: 8.5pt; }\n"
            + "ol.steps li { display: flex; align-items: flex-start; margin: 0; }\n"
            + ".bcol { flex: none; width: 17pt; }\n"
            + ".badge { display: inline-block; box-sizing: border-box; min-width: 12pt; height: 12pt; padding: 0 1pt; vertical-align: top; border: 1pt solid " + DARK_BLUE + "; border-radius: 6pt; text-align: center; font-size: 8pt; line-height: 10pt; font-weight: bold; color: " + DARK_BLUE + "; background: #FFFFFF; }\n"
            + ".badge.two { padding: 0 2.5pt; }\n"
            + ".stx { flex: 1 1 auto; line-height: 12pt; min-width: 0; }\n"
            + ".t { flex: none; margin-left: 5pt; white-space: nowrap; font-style: italic; color: " + DARK_BLUE + "; line-height: 12pt; }\n"
            + ".legend { margin-top: 2pt; }\n"
            + ".legend svg { display: block; width: 100%; height: auto; }\n"
            + ".trouble { font-size: 9.5pt; }\n"
            + ".trouble table.md { font-size: 9pt; }\n"
            + ".trouble table.md td, .trouble table.md th { padding: 1.4pt 0.08in; }\n"
            + ".trouble li { margin-bottom: 1pt; }\n"
            + ".trouble table.md td:first-child { width: 34%; }\n"
            + ".judges { font-size: 10.5pt; line-height: 1.28; }\n"
            + ".judges h2 { margin-top: 9pt; }\n"
            + ".judges li { margin-bottom: 4pt; }\n"
            + "table.log { font-size: 9pt; }\n"
            + "table.log th { padding: 3pt 0.08in; line-height: 1.1; }\n"
            + "table.log td { height: 0.38in; border-bottom: 0.75pt solid " + RULE_BLUE + "; }\n"
            + "table.log + p { margin-top: 6pt; }\n"
            + "@media screen { body { background: #8a8a8a; } .page { background: #FFFFFF; margin: 0.4in auto; outline: 0.3in solid #FFFFFF; } #cover { outline: none; } .page[data-overflow] { box-shadow: 0 0 0 0.35in #d00; } }\n";
}
