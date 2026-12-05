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
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * The drive team booklet: one HTML file (US Letter landscape, one topic per page) for the drive team, alliance partners and judges.
 * Every number comes from the code (routes, timing, buttons, constants). The match-day words are copied from their only home,
 * README.md (plus docs/AUTOS.md and docs/CONTROLS.md), at build time. {@code tools/render-booklet.sh} writes it and prints it to PDF.
 */
public final class DriveTeamBooklet {
    /** Team name on every page. */
    public static final String TEAM = "Team 38063 BIOBUZZ";
    /**
     * Width (in) of one field picture on a route page: two fit side by side in the 10.2 in printable width. Every route page draws
     * them at this one size (the field texts are sized for it: 18 px prints at about 8.2 pt).
     */
    static final double FIELD_WIDTH_IN = 4.85;
    /** Width (px) of the legend drawing on a route page (printed 10.2 in wide: its 14.5 px text is about 8.4 pt). */
    static final double LEGEND_WIDTH_PX = 1260.0;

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
        /** Short facts printed at the right of the title (HTML), or "". */
        final String headerFacts;
        /** The page number (1 = the cover). */
        public int number;

        Page(String id, String title, String kicker, String body) {
            this(id, title, kicker, body, "");
        }

        Page(String id, String title, String kicker, String body, String headerFacts) {
            this.id = id;
            this.title = title;
            this.kicker = kicker;
            this.body = body;
            this.headerFacts = headerFacts;
        }
    }

    /** The whole booklet as HTML; {@code commit} and {@code date} say what it was built from (printed in every footer). */
    public static String html(Sources src, String commit, String date) {
        return html(pages(src, new TimingModel()), commit, date);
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
        Page index = new Page("route-index", "All 36 autos at a glance", "Choosing the auto", "");
        pages.add(index);
        int partnerAt = pages.size();
        pages.add(null);
        int m2At = pages.size();
        pages.add(null);    // the PARTNER TEAMS pages name their route page: written once the route pages have numbers
        pages.add(null);
        int firstRoute = pages.size() + 1;
        for (AutoRoute r : routes) {
            pages.add(routePage(r, timing));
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
        Page filled = routeIndex(routes, timing, firstRoute);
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
                Page q = new Page(p.id, p.title, p.kicker, body, p.headerFacts);
                q.number = p.number;
                pages.set(i, q);
            }
        }
        Page cover = cover(pages, firstRoute, routes);
        cover.number = 1;
        pages.set(0, cover);
        return Collections.unmodifiableList(pages);
    }

    /** The pages as one printable HTML document. */
    public static String html(List<Page> pages, String commit, String date) {
        StringBuilder h = new StringBuilder(2 * 1024 * 1024);
        h.append("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\" />\n");
        h.append("<meta name=\"built-from-commit\" content=\"").append(esc(commit)).append("\" />\n");
        h.append("<meta name=\"built-on\" content=\"").append(esc(date)).append("\" />\n");
        h.append("<title>").append(esc(TEAM)).append(" - Drive Team Booklet</title>\n<style>\n").append(CSS).append("</style>\n</head>\n<body>\n");
        // "abc1234+changes": the build script saw code changes not yet committed
        String built = commit.endsWith("+changes")
                ? "built from commit " + commit.substring(0, commit.length() - "+changes".length()) + " plus changes not yet committed, on " + date
                : "built from commit " + commit + " on " + date;
        for (Page p : pages) {
            // a route page always has its facts under the title, so every route page looks the same
            boolean twoLines = !fitsOneLine(p) || p.id.startsWith("route-") && !p.id.equals("route-index");
            h.append("<section class=\"page").append(twoLines ? " two-line" : "").append("\" id=\"").append(esc(p.id)).append("\" data-page=\"")
                    .append(p.number).append("\" data-title=\"").append(esc(p.title)).append("\">\n");
            h.append("<header><h1>").append(esc(p.title)).append("</h1><div class=\"hright\">");
            if (!p.headerFacts.isEmpty()) {
                h.append("<span class=\"hfacts\">").append(p.headerFacts).append("</span>");
            }
            if (!p.kicker.isEmpty()) {
                h.append("<span class=\"kicker\">").append(esc(p.kicker)).append("</span>");
            }
            h.append("</div></header>\n<div class=\"content\">\n").append(p.body).append("</div>\n");
            h.append("<footer><span>").append(esc(TEAM)).append(" - page ").append(p.number).append("</span><span class=\"built\">")
                    .append(esc(built)).append("</span></footer>\n</section>\n");
        }
        h.append("<script>\n").append(OVERFLOW_CHECK).append("</script>\n</body>\n</html>\n");
        return h.toString();
    }

    /** Title size (pt) on one line with the facts and the label beside it. */
    static final double TITLE_PT = 18.0;

    /**
     * True if the title, the facts and the label fit on one line at {@link #TITLE_PT}. If not, the facts go on a second line under the
     * title: every page title stays the same size.
     */
    static boolean fitsOneLine(Page p) {
        double avail = 10.2 * 72.0 - 8.0;
        String facts = p.headerFacts.replaceAll("<[^>]+>", "").replace("&nbsp;", " ");
        double factsW = facts.isEmpty() ? 0.0 : TextMetrics.width(facts, 10.0, false) + 10.0;
        double kickerW = p.kicker.isEmpty() ? 0.0 : TextMetrics.width(p.kicker.toUpperCase(Locale.ROOT), 8.5, true, 0.43) + 24.0;
        double titleW = TextMetrics.width(p.title, TITLE_PT, true);
        return titleW + factsW + kickerW <= avail;
    }

    // ------------------------------------------------------------------------------------------------ cover and checklists

    private static Page cover(List<Page> pages, int firstRoute, List<AutoRoute> routes) {
        StringBuilder b = new StringBuilder();
        b.append("<div class=\"cover\">\n<p class=\"big\">").append(esc(TEAM)).append("</p>\n<p class=\"sub\">Drive Team Booklet</p>\n");
        b.append("<p class=\"game\">FIRST Tech Challenge 2026-27, game BIOBUZZ</p>\n");
        b.append("<p class=\"note\">Everything in this booklet is made from the robot code by our build script: the routes, points and ")
                .append("buttons match the code it was built from (see the bottom of each page). The times are estimates until we measure them on ")
                .append("the robot. Print it again after a code change. US Letter, landscape. It reads in black and white too.</p>\n");
        b.append("</div>\n<div class=\"contents\">\n<h2>Contents</h2>\n<table class=\"toc\">\n");
        int lastRoute = firstRoute + routes.size() - 1;
        for (Page p : pages) {
            if (p == null || p.id.startsWith("route-") && !p.id.equals("route-index")) {
                if (p != null && p.number == firstRoute) {
                    tocRow(b, firstRoute + "-" + lastRoute, "Route pages: one per auto, RED and BLUE side by side, with the steps");
                    for (String[] g : groups(routes)) {
                        tocRow(b, (firstRoute + Integer.parseInt(g[1]) - 1) + "-" + (firstRoute + Integer.parseInt(g[2]) - 1),
                                "&nbsp;&nbsp;&nbsp;" + esc(g[0]) + " (" + range(g) + ")", true);
                    }
                }
                continue;
            }
            tocRow(b, String.valueOf(p.number), p.title);
        }
        b.append("</table>\n</div>\n");
        return new Page("cover", TEAM + " - Drive Team Booklet", "", b.toString());
    }

    private static void tocRow(StringBuilder b, String number, String title) {
        tocRow(b, number, esc(title), true);
    }

    private static void tocRow(StringBuilder b, String number, String titleHtml, boolean html) {
        b.append("<tr><td class=\"pg\">").append(esc(number)).append("</td><td>").append(titleHtml).append("</td></tr>\n");
    }

    private static Page matchChecklist(Sources src) {
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n");
        b.append("<h2>Before every match</h2>\n");
        b.append(md(MarkdownText.section(src.readme, "Before every match"), Numbers.TICK));
        b.append("</div>\n<div>\n<h2>After the auto: BioBuzzRobot</h2>\n");
        b.append(md(MarkdownText.section(src.readme, "After the auto"), Numbers.TICK));
        b.append("<h2>During TeleOp</h2>\n").append(md(MarkdownText.section(src.readme, "During TeleOp"), Numbers.TICK));
        b.append("<h2>After the match</h2>\n").append(md(MarkdownText.section(src.readme, "After the match"), Numbers.TICK));
        b.append("</div>\n</div>\n");
        return new Page("checklist-match", "Match checklist", "Checklist", b.toString());
    }

    private static Page eventChecklist(Sources src) {
        String matchDay = MarkdownText.intro(MarkdownText.section(src.readme, "Match day"));
        StringBuilder b = new StringBuilder("<div class=\"safety\">").append(md(matchDay, Numbers.PLAIN)).append("</div>\n");
        b.append("<h2>Before an event</h2>\n<div class=\"cols2 flow\">\n");
        b.append(md(MarkdownText.section(src.readme, "Before an event"), Numbers.TICK));
        b.append("</div>\n");
        // the rest of the page: lines to write on (what went wrong at this event, what to bring next time)
        b.append("<h2>Notes for this event</h2>\n<div class=\"write-lines\">");
        for (int i = 0; i < 6; i++) {
            b.append("<div></div>");
        }
        b.append("</div>\n");
        return new Page("checklist-event", "Before an event, and safety", "Checklist", b.toString());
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
        String who = pad == 1 ? "gamepad 1 (driver)" : "gamepad 2 (optional)";
        return new Page("controller-" + (opMode == OpMode.BIOBUZZ_ROBOT ? "biobuzz" : "manual") + "-" + pad,
                opMode.driverStationName + " (" + opMode.role + ") - " + who, "Controllers", b.toString());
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

    /** "TIP 1", "TIP 2", "NO SHOT" (the menu name's first word), or "PARTNER TEAMS". */
    static String groupOf(AutoRoute r) {
        if (r.id().equals(PartnerTeamRoutes.M2) || r.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
            return "PARTNER TEAMS";
        }
        String name = RouteMenuNames.of(r);
        int colon = name.indexOf(':');
        return colon > 0 ? name.substring(0, colon) : name;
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
        return g[1].equals(g[2]) ? "route " + g[1] : "routes " + g[1] + "-" + g[2];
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
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n<h2>Ask these questions in order</h2>\n<ol class=\"flow-q\">\n");
        question(b, "Is the partner TEAM M or COASTSIDE CIRCUITS?",
                "TEAM M: <b>route " + m2 + "</b>. COASTSIDE CIRCUITS: <b>route " + wb + "</b>. Read their page together (" + esc(teamPages) + ").");
        question(b, "Is our shooter broken?",
                "<b>NO SHOT, " + range(noShot) + "</b>: the robot only leaves the wall and parks or hides. Route " + leave
                        + " starts at tile " + startTile(RouteCatalog.byId(SelfTipRoutes.LEAVE_PARK)) + ", the same start as the basic TIP 1 auto (route "
                        + basic + ").");
        question(b, "Does the partner shoot into our HIVE first and tip it?",
                "No, or not sure: <b>TIP 1, " + range(tip1) + "</b>. Our 4 pre-loads tip it; we wait for nobody. Route " + basic
                        + " (shoot 4, park) is the basic one.<br/>Yes: <b>TIP 2, " + range(tip2) + "</b>. Ask when their tip is done. It must be "
                        + "before the route's <b>tip by</b> time (" + sec(tipBy[0]) + " to " + sec(tipBy[1]) + " s, see the list on the next page).");
        question(b, "Does our Limelight camera work?",
                "If not, only TIP 1 and NO SHOT routes: the Auto Route Picker refuses the routes that wait for the tip, and a second volley "
                        + "needs the camera too.");
        question(b, "Does the partner need the whole LOADING ZONE?",
                "Pick the <b>HIDE</b> twin: the route right after the PARK route in the list, the same steps, but it hides at the end "
                        + "(no PARK points)" + hideCrossings(routes, timing) + ".");
        question(b, "Look at both pictures on the route page.",
                "The BLUE route is the RED one turned half a turn, not a mirror image. Agree on where both robots drive.");
        b.append("</ol>\n</div>\n<div>\n<h2>At the field</h2>\n");
        b.append(md(MarkdownText.section(src.readme, "Choosing the auto"), Numbers.TICK));
        b.append("</div>\n</div>\n");
        return new Page("choose-guide", "Choosing the auto", "Choosing the auto", b.toString());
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

    private static Page routeIndex(List<AutoRoute> routes, TimingModel timing, int firstRoutePage) {
        StringBuilder b = new StringBuilder("<table class=\"index\">\n<thead><tr><th>#</th><th>Menu name on the Driver Station</th>")
                .append("<th>Start tile<br/>RED / BLUE</th><th>Ends</th><th>Time</th><th>AUTO<br/>points</th><th>Partner must<br/>tip by</th>")
                .append("<th>Page</th></tr></thead>\n<tbody>\n");
        String lastGroup = "";
        for (int i = 0; i < routes.size(); i++) {
            AutoRoute r = routes.get(i);
            RouteStepList s = RouteStepList.forBoth(r, timing);
            String g = groupOf(r);
            b.append("<tr").append(g.equals(lastGroup) ? "" : " class=\"first\"").append("><td class=\"n\">").append(i + 1).append("</td><td>")
                    .append(esc(s.menuName())).append("</td><td>").append(esc(s.startTile(Alliance.RED))).append(" / ")
                    .append(esc(s.startTile(Alliance.BLUE))).append("</td><td>").append(esc(s.ending())).append("</td><td>")
                    .append(esc(s.timeText().replace(" of 30 s", ""))).append("</td><td class=\"n\">").append(s.points()).append("</td><td>")
                    .append(esc(tipBy(analysis(r, timing)))).append("</td><td class=\"n\">").append(firstRoutePage + i).append("</td></tr>\n");
            lastGroup = g;
        }
        b.append("</tbody>\n</table>\n");
        b.append("<p class=\"small\">Times are estimates from speeds not yet measured on the robot: compare routes with them, but do not ")
                .append("trust them to the second. Points are our robot's only (LEAVE ").append(GameRules.LEAVE_POINTS).append(", PARK ")
                .append(GameRules.PARK_POINTS).append(", ").append(GameRules.TIP_POINTS)
                .append(" for a HIVE tip our volley makes); POLLEN in the HIVE and a partner's tip are not counted. Tip-by times already keep ")
                .append(sec(PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC)).append(" s to spare. Route 35 is M\u00b2 (the Driver Station writes M^2).</p>\n");
        return new Page("route-index", "All " + routes.size() + " autos at a glance", "Choosing the auto", b.toString());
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
                cross.add("route " + (i + 1) + " at " + sec(t[0]) + "-" + sec(t[1]) + " s");
            }
        }
        if (cross.isEmpty()) {
            return ", and never enters it";
        }
        return " (" + join(cross, ", ") + (cross.size() == 1 ? " crosses" : " cross") + " the zone on the way"
                + (cross.size() < hides ? "; the others never enter it)" : ")");
    }

    /** "-", "any time" or "19.1 s". */
    private static String tipBy(RouteAnalysis a) {
        if (!a.partnerTipAssumed()) {
            return "-";
        }
        return Double.isInfinite(a.latestPartnerTipSec()) ? "any time" : sec(PartnerTeamRoutes.quotedLatestTip(a)) + " s";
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
        b.append("<h2>Our robot</h2>\n<ul>\n");
        b.append("<li>A mecanum robot, ").append(oneDecimal(BioBuzzConstants.Robot.LENGTH_IN)).append(" x ")
                .append(oneDecimal(BioBuzzConstants.Robot.WIDTH_IN)).append(" in. Intake at the front, shooter and camera at the back.</li>\n");
        b.append("<li>Starts with ").append(GameRules.PRELOAD_POLLEN).append(" POLLEN and holds at most ").append(GameRules.POLLEN_CAPACITY)
                .append(". It shoots into the UP cell of our HIVE from about ").append(Math.round(BioBuzzConstants.Shooter.TUNER_START_RANGE_IN))
                .append(" in away.</li>\n");
        b.append("<li>Its camera (Limelight) sees the HIVE tags: it knows where it is and which cell is UP, and it sees the HIVE tip.</li>\n");
        b.append("<li>").append(routes.size()).append(" autos. We pick one with you before the match.</li>\n</ul>\n");
        b.append("<h2>What we can do in AUTO</h2>\n<table class=\"md autos\">\n<tr><th>Autos</th><th>What our robot does</th><th>What we need from you</th></tr>\n");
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
        b.append("<h2>Where we park</h2>\n<ul>\n");
        b.append("<li><b>PARK</b>: at the end of our LOADING ZONE nearer the HIVE, about ").append(oneDecimal(parkDepth))
                .append(" in into it. About ").append(oneDecimal(zoneFree)).append(" in of the zone stay free for you at the other end.</li>\n");
        b.append("<li><b>HIDE</b>: if you need the whole LOADING ZONE, we pick the HIDE twin: it ends out of the zone")
                .append(hideCrossings(routes, timing)).append(".</li>\n</ul>\n");
        b.append("</div>\n<div>\n<h2>TIP 2: when you tip our HIVE</h2>\n");
        b.append("<table class=\"md tight\">\n<tr><th>#</th><th>Auto</th><th>We start</th><th>We are ready at</th><th>You tip by</th></tr>\n");
        for (int i = Integer.parseInt(tip2[1]); i <= Integer.parseInt(tip2[2]); i++) {
            AutoRoute r = routes.get(i - 1);
            RouteAnalysis a = analysis(r, timing);
            b.append("<tr><td class=\"n\">").append(i).append("</td><td>").append(esc(RouteMenuNames.of(r).replace("TIP 2: ", "")))
                    .append("</td><td>").append(esc(startTile(r))).append("</td><td>").append(sec(PartnerTeamRoutes.waitStart(a)))
                    .append(" s</td><td><b>").append(esc(tipBy(a))).append("</b></td></tr>\n");
        }
        b.append("</table>\n<p class=\"small\">Tiles for RED (BLUE is turned half a turn: B6 becomes E1). Seconds from the start of AUTO. ")
                .append("Tip-by times already keep ").append(sec(PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC)).append(" s to spare. ")
                .append("If our camera does not see the tip in time, our robot skips its shot and still parks (PARK routes) or hides (HIDE routes).</p>\n");
        b.append("<h2>Tell us before the match</h2>\n<ul class=\"ticks\">\n");
        for (String q : new String[] {"Does your auto shoot into our HIVE? When is your tip done (seconds of AUTO)?",
                "Where do you start, and where do you drive?", "Where do you park? Do you need the whole LOADING ZONE?",
                "Does your robot need any area at a certain time?"}) {
            b.append("<li><span class=\"box\"></span>").append(esc(q)).append("</li>\n");
        }
        b.append("</ul>\n</div>\n</div>\n");
        return new Page("partner","For our alliance partner", "Alliance partner", b.toString());
    }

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
        must.add("Tip our HIVE by <b>" + sec(f.latestTipToTellSec) + " s</b> at the latest (planned: " + sec(f.tipSec) + " s, " + clock(f.tipSec)
                + " on the match clock). Our robot waits until " + sec(f.giveUpSec) + " s: its camera needs about " + sec(sure)
                + " s to be sure of a tip, and the tip-by time keeps " + sec(PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC) + " s to spare.");
        if (m2) {
            must.add("After your first volley into the audience cell (BLUE: rear cell) tips the HIVE, shoot your next 4 into the rear cell "
                    + "(BLUE: audience cell) as usual. We shoot only " + f.shots + " of our " + GameRules.PRELOAD_POLLEN
                    + " POLLEN, so the rear cell holds " + (f.shots + 4) + " and does not tip.");
            must.add("Park at the corner end of the LOADING ZONE (by about " + sec(PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC) + " s): ours parks only "
                    + oneDecimal(f.parkDepthIn) + " in into the HIVE end, so " + oneDecimal(f.zoneFreeIn) + " in stay free for you.");
            mustNot.add("Put an 8th POLLEN into the rear cell (BLUE: audience cell) before <b>" + sec(f.outFromUnderHiveSec) + " s</b>: our robot "
                    + "is under the HIVE, or where its POLLEN fall, until then.");
            mustNot.add("Tip late: if you have not tipped by " + sec(f.latestTipToTellSec) + " s, do not tip until <b>" + sec(f.noLateTipUntilSec)
                    + " s</b> (our robot has given up and drives under the HIVE).");
            mustNot.add("Still be in our side corridor (between the HIVE and our alliance wall) at <b>" + sec(f.inTeamMCorridorSec)
                    + " s</b>: our robot drives into it then.");
        } else {
            must.add("Be <b>parked by " + sec(f.partnerParkedBySec) + " s</b> (" + clock(f.partnerParkedBySec) + "): at the zone's HIVE end, "
                    + "against the side wall, reaching no more than <b>" + oneDecimal(f.partnerZoneDepthIn) + " in</b> into the zone.");
            mustNot.add("Still be crossing to the zone at " + sec(f.partnerParkedBySec) + " s: our robot drives through your crossing from "
                    + sec(f.inPartnerCrossingSec) + " s.");
            mustNot.add("Reach more than " + oneDecimal(f.partnerZoneDepthIn) + " in into the zone: our robot parks " + oneDecimal(f.parkGapIn)
                    + " in from you, on the rear-wall side (BLUE: the audience-wall side).");
        }
        b.append("<div class=\"cols2 boxes\">\n<div class=\"box-must\"><h3>").append(esc(partner)).append(" must</h3>\n<ul>\n");
        for (String s : must) {
            b.append("<li>").append(s).append("</li>\n");
        }
        b.append("</ul>\n</div>\n<div class=\"box-must\"><h3>").append(esc(partner)).append(" must not</h3>\n<ul>\n");
        for (String s : mustNot) {
            b.append("<li>").append(s).append("</li>\n");
        }
        b.append("</ul>\n</div>\n</div>\n");
        b.append("<h2>Timeline</h2>\n<table class=\"md timeline\">\n<tr><th>Match clock</th><th>AUTO s</th><th>").append(esc(partner))
                .append(" (from their match video)</th><th>Our robot (plan)</th></tr>\n");
        List<Object[]> rows = new ArrayList<Object[]>();
        for (RouteStepList.Line l : steps.lines()) {
            String text = l.text;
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
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_AT_REAR_FLOWER_SEC, PartnerTeamRoutes.TEAM_M_AT_REAR_FLOWER_SEC,
                    "In front of the rear FLOWER, ready to shoot", ""});
            rows.add(new Object[] {f.outFromUnderHiveSec, f.outFromUnderHiveSec, "", event("Out from under the HIVE")});
            rows.add(new Object[] {f.inTeamMCorridorSec, f.inTeamMCorridorSec, "", event("Enters our side corridor (TEAM M has left it)")});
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
        for (Object[] r : rows) {
            double t0 = (Double) r[0];
            double t1 = (Double) r[1];
            boolean span = t1 - t0 >= 0.05;
            b.append("<tr><td>").append(span ? clock(t0) + " to " + clock(t1) : clock(t0)).append("</td><td>")
                    .append(span ? sec(t0) + " to " + sec(t1) : sec(t0)).append("</td><td>").append(r[2]).append("</td><td>").append(r[3])
                    .append("</td></tr>\n");
        }
        b.append("</table>\n");
        b.append("<p class=\"small\">Match clock: AUTO starts at 2:30 and ends at 2:00, so AUTO second = 150 - the clock in seconds. ")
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
        return esc(text).replaceAll("(tile|BLUE:|RED) ([A-F][1-6])\\b", "$1&nbsp;$2");
    }

    /** Something that happens with no step of its own (bold, the same on both partner pages). */
    private static String event(String text) {
        return "<span class=\"ev\">" + esc(text) + "</span>";
    }

    // ------------------------------------------------------------------------------------------------ route pages

    private static Page routePage(AutoRoute route, TimingModel timing) {
        int n = RouteCatalog.menuNumber(route.id());
        RouteStepList steps = RouteStepList.forBoth(route, timing);
        StringBuilder b = new StringBuilder();
        String facts = "Ends: <b>" + esc(steps.ending()) + "</b> &nbsp;|&nbsp; " + esc(steps.timeText()) + " &nbsp;|&nbsp; <b>" + steps.points()
                + "</b>" + esc(steps.pointsText().substring(String.valueOf(steps.points()).length()));
        b.append("<div class=\"pair\">\n");
        for (Alliance a : new Alliance[] {Alliance.RED, Alliance.BLUE}) {
            b.append("<figure class=\"").append(a.name().toLowerCase(Locale.ROOT)).append("\"><figcaption>").append(a).append(" alliance - start tile ")
                    .append(esc(steps.startTile(a))).append("</figcaption>")
                    .append(inlineSvg(RouteSvgRenderer.renderField(route, a, timing), "r" + n + a.name().toLowerCase(Locale.ROOT).charAt(0)))
                    .append("</figure>\n");
        }
        b.append("</div>\n");
        if (!steps.partnerNote().isEmpty()) {
            b.append("<p class=\"partner-note\">").append(esc(steps.partnerNote())).append("</p>\n");
        }
        // one list for both pictures: one column under both when it fits, else two columns under one heading
        boolean oneColumn = oneColumnFits(steps);
        b.append("<p class=\"steps-head\">Steps (the same for RED and BLUE; seconds from the start of AUTO)</p>\n");
        // two columns: the first half of the steps on the left, the rest on the right (1-5 / 6-10), always split the same way
        b.append("<ol class=\"steps").append(oneColumn ? " one\"" : "\" style=\"grid-template-rows: repeat("
                + (steps.lines().size() + 1) / 2 + ", auto)\"").append(">\n");
        for (RouteStepList.Line l : steps.lines()) {
            b.append("<li>").append(badge(l.number)).append("<span class=\"stx\">").append(stepHtml(l.text)).append(" <span class=\"t\">(")
                    .append(esc(l.timeText())).append(")</span></span></li>\n");
        }
        b.append("</ol>\n");
        b.append("<div class=\"legend\">").append(inlineSvg(RouteSvgRenderer.renderLegend(route, Alliance.RED, timing, LEGEND_WIDTH_PX), "lg" + n))
                .append("</div>\n");
        // a long list beside a partner note: a little smaller words, so the pictures keep their full size like every other page
        boolean dense = !oneColumn && !steps.partnerNote().isEmpty() && steps.lines().size() >= 10;
        return new Page("route-" + n, steps.title(), "", "<div class=\"route-layout" + (dense ? " dense" : "") + "\">\n" + b + "</div>\n", facts);
    }

    /** Lines (9 pt) the steps take in one full-width column, and the most a route page has room for under the pictures. */
    static boolean oneColumnFits(RouteStepList steps) {
        double width = 10.2 * 72.0 - 22.0;      // pt: the page width less the number column
        int lines = 0;
        for (RouteStepList.Line l : steps.lines()) {
            lines += (int) Math.ceil(TextMetrics.width(l.text + " (" + l.timeText() + ")", 9.0, false) / width);
        }
        int room = steps.partnerNote().isEmpty() ? 8 : 6;
        return lines <= room;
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
        return new Page("driver-station", "Driver Station messages", "At the field", b.toString());
    }

    private static Page troubleshootingPage(Sources src) {
        String trouble = MarkdownText.intro(MarkdownText.section(src.readme, "Troubleshooting"));
        StringBuilder b = new StringBuilder(md(trouble, Numbers.PLAIN));
        b.append("<h2>Camera check</h2>\n").append(md(MarkdownText.section(src.readme, "Camera check"), Numbers.PLAIN));
        return new Page("troubleshooting", "Quick troubleshooting", "At the field", "<div class=\"trouble\">" + b + "</div>\n");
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
        StringBuilder b = new StringBuilder("<div class=\"cols2 judges\">\n<div>\n<h2>The robot</h2>\n");
        b.append(md(robot.toString(), Numbers.PLAIN));
        b.append("<ul>\n<li>Size: ").append(oneDecimal(BioBuzzConstants.Robot.LENGTH_IN)).append(" x ").append(oneDecimal(BioBuzzConstants.Robot.WIDTH_IN))
                .append(" in. It holds at most ").append(GameRules.POLLEN_CAPACITY).append(" POLLEN.</li>\n");
        b.append("<li>Shooter: a flywheel and a feeder. The feeder pushes a POLLEN in only when the flywheel is fast enough: by hand it aims for ")
                .append(BioBuzzConstants.Shooter.MANUAL_TARGET_TPS).append(" speed-sensor counts per second and only feeds once the flywheel is ")
                .append("above ").append(BioBuzzConstants.Shooter.MANUAL_MIN_TPS).append(" counts per second.</li>\n</ul>\n");
        b.append("<h2>Sensors</h2>\n<ul>\n");
        b.append("<li><b>Limelight 3A camera</b> (back): reads the AprilTags on the HIVE. It tells the robot where it is on the field, which ")
                .append("cell is UP, and when the HIVE tips.</li>\n");
        b.append("<li><b>goBILDA Pinpoint</b> odometry (two free-spinning tracking wheels) and <b>Pedro Pathing</b>: the robot knows how far it drove and ")
                .append("follows planned paths.</li>\n");
        b.append("<li><b>Gyro</b> (IMU) for field-centric driving, and the <b>flywheel speed sensor</b>.</li>\n</ul>\n");
        b.append("<h2>How we test</h2>\n<ul>\n");
        b.append("<li>Unit tests on a laptop (no robot needed) check the route plans, the shot planner, the safety limits and that the ")
                .append("team docs match the code.</li>\n");
        b.append("<li>\"00 Robot Check\" tests every motor, servo and sensor, robot on blocks, after a change to a part or a cable.</li>\n");
        b.append("<li>The drawings, buttons and points in this booklet are made from the code. The times are estimates from speeds we have ")
                .append("not measured on the robot yet.</li>\n</ul>\n");
        b.append("</div>\n<div>\n<h2>AUTO (first 30 s)</h2>\n<ul>\n");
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
        b.append("</ul>\n</div>\n</div>\n");
        return new Page("judges", "Robot at a glance (for judges)", "Judges", b.toString());
    }

    private static Page matchLogPage() {
        StringBuilder b = new StringBuilder("<table class=\"log\">\n<thead><tr>");
        String[] cols = {"Match", "Alliance<br/>R / B", "Partner team", "Auto picked<br/>(route #)", "Partner tip<br/>time seen",
                "AUTO result<br/>(tip, LEAVE, PARK, HIDE)", "Final score", "Problems, Driver Station lines, notes"};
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
        b.append("</tbody>\n</table>\n<p class=\"small\">Write every PROBLEM line word for word. After the event, give this page to the ")
                .append("programmers.</p>\n");
        return new Page("match-log", "Match log", "Notes", b.toString());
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

    /** Marks a page whose content is taller than the page (the render script reads the mark with a headless browser). */
    private static final String OVERFLOW_CHECK = "window.addEventListener('load', function () {\n"
            + "  var bad = [];\n"
            + "  document.querySelectorAll('section.page').forEach(function (p) {\n"
            + "    var c = p.querySelector('.content');\n"
            + "    if (c && c.scrollHeight > c.clientHeight + 1) { p.setAttribute('data-overflow', 'yes'); bad.push(p.getAttribute('data-page')); }\n"
            + "  });\n"
            + "  document.body.setAttribute('data-overflow-pages', bad.join(' '));\n"
            + "});\n";

    private static final String CSS = ""
            + "@page { size: 11in 8.5in; margin: 0.4in; }\n"
            + "* { box-sizing: border-box; }\n"
            + "html, body { margin: 0; padding: 0; }\n"
            + "body { font-family: Helvetica, Arial, sans-serif; font-size: 10pt; line-height: 1.25; color: #000;"
            + " -webkit-print-color-adjust: exact; print-color-adjust: exact; }\n"
            + ".page { position: relative; width: 10.2in; height: 7.66in; overflow: hidden; page-break-after: always; break-after: page; }\n"
            + ".page:last-of-type { page-break-after: auto; break-after: auto; }\n"
            + ".page > header { position: absolute; top: 0; left: 0; right: 0; height: 0.5in; border-bottom: 1.5pt solid #000;"
            + " display: flex; align-items: flex-end; justify-content: space-between; padding-bottom: 4pt; }\n"
            + ".page > header h1 { font-size: 18pt; margin: 0; line-height: 1.1; }\n"
            + ".hright { display: flex; align-items: flex-end; white-space: nowrap; }\n"
            + ".hfacts { font-size: 10pt; margin-left: 10pt; }\n"
            + "#cover > header { display: none; }\n"
            + ".page.two-line > header { height: 0.66in; flex-direction: column; align-items: flex-start; justify-content: flex-end; }\n"
            + ".page.two-line .hright { margin-top: 3pt; }\n"
            + ".page.two-line .hfacts { margin-left: 0; }\n"
            + ".page.two-line > .content { top: 0.74in; }\n"
            + "#cover > .content { top: 0; }\n"
            + ".kicker { font-size: 8.5pt; font-weight: bold; text-transform: uppercase; letter-spacing: 0.05em; border: 1pt solid #000;"
            + " padding: 1pt 5pt; white-space: nowrap; margin-left: 12pt; }\n"
            + ".content { position: absolute; top: 0.6in; bottom: 0.3in; left: 0; right: 0; overflow: hidden; }\n"
            // the space under the last line is not needed: the footer line is below it
            + ".content > :last-child { margin-bottom: 0; }\n"
            + ".page > footer { position: absolute; bottom: 0; left: 0; right: 0; height: 0.2in; border-top: 0.5pt solid #000; font-size: 8pt;"
            + " display: flex; justify-content: space-between; align-items: flex-end; }\n"
            + ".page > footer .built { color: #333; }\n"
            + "h2 { font-size: 12.5pt; margin: 6pt 0 3pt; }\n"
            + "h2:first-child { margin-top: 0; }\n"
            + "h3 { font-size: 10.5pt; margin: 4pt 0 2pt; }\n"
            + "p { margin: 0 0 4pt; }\n"
            + "ul, ol { margin: 0 0 4pt; padding-left: 16pt; }\n"
            + "li { margin: 0 0 2.5pt; }\n"
            + ".ds { font-family: Consolas, 'Courier New', monospace; font-size: 0.92em; border: 0.5pt solid #777; padding: 0 2pt; border-radius: 2pt;"
            + " white-space: nowrap; margin: 0 1.5pt; }\n"
            // a line with a screen-text box gets a little more height, so boxes on lines next to each other never touch
            + "p:has(.ds), li:has(.ds) { line-height: 1.36; }\n"
            + ".write-lines div { height: 0.3in; border-bottom: 0.6pt solid #000; }\n"
            + "ul.ticks, ol.ticks { list-style: none; padding-left: 0; }\n"
            + ".ticks > li { position: relative; padding-left: 20pt; margin-bottom: 4pt; }\n"
            + ".box { position: absolute; left: 0; top: 0.5pt; width: 11pt; height: 11pt; border: 1.3pt solid #000; }\n"
            + ".num { font-weight: bold; }\n"
            + "ul.ticks.sub { margin: 2pt 0 1pt; padding-left: 0; }\n"
            + ".ticks.sub > li { padding-left: 15pt; margin-bottom: 1.5pt; }\n"
            + ".ticks.sub .box { width: 9pt; height: 9pt; top: 1pt; }\n"
            + ".cols2 { display: flex; gap: 0.3in; }\n"
            + ".cols2 > div { flex: 1 1 0; min-width: 0; }\n"
            + ".cols2.flow { display: block; columns: 2; column-gap: 0.3in; }\n"
            + ".cols2.flow li { break-inside: avoid; }\n"
            + ".small { font-size: 8.5pt; }\n"
            + "table { border-collapse: collapse; }\n"
            + "table.md { width: 100%; font-size: 9pt; margin-bottom: 5pt; }\n"
            + "table.md th, table.md td { border: 0.6pt solid #000; padding: 2pt 4pt; vertical-align: top; text-align: left; }\n"
            + "table.md th { background: #e6e6e6; }\n"
            + "table.tight td, table.tight th { padding: 1.2pt 4pt; }\n"
            + "td.n { text-align: right; }\n"
            + "table.autos td:first-child { white-space: nowrap; }\n"
            // cover
            + ".cover { text-align: center; margin-top: 0.45in; }\n"
            + ".cover .big { font-size: 40pt; font-weight: bold; margin: 0; }\n"
            + ".cover .sub { font-size: 28pt; margin: 0 0 8pt; }\n"
            + ".cover .game { font-size: 13pt; margin: 0 0 8pt; }\n"
            + ".cover .note { font-size: 9.5pt; max-width: 7.6in; margin: 0 auto 10pt; }\n"
            + ".contents { width: 7.2in; margin: 0 auto; }\n"
            + ".contents h2 { font-size: 13pt; border-bottom: 1pt solid #000; }\n"
            + "table.toc { width: 100%; font-size: 10pt; }\n"
            + "table.toc td { padding: 1pt 4pt; }\n"
            + "table.toc td.pg { width: 0.8in; text-align: right; font-weight: bold; padding-right: 12pt; }\n"
            // checklists
            + ".safety { border: 1.2pt solid #000; padding: 4pt 8pt; margin-bottom: 6pt; }\n"
            + ".safety p { margin: 0; }\n"
            // controllers
            + ".controller svg { display: block; margin: 0 auto; width: 100%; height: 4.2in; }\n"
            + ".controller { margin-bottom: 4pt; }\n"
            + "ul.notes { columns: 2; column-gap: 0.3in; font-size: 9pt; padding-left: 13pt; margin-top: 6pt; }\n"
            + "ul.notes li { break-inside: avoid; }\n"
            + ".cols2.small { font-size: 9pt; }\n"
            // choosing
            + "ol.flow-q { padding-left: 18pt; }\n"
            + "ol.flow-q > li { margin-bottom: 6pt; font-weight: bold; }\n"
            + ".q { margin: 0 0 1pt; font-weight: bold; }\n"
            + ".a { margin: 0; font-weight: normal; border-left: 2pt solid #000; padding-left: 6pt; }\n"
            + "table.index { width: 100%; font-size: 8.8pt; line-height: 1.12; }\n"
            + "table.index th, table.index td { border: 0.5pt solid #000; padding: 0.3pt 4pt; text-align: left; }\n"
            + "table.index th { background: #e6e6e6; font-size: 8.6pt; line-height: 1.1; }\n"
            + "table.index tr.first td { border-top: 1.6pt solid #000; }\n"
            // partner team pages
            + ".boxes .box-must { border: 1.3pt solid #000; padding: 3pt 8pt; }\n"
            + ".boxes ul { padding-left: 13pt; margin: 0; }\n"
            + "table.timeline td:first-child, table.timeline td:nth-child(2) { white-space: nowrap; }\n"
            + "table.timeline td:nth-child(3), table.timeline td:nth-child(4) { width: 40%; }\n"
            + "table.timeline { font-size: 8.5pt; line-height: 1.15; }\n"
            + ".boxes { font-size: 9.3pt; }\n"
            + "#driver-station .content { font-size: 9.5pt; }\n"
            // room above and below a step number circle, so it never touches the row lines
            + "table.timeline td { padding: 1.3pt 4pt; }\n"
            + "table.timeline .badge { min-width: 11pt; height: 11pt; border-radius: 5.5pt; line-height: 8.8pt; }\n"
            + "table.timeline .stx { line-height: 11pt; }\n"
            + ".st { display: flex; align-items: flex-start; }\n"
            + ".ev { font-weight: bold; }\n"
            // route pages
            + ".meta { font-size: 10.5pt; margin: 0 0 3pt; }\n"
            + ".route-layout { height: 100%; display: flex; flex-direction: column; }\n"
            + ".route-layout > * { flex: none; }\n"
            // the pictures give up a little height (never width beyond it) when the steps need one more line
            + ".route-layout > .pair { flex: 0 1 auto; min-height: 0; height: " + String.format(Locale.ROOT, "%.3f", FIELD_WIDTH_IN
                    * RouteSvgRenderer.FIELD_VIEW_HEIGHT_PX / RouteSvgRenderer.FIELD_VIEW_WIDTH_PX) + "in; }\n"
            + ".pair { display: flex; justify-content: space-between; }\n"
            + ".pair figure { position: relative; margin: 0; width: " + FIELD_WIDTH_IN + "in; height: 100%; display: flex; flex-direction: column; }\n"
            // the caption sits in the empty top left corner of the picture, left of REAR WALL
            + ".pair figcaption { position: absolute; top: 0; left: 0; font-weight: bold; font-size: 10pt; }\n"
            + ".pair svg { display: block; flex: 1 1 0; min-height: 0; width: 100%; height: 100%; }\n"
            + ".partner-note { font-weight: bold; font-size: 9.5pt; border: 1.2pt solid #000; padding: 2pt 6pt; margin: 4pt 0 3pt; }\n"
            + ".steps-head { font-weight: bold; font-size: 9.5pt; margin: 4pt 0 1pt; }\n"
            + "ol.steps { list-style: none; padding: 0; margin: 1pt 0 2pt; columns: 2; column-gap: 0.3in; font-size: 9pt; }\n"
            + "ol.steps.one { columns: 1; }\n"
            + ".dense ol.steps { font-size: 8.3pt; }\n"
            + ".dense ol.steps .stx { line-height: 11.2pt; }\n"
            + ".dense .partner-note { font-size: 8.8pt; padding: 1pt 6pt; }\n"
            + "ol.steps:not(.one) { display: grid; grid-auto-flow: column; grid-template-columns: 1fr 1fr; column-gap: 0.3in; columns: auto; }\n"
            + "ol.steps li { break-inside: avoid; display: flex; align-items: flex-start; margin-bottom: 1pt; }\n"
            // the number in a column of one width (the words of every step start at the same place); the badge is as tall as a line
            // of words, so it sits level with it; a pill for two digits, so they never touch the edge
            + ".bcol { flex: none; width: 19pt; }\n"
            + ".badge { display: inline-block; box-sizing: border-box; min-width: 12.5pt; height: 12.5pt; padding: 0 1pt; vertical-align: top;"
            + " border: 1.1pt solid #000; border-radius: 6.25pt; text-align: center; font-size: 8pt; line-height: 10.3pt; font-weight: bold; }\n"
            + ".badge.two { padding: 0 2.8pt; }\n"
            + ".stx { line-height: 12.5pt; }\n"
            + ".t { color: #444; white-space: nowrap; }\n"
            + ".legend svg { display: block; width: 100%; height: auto; }\n"
            + ".page.two-line .partner-note { margin: 3pt 0 1pt; }\n"
            // messages
            + ".trouble { font-size: 9.5pt; }\n"
            + ".trouble table.md { font-size: 9.2pt; }\n"
            + ".trouble table.md td, .trouble table.md th { padding: 1.4pt 4pt; }\n"
            + ".trouble li { margin-bottom: 1pt; }\n"
            + ".trouble table.md td:first-child { width: 34%; }\n"
            // judges
            + ".judges { font-size: 11pt; line-height: 1.3; }\n"
            + ".judges h2 { font-size: 14pt; margin-top: 10pt; }\n"
            + ".judges li { margin-bottom: 4pt; }\n"
            // log
            + "table.log { width: 100%; font-size: 9pt; }\n"
            + "table.log th { border: 0.8pt solid #000; background: #e6e6e6; padding: 3pt; text-align: left; line-height: 1.1; }\n"
            + "table.log td { border: 0.8pt solid #000; height: 0.4in; }\n"
            + "table.log + p { margin-top: 6pt; }\n"
            + "@media screen { body { background: #8a8a8a; } .page { background: #fff; margin: 0.4in auto; outline: 0.4in solid #fff; }"
            + " .page[data-overflow] { box-shadow: 0 0 0 0.45in #d00; } }\n";
}
