package org.firstinspires.ftc.teamcode.logic.booklet;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Control;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;
import org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * The drive team booklet: one HTML file (US Letter landscape, one topic per page). Numbers come from the code; the Waiting and Stopped
 * words are copied from README.md. {@code tools/render-booklet.sh} writes it and prints it to PDF.
 */
public final class DriveTeamBooklet {
    /** Team name on every page (BIOBUZZ is the game, not the team). */
    public static final String TEAM = "Mercy Bears 38063";
    /** The game line: the locked game name. */
    public static final String GAME = "BIOBUZZ presented by RTX";
    /** The footer on every page but the cover; the page number is printed at its right. */
    public static final String FOOTER = TEAM + "  ·  Drive Team Booklet";

    /** Printable page width (in): US Letter landscape less the 0.3 in print margin on each side. */
    static final double PAGE_W_IN = 11.0 - 2 * 0.3;

    /** Booklet colors: near-black ink, gray words and lines, one blue accent, red for "never". */
    static final String INK = "#15181D";
    static final String MUTED = "#6B7280";
    static final String LINE = "#E5E7EB";
    static final String SURFACE = "#F4F5F7";
    static final String ACCENT = "#1D6FE0";
    static final String ACCENT_TINT = "#E8F0FD";
    static final String ACCENT_DEEP = "#1452A8";
    static final String NEVER = "#C62828";

    /** Route page step list: 3 columns this far apart (in); each step is a badge column, its words and its time (sizes in pt). */
    static final double STEPS_GAP_IN = 0.2;
    static final double STEP_BADGE_PT = 19.0;
    static final double STEP_TIME_GAP_PT = 5.0;
    static final double STEP_PT = 9.5;

    private DriveTeamBooklet() {
    }

    /** One printed page. */
    public static final class Page {
        /** Short HTML id, e.g. "route-3" (never printed). */
        public final String id;
        /** The title printed at the top. */
        public final String title;
        /** The small label beside the title, e.g. "Checklist". */
        public final String kicker;
        String body;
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

    /** Every page, numbered, in the printed order. {@code readme} is the text of README.md. */
    public static List<Page> pages(String readme, TimingModel timing) {
        List<AutoRoute> routes = RouteCatalog.all();
        // pages name each other: the page numbers of the three PARTNER TEAMS pages and of the first route page
        int wbPage = 7;
        int mmPage = wbPage + 1;
        int m2Page = wbPage + 2;
        int firstRoute = wbPage + 4;
        int messagesPage = firstRoute + routes.size();
        int troublePage = messagesPage + 1;
        String teamPages = "COASTSIDE CIRCUITS: page " + wbPage + ", MERCY MECHS: page " + mmPage + ", TEAM M: page " + m2Page;

        List<Page> pages = new ArrayList<Page>();
        pages.add(MatchPages.checklist());
        pages.add(MatchPages.controller());
        pages.add(AutoPages.chooseGuide(routes, timing, teamPages));
        pages.add(AutoPages.routeIndex(routes, timing, firstRoute, wbPage, mmPage, m2Page));
        pages.add(PartnerPages.partner(routes, timing, teamPages));
        pages.add(PartnerPages.partnerTeam(PartnerTeamRoutes.WATER_BEARS, "COASTSIDE CIRCUITS", timing, firstRoute));
        pages.add(PartnerPages.partnerTeam(PartnerTeamRoutes.M_AND_MS, "MERCY MECHS", timing, firstRoute));
        pages.add(PartnerPages.partnerTeam(PartnerTeamRoutes.M2, "TEAM M", timing, firstRoute));
        pages.add(AutoPages.routeKey(routes, timing));
        for (AutoRoute r : routes) {
            pages.add(AutoPages.routePage(r, timing, wbPage, mmPage, m2Page));
        }
        pages.add(MatchPages.driverStation(readme));
        pages.add(MatchPages.troubleshooting());
        pages.add(MatchPages.light());

        for (int i = 0; i < pages.size(); i++) {
            Page p = pages.get(i);
            p.number = i + 2;   // the cover is page 1
            // words that point to a page of this booklet get its number
            p.body = p.body.replace("the Choosing the Auto page", "page 4").replace("see Quick Troubleshooting", "see page " + troublePage);
            if (p.id.equals("troubleshooting")) {
                p.body = p.body.replace("<span class=\"ds\">Stopped:</span> line.",
                        "<span class=\"ds\">Stopped:</span> line (page " + messagesPage + ").");
            }
            if (p.id.equals("driver-station")) {
                p.body = p.body.replace("Camera check after the match", "Camera check (page " + troublePage + ") after the match");
            }
        }
        Page cover = cover(pages, firstRoute, routes);
        cover.number = 1;
        pages.add(0, cover);
        return Collections.unmodifiableList(pages);
    }

    private static Page cover(List<Page> pages, int firstRoute, List<AutoRoute> routes) {
        StringBuilder b = new StringBuilder();
        b.append("<div class=\"cover-bar\"></div>\n");
        b.append("<div class=\"cover-block\">\n<p class=\"cover-team\">").append(esc(TEAM.toUpperCase(Locale.ROOT))).append("</p>\n");
        b.append("<p class=\"cover-title\">Drive Team Booklet</p>\n");
        b.append("<p class=\"cover-sub\">").append(esc(GAME)).append("<br/><i>FIRST</i> Tech Challenge 2026\u201327</p>\n");
        b.append("</div>\n");
        b.append("<div class=\"contents\">\n<table class=\"toc\">\n");
        for (Page p : pages) {
            // the route pages are listed by picker set, not one by one
            if (p.id.startsWith("route-") && !p.id.equals("route-index") && !p.id.equals("route-key")) {
                if (p.number == firstRoute) {
                    tocRow(b, "", "Route pages");
                    for (String[] g : AutoPages.groups(routes)) {
                        int from = firstRoute + Integer.parseInt(g[1]) - 1;
                        int to = firstRoute + Integer.parseInt(g[2]) - 1;
                        tocRow(b, from == to ? String.valueOf(from) : from + "\u2013" + to, "<span class=\"sub\">" + esc(g[0]) + "</span>");
                    }
                }
                continue;
            }
            tocRow(b, String.valueOf(p.number), esc(p.title));
        }
        b.append("</table>\n</div>\n");
        return new Page("cover", TEAM + " - Drive Team Booklet", "", b.toString());
    }

    private static void tocRow(StringBuilder b, String number, String titleHtml) {
        b.append("<tr><td class=\"pg\">").append(esc(number)).append("</td><td>").append(titleHtml).append("</td></tr>\n");
    }

    /** The pages as one printable HTML document (US Letter landscape, Roboto from docs/booklet/fonts). */
    public static String html(List<Page> pages) {
        StringBuilder h = new StringBuilder(2 * 1024 * 1024);
        h.append("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\" />\n");
        h.append("<title>").append(esc(TEAM)).append(" - Drive Team Booklet</title>\n<style>\n").append(BookletCss.CSS)
                .append("</style>\n</head>\n<body>\n");
        for (Page p : pages) {
            h.append("<section class=\"page\" id=\"").append(esc(p.id)).append("\" data-page=\"").append(p.number).append("\" data-title=\"")
                    .append(esc(p.title)).append("\">\n");
            if (p.id.equals("cover")) {
                h.append("<div class=\"content\">\n").append(p.body).append("</div>\n</section>\n");
                continue;
            }
            h.append("<header>");
            if (!p.kicker.isEmpty()) {
                h.append("<span class=\"kicker\">").append(esc(p.kicker.toUpperCase(Locale.ROOT))).append("</span>");
            }
            if (!p.facts.isEmpty()) {
                h.append("<span class=\"facts\">").append(p.facts).append("</span>");
            }
            h.append("<h1>").append(esc(p.title)).append("</h1></header>\n");
            h.append("<div class=\"content\">\n").append(p.body).append("</div>\n");
            h.append("<footer><span class=\"ft\">").append(esc(FOOTER)).append("</span><span class=\"pg\">")
                    .append(p.number).append("</span></footer>\n</section>\n");
        }
        h.append("<script>\n").append(BookletCss.OVERFLOW_CHECK).append("</script>\n</body>\n</html>\n");
        return h.toString();
    }

    // ------------------------------------------------------------------------------------------------ shared by the pages

    /** The time printed after a step: "3.9\u20136.1 s"; "only if early" for a hold that is already over on plan. */
    static String stepTime(RouteStepList.Line l) {
        return Double.isNaN(RouteStepList.ifEarlyHoldSec(l.text)) ? l.timeText().replace("-", "\u2013") : "only if early";
    }

    /** A step number in a fixed-width column, filled in its step's color (the same as on the route picture). */
    static String badge(RouteStepList.Line line) {
        String c = RouteSvgRenderer.kindColor(line.kind, line.text.startsWith("Collect "));
        return "<span class=\"bcol\"><span class=\"badge" + (line.number >= 10 ? " two" : "") + "\" style=\"background: " + c + "; border-color: " + c
                + "; color: #FFFFFF\">" + line.number + "</span></span>";
    }

    /** Step words as HTML: a tile name never breaks from the word "tile" or "BLUE:" in front of it. */
    static String stepHtml(String text) {
        return esc(text).replaceAll("(tile|BLUE:|BLUE|RED|corner|to|in) ([A-F][1-6])\\b", "$1&nbsp;$2");
    }

    /** A tick-box list line (Markdown). */
    static void tick(StringBuilder b, String md) {
        b.append("<li><span class=\"box\"></span>").append(MarkdownText.inline(md)).append("</li>\n");
    }

    /** The Xbox name of a button set in Controls, e.g. "D-pad up". */
    static String buttonName(Button b) {
        return b == null ? "(not set)" : Control.of(b).shortName;
    }

    static RouteAnalysis analysis(AutoRoute r, TimingModel timing) {
        return RouteAnalysis.of(r.forAlliance(Alliance.RED), new FieldModel(), timing);
    }

    static String startTile(AutoRoute r) {
        return RouteStepList.of(r, Alliance.RED).startTile(Alliance.RED);
    }

    /** An SVG ready to sit inside the page: no fixed size (CSS sets the width) and every id given {@code prefix}, so ids stay unique. */
    static String inlineSvg(String svg, String prefix) {
        String s = svg.replaceFirst("<\\?xml[^>]*>\\s*", "");
        s = s.replaceAll("(?s)<title>.*?</title>\\s*", "");  // hover notes of the steps: never printed, and too technical
        int end = s.indexOf('>');
        String root = s.substring(0, end).replaceAll("\\s(width|height)=\"[^\"]*\"", "");
        s = root + s.substring(end);
        s = s.replaceAll("id=\"([^\"]+)\"", "id=\"" + prefix + "-$1\"");
        s = s.replace("url(#", "url(#" + prefix + "-");
        s = s.replaceAll("href=\"#", "href=\"#" + prefix + "-");
        Matcher m = Pattern.compile("aria-labelledby=\"([^\"]+)\"").matcher(s);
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

    static String sec(double v) {
        String s = String.format(Locale.ROOT, "%.1f", v);
        return s.endsWith(".0") ? s.substring(0, s.length() - 2) : s;
    }

    static String oneDecimal(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    static String esc(String s) {
        return MarkdownText.esc(s);
    }
}
