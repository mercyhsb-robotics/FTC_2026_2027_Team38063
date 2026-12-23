package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.esc;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * The route gallery of a list of routes (usually {@code RouteCatalog.all()}): a red and a blue SVG per route plus {@code index.html}.
 * {@link #build} is the print style for the drive team; {@link #buildDebug} is the programmer gallery. Plain Java: it returns file contents.
 */
public final class RouteGallery {
    /** The page that lists everything. */
    public static final String INDEX_FILE = "index.html";

    private RouteGallery() {
    }

    /**
     * The SVG file name of a route for an alliance: its menu number (1 = the first route of the list) zero-padded to two digits,
     * its id and the alliance, e.g. {@code 05_self_garden3_no_park_blue.svg}.
     */
    public static String svgFileName(int menuNumber, AutoRoute route, Alliance alliance) {
        return String.format(Locale.ROOT, "%02d_%s_%s.svg", menuNumber, route.id(), alliance.name().toLowerCase(Locale.ROOT));
    }

    /** Every gallery file by file name, {@code index.html} first, in the print style. Route ids become file names: letters, digits, '_' and '-', unique. */
    public static Map<String, String> build(List<AutoRoute> routes) {
        List<Entry> entries = entries(routes, false);
        Map<String, String> files = new LinkedHashMap<String, String>();
        files.put(INDEX_FILE, contactSheet(entries));
        for (Entry e : entries) {
            for (Alliance a : new Alliance[] {Alliance.RED, Alliance.BLUE}) {
                files.put(svgFileName(e.number, e.route, a), RouteSvgRenderer.render(e.route, a, new TimingModel(), e.number));
            }
        }
        return files;
    }

    /**
     * The programmer gallery: the long page with every number, the tip arithmetic and the validator findings, and diagrams with findings,
     * rule codes and legal start strips. Never printed or committed: {@code RenderRoutesMain --debug} writes it under build/.
     */
    public static Map<String, String> buildDebug(List<AutoRoute> routes) {
        List<Entry> entries = entries(routes, true);
        boolean bands = AutoPlanning.Diagram.RENDER_GALLERY_SHOWS_START_BANDS;
        Map<String, String> files = new LinkedHashMap<String, String>();
        files.put(INDEX_FILE, DebugIndexPage.html(entries));
        for (Entry e : entries) {
            for (Alliance a : new Alliance[] {Alliance.RED, Alliance.BLUE}) {
                files.put(svgFileName(e.number, e.route, a), RouteSvgRenderer.renderDebug(e.route, a,
                        a == Alliance.RED ? e.redIssues : e.blueIssues, new TimingModel(), bands, e.number));
            }
        }
        return files;
    }

    private static List<Entry> entries(List<AutoRoute> routes, boolean validate) {
        Set<String> seen = new HashSet<String>();
        List<Entry> entries = new ArrayList<Entry>();
        for (AutoRoute route : routes) {
            if (!route.id().matches("[A-Za-z0-9_-]+")) {
                throw new IllegalArgumentException("route id '" + route.id() + "' cannot be a file name: use only letters, digits, '_' and '-'");
            }
            if (!seen.add(route.id())) {
                throw new IllegalArgumentException("two routes share the id '" + route.id() + "'");
            }
            entries.add(new Entry(route, entries.size() + 1, validate));
        }
        return entries;
    }

    /** The programmer page alone (every number, tip arithmetic, validator findings). */
    public static String debugIndexHtml(List<AutoRoute> routes) {
        List<Entry> entries = new ArrayList<Entry>();
        for (AutoRoute route : routes) {
            entries.add(new Entry(route, entries.size() + 1, true));
        }
        return DebugIndexPage.html(entries);
    }

    /** Writes the print gallery into {@code dir} (created if needed) and returns the file names written. Old files of removed routes stay. */
    public static List<String> write(File dir, List<AutoRoute> routes) throws IOException {
        return writeFiles(dir, build(routes));
    }

    /** Writes the programmer gallery ({@link #buildDebug}) into {@code dir}. */
    public static List<String> writeDebug(File dir, List<AutoRoute> routes) throws IOException {
        return writeFiles(dir, buildDebug(routes));
    }

    private static List<String> writeFiles(File dir, Map<String, String> files) throws IOException {
        if (!dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("cannot create the output directory " + dir.getAbsolutePath());
        }
        List<String> written = new ArrayList<String>();
        for (Map.Entry<String, String> f : files.entrySet()) {
            try (OutputStream out = new FileOutputStream(new File(dir, f.getKey()))) {
                out.write(f.getValue().getBytes(StandardCharsets.UTF_8));      // the text is plain ASCII, see SvgWriter.esc
            }
            written.add(f.getKey());
        }
        return written;
    }

    /** A route with everything the page says about it, worked out once. */
    static final class Entry {
        final AutoRoute route;
        /** The menu number: 1 for the first route of the list. */
        final int number;
        final AutoRoute red;
        final AutoRoute blue;
        final RouteAnalysis analysis;
        final List<Issue> redIssues;
        final List<Issue> blueIssues;

        /** The words of the print pages. */
        final RouteStepList steps;

        Entry(AutoRoute route, int number, boolean validate) {
            TimingModel timing = new TimingModel();
            this.route = route;
            this.number = number;
            this.red = route.forAlliance(Alliance.RED);
            this.blue = route.forAlliance(Alliance.BLUE);
            this.analysis = RouteAnalysis.of(red, new FieldModel(), timing);
            this.steps = RouteStepList.of(analysis, number);
            if (validate) {
                RouteValidator validator = new RouteValidator(new FieldModel(), timing);
                this.redIssues = validator.validate(red);
                this.blueIssues = validator.validate(blue);
            } else {
                this.redIssues = new ArrayList<Issue>();
                this.blueIssues = new ArrayList<Issue>();
            }
        }

        int count(List<Issue> issues, Issue.Severity severity) {
            int n = 0;
            for (Issue i : issues) {
                if (i.severity == severity) {
                    n++;
                }
            }
            return n;
        }

        boolean sameFindings() {
            if (redIssues.size() != blueIssues.size()) {
                return false;
            }
            for (int i = 0; i < redIssues.size(); i++) {
                Issue a = redIssues.get(i);
                Issue b = blueIssues.get(i);
                if (a.severity != b.severity || a.rule != b.rule || a.stepIndex != b.stepIndex) {
                    return false;
                }
            }
            return true;
        }
    }
    private static final String PRINT_CSS =
            "* { box-sizing: border-box; }\n"
            + "body { margin: 0; background: #FFFFFF; color: #15181D; font: 15px/1.45 Roboto, Helvetica, Arial, sans-serif; }\n"
            + "header, main, footer { max-width: 1400px; margin: 0 auto; padding: 0 16px; }\n"
            + "header { padding-top: 20px; }\n"
            + "h1 { margin: 0 0 6px; font-size: 1.6rem; color: #15181D; letter-spacing: -0.01em; }\n"
            + "h2 { margin: 0 0 4px; font-size: 1.2rem; color: #15181D; }\n"
            + "p { margin: 4px 0; }\n"
            + ".muted { color: #6B7280; }\n"
            + "a { color: #1452A8; }\n"
            + "table.summary { border-collapse: collapse; width: 100%; margin: 14px 0 6px; font-size: 0.9rem; }\n"
            + "table.summary th, table.summary td { text-align: left; padding: 3px 8px; border-bottom: 1px solid #E5E7EB; }\n"
            + "table.summary thead th { color: #6B7280; font-size: 0.75rem; letter-spacing: 0.08em; text-transform: uppercase; border-bottom: 2px solid #15181D; font-weight: 700; }\n"
            + "table.summary tbody td { background: #FFFFFF; }\n"
            + "section.route { border-top: 3px solid #15181D; padding: 10px 0 14px; margin-top: 12px; }\n"
            + ".meta { font-size: 0.95rem; }\n"
            + ".partner { font-weight: 700; background: #E8F0FD; border-radius: 6px; padding: 4px 10px; }\n"
            + ".pair { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 12px; margin-top: 8px; }\n"
            + "figure { margin: 0; }\n"
            + "figcaption { font-weight: 700; font-size: 0.9rem; margin-top: 2px; }\n"
            + "figure.red figcaption { color: " + AutoPlanning.Diagram.RENDER_INK_RED + "; }\n"
            + "figure.blue figcaption { color: " + AutoPlanning.Diagram.RENDER_INK_BLUE + "; }\n"
            + "img.diagram { display: block; width: 100%; height: auto; border: 1px solid #E5E7EB; border-radius: 6px; }\n"
            + "footer { padding: 16px; color: #6B7280; font-size: 0.85rem; }\n"
            + "@page { size: letter landscape; margin: 0.4in; }\n"
            + "@media print { body { font-size: 11pt; } a { color: inherit; text-decoration: none; }"
            + " section.route { break-inside: avoid; page-break-inside: avoid; } table.summary { break-after: page; } }\n";

    /** The printable index: a table of every route, then each route's RED and BLUE picture side by side. */
    private static String contactSheet(List<Entry> entries) {
        StringBuilder h = new StringBuilder(32 * 1024);
        h.append("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\" />\n");
        h.append("<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\" />\n");
        h.append("<title>BIOBUZZ autonomous routes</title>\n<style>\n").append(PRINT_CSS).append("</style>\n</head>\n<body>\n");
        h.append("<header>\n<h1>Mercy Bears 38063: BIOBUZZ Autonomous Routes</h1>\n");
        h.append("<p>Every AUTO route on the Driver Station menu, drawn for the RED and the BLUE alliance. The field is seen from above with the ")
                .append("AUDIENCE at the bottom. The numbers on the field match the numbered steps beside it. Click a picture to open it full size.</p>\n");
        h.append("<p class=\"muted\">Made from the route code by <code>tools/render-autos.sh</code>: do not edit by hand.</p>\n</header>\n<main>\n");
        h.append("<table class=\"summary\">\n<thead><tr>");
        for (String col : new String[] {"Route", "Start Tile (RED / BLUE)", "Ends", "Time", "AUTO Points", "Partner"}) {
            h.append("<th>").append(esc(col)).append("</th>");
        }
        h.append("</tr></thead>\n<tbody>\n");
        for (Entry e : entries) {
            h.append("<tr class=\"summary-row\" data-route=\"").append(esc(e.route.id())).append("\"><td><a href=\"#").append(esc(e.route.id()))
                    .append("\">").append(esc(e.steps.title())).append("</a></td><td>").append(esc(tileOf(e.red))).append(" / ").append(esc(tileOf(e.blue)))
                    .append("</td><td>").append(esc(e.steps.ending())).append("</td><td>").append(esc(e.steps.timeText())).append("</td><td>")
                    .append(e.steps.points()).append("</td><td>").append(esc(partnerShort(e.analysis))).append("</td></tr>\n");
        }
        h.append("</tbody>\n</table>\n");
        for (Entry e : entries) {
            h.append("<section class=\"route\" id=\"").append(esc(e.route.id())).append("\" data-route=\"").append(esc(e.route.id())).append("\">\n");
            h.append("<h2>").append(esc(e.steps.title())).append("</h2>\n");
            h.append("<p class=\"meta\">").append(esc(e.steps.summary(null))).append("</p>\n");
            if (!e.steps.partnerNote().isEmpty()) {
                h.append("<p class=\"partner\">").append(esc(e.steps.partnerNote())).append("</p>\n");
            }
            h.append("<div class=\"pair\">\n");
            printFigure(h, e, Alliance.RED);
            printFigure(h, e, Alliance.BLUE);
            h.append("</div>\n</section>\n");
        }
        h.append("</main>\n<footer>\n<p>Generated by <code>logic.render.RenderRoutesMain</code> from <code>logic.routes.RouteCatalog</code>. ")
                .append("The programmer page with every number and the validator findings: <code>tools/render-autos.sh --debug</code> (written under build/). ")
                .append("How to add an auto: <code>docs/AUTOS.md</code>.</p>\n</footer>\n</body>\n</html>\n");
        return h.toString();
    }

    private static void printFigure(StringBuilder h, Entry e, Alliance alliance) {
        String file = svgFileName(e.number, e.route, alliance);
        String alt = e.steps.title() + ", " + alliance + " alliance: the field seen from above with the route and its numbered steps";
        h.append("<figure class=\"").append(alliance.name().toLowerCase(Locale.ROOT)).append("\">\n<a href=\"").append(esc(file))
                .append("\"><img class=\"diagram\" src=\"").append(esc(file)).append("\" alt=\"").append(esc(alt)).append("\" loading=\"lazy\" /></a>\n")
                .append("<figcaption>").append(alliance).append(" alliance</figcaption>\n</figure>\n");
    }

    /** The partner column: "-", "tips first, any time" or "tip COMPLETE by 19.4 s". */
    private static String partnerShort(RouteAnalysis a) {
        if (!a.partnerTipAssumed()) {
            return "-";
        }
        double latest = a.latestPartnerTipSec();
        return Double.isInfinite(latest) ? "tips first, any time" : "tip COMPLETE by " + RouteStepList.sec(PartnerTeamRoutes.quotedLatestTip(a)) + " s";
    }

    /** The name of the tile the start pose is in, worked out from the pose (the authored name is only a label). */
    static String tileOf(AutoRoute r) {
        return TileGrid.nameAt(r.startPose().x, r.startPose().y);
    }
}
