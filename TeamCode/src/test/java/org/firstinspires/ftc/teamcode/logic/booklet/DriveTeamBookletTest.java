package org.firstinspires.ftc.teamcode.logic.booklet;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.BeforeClass;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Binding;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.OpMode;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Phase;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * The printed drive team booklet ({@link DriveTeamBooklet}): every page in the planned order with its title and number, all 36
 * routes in menu order, no rule codes or validator words, controller callouts equal to the controller table, working doc links,
 * and the committed docs/booklet copy equal to what the code makes now.
 */
public class DriveTeamBookletTest {
    private static DriveTeamBooklet.Sources sources;
    private static List<DriveTeamBooklet.Page> pages;
    private static String html;

    @BeforeClass
    public static void build() throws IOException {
        sources = new DriveTeamBooklet.Sources(read("README.md"), read("docs/AUTOS.md"), read("docs/CONTROLS.md"));
        pages = DriveTeamBooklet.pages(sources, new TimingModel());
        html = DriveTeamBooklet.html(pages, "abc1234", "2026-12-05");
    }

    private static String read(String relativeToRepoRoot) throws IOException {
        return ControllerBindingsTest.read(relativeToRepoRoot);
    }

    /** The text a reader sees: no script, no style, no tags, entities turned back. */
    private static String visibleText(String page) {
        String t = page.replaceAll("(?s)<script>.*?</script>", " ").replaceAll("(?s)<style>.*?</style>", " ");
        t = t.replaceAll("(?s)<[^>]+>", " ");
        t = t.replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&#39;", "'").replace("&nbsp;", " ").replace("&amp;", "&");
        return t.replaceAll("\\s+", " ");
    }

    // ------------------------------------------------------------------------------------------------ pages

    /** Situation: the whole booklet. Expected: the pages of the plan, in its order (cover ... match log), numbered 1, 2, 3, ... */
    @Test
    public void thePagesComeInThePlannedOrder() {
        List<String> expected = new ArrayList<String>(Arrays.asList("cover", "checklist-match", "checklist-event", "controller-biobuzz-1",
                "controller-biobuzz-2", "controller-manual-1", "choose-guide", "route-index", "partner", "partner-m2", "partner-water-bears"));
        for (int n = 1; n <= RouteCatalog.all().size(); n++) {
            expected.add("route-" + n);
        }
        expected.addAll(Arrays.asList("driver-station", "troubleshooting", "judges", "match-log"));
        List<String> ids = new ArrayList<String>();
        for (DriveTeamBooklet.Page p : pages) {
            ids.add(p.id);
        }
        assertEquals(expected, ids);
        for (int i = 0; i < pages.size(); i++) {
            assertEquals(pages.get(i).id, i + 1, pages.get(i).number);
        }
    }

    /** Situation: each printed page. Expected: a title at the top and "page N" in the footer, in the HTML in page order. */
    @Test
    public void everyPageHasItsTitleAndNumber() {
        int last = -1;
        for (DriveTeamBooklet.Page p : pages) {
            assertFalse(p.id + " has a title", p.title.trim().isEmpty());
            // the class may also say "two-line" (a long title)
            int at = html.indexOf("\" id=\"" + p.id + "\" data-page=\"");
            assertTrue(p.id + " is in the HTML after the page before it", at > last);
            int end = html.indexOf("</section>", at);
            String section = html.substring(at, end);
            assertTrue(p.id + " prints its title", Pattern.compile("<h1[^>]*>" + Pattern.quote(DriveTeamBooklet.esc(p.title)) + "</h1>")
                    .matcher(section).find());
            assertTrue(p.id + " prints its page number", section.contains(DriveTeamBooklet.TEAM + " - page " + p.number + "</span>"));
            assertTrue(p.id + " prints the commit and date", section.contains("built from commit abc1234 on 2026-12-05"));
            last = at;
        }
    }

    /** Situation: the route pages. Expected: all 36, in menu order, each titled with its menu number and Driver Station name. */
    @Test
    public void allRoutesArePrintedInMenuOrder() {
        List<AutoRoute> routes = RouteCatalog.all();
        assertEquals(36, routes.size());
        int first = -1;
        for (int i = 0; i < pages.size(); i++) {
            if (pages.get(i).id.equals("route-1")) {
                first = i;
            }
        }
        assertTrue(first > 0);
        for (int k = 0; k < routes.size(); k++) {
            AutoRoute r = routes.get(k);
            DriveTeamBooklet.Page p = pages.get(first + k);
            int n = RouteCatalog.menuNumber(r.id());
            assertEquals(k + 1, n);
            assertEquals("route-" + n, p.id);
            assertEquals("Route " + n + " - " + RouteStepList.printName(RouteMenuNames.of(r)), p.title);
            String section = section(p);
            assertTrue(p.id + " shows RED", section.contains("RED alliance - start tile"));
            assertTrue(p.id + " shows BLUE", section.contains("BLUE alliance - start tile"));
            assertTrue(p.id + " has two field pictures", count(section, "<svg") >= 2);
        }
    }

    /** Situation: the route index. Expected: one row per route with the page that route is printed on. */
    @Test
    public void theRouteIndexPointsAtTheRightPages() {
        String index = visibleText(section(page("route-index")));
        for (AutoRoute r : RouteCatalog.all()) {
            int n = RouteCatalog.menuNumber(r.id());
            assertTrue(r.id(), index.contains(" " + n + " " + RouteMenuNames.of(r) + " "));
            assertTrue(r.id() + " page", index.matches(".* " + n + " " + Pattern.quote(RouteMenuNames.of(r)) + " .*? " + page("route-" + n).number + " .*"));
        }
    }

    /** Situation: every word on every page. Expected: no rule codes, no validator findings, no route ids, no code settings of the buttons. */
    @Test
    public void noRuleCodesValidatorTextOrInternalIds() {
        String text = visibleText(html);
        Matcher rule = Pattern.compile("\\b[GR]\\d{3}\\b").matcher(text);
        assertFalse("rule code " + (rule.find() ? rule.group() : ""), rule.find(0));
        for (String bad : new String[] {"Validator", "validator", "WARN ", "WARNING:", "Issue", "TODO", "null", "NaN", "Controls.",
                "BioBuzzConstants", "AutoAimSettings"}) {
            assertFalse("the booklet prints '" + bad + "'", text.contains(bad));
        }
        for (AutoRoute r : RouteCatalog.all()) {
            assertFalse("the booklet prints the route id " + r.id(), text.contains(r.id()));
            for (Alliance a : Alliance.values()) {
                for (Issue i : RouteValidator.check(r.forAlliance(a))) {
                    assertFalse("the booklet prints a validator finding: " + i.message, i.message.length() > 12 && text.contains(i.message));
                }
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ controllers

    /** Situation: each controller drawing. Expected: one callout per table row of that OpMode and gamepad, no more, no less. */
    @Test
    public void controllerCalloutsEqualTheTable() {
        for (OpMode m : OpMode.values()) {
            for (int pad = 1; pad <= 2; pad++) {
                List<Binding> rows = ControllerBindings.forPad(m, pad);
                List<String> expected = new ArrayList<String>();
                for (Binding b : rows) {
                    expected.add(ControllerSvg.key(b));
                }
                List<String> drawn = new ArrayList<String>(ControllerSvg.calloutKeys(rows));
                Collections.sort(expected);
                Collections.sort(drawn);
                assertEquals(m + " gamepad " + pad, expected, drawn);
                String svg = ControllerSvg.draw(m, pad, null);
                for (Binding b : rows) {
                    String head = b.control.shortName + " (" + (b.phase == Phase.INIT ? "INIT, " : "") + b.mode.word + "):";
                    assertTrue(m + " gamepad " + pad + " draws " + head, svg.contains(DriveTeamBooklet.esc(head)));
                }
            }
        }
    }

    /** Situation: the controller pages of the booklet. Expected: each shows its drawing with every callout of its table. */
    @Test
    public void controllerPagesShowTheirDrawings() {
        String[][] list = {{"controller-biobuzz-1", "BIOBUZZ_ROBOT", "1"}, {"controller-biobuzz-2", "BIOBUZZ_ROBOT", "2"},
                {"controller-manual-1", "MANUAL_TELEOP", "1"}};
        for (String[] c : list) {
            String section = section(page(c[0]));
            for (Binding b : ControllerBindings.forPad(OpMode.valueOf(c[1]), Integer.parseInt(c[2]))) {
                String head = b.control.shortName + " (" + (b.phase == Phase.INIT ? "INIT, " : "") + b.mode.word + "):";
                assertTrue(c[0] + " shows " + head, section.contains(DriveTeamBooklet.esc(head)));
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ docs

    /** Situation: relative links in README.md, docs/AUTOS.md and docs/CONTROLS.md. Expected: each file exists, each #anchor is a heading. */
    @Test
    public void docLinksResolve() throws IOException {
        Pattern link = Pattern.compile("\\]\\(([^)\\s]*)\\)");
        List<String> broken = new ArrayList<String>();
        for (String doc : new String[] {"README.md", "docs/AUTOS.md", "docs/CONTROLS.md"}) {
            String text = read(doc).replaceAll("(?s)```.*?```", "");
            String dir = doc.contains("/") ? doc.substring(0, doc.lastIndexOf('/') + 1) : "";
            Set<String> anchors = anchors(text);
            Matcher m = link.matcher(text);
            while (m.find()) {
                String target = m.group(1);
                if (target.matches("(?i)(https?|mailto):.*") || target.isEmpty()) {
                    continue;
                }
                int hash = target.indexOf('#');
                String file = hash < 0 ? target : target.substring(0, hash);
                String anchor = hash < 0 ? "" : target.substring(hash + 1);
                if (file.isEmpty()) {
                    if (!anchors.contains(anchor)) {
                        broken.add(doc + ": #" + anchor);
                    }
                } else if (!exists(normalize(dir + file))) {
                    broken.add(doc + ": " + target);
                }
            }
        }
        assertTrue("broken links: " + broken, broken.isEmpty());
    }

    /** Situation: README.md. Expected: it links the booklet PDF, the HTML and the script that makes them. */
    @Test
    public void theReadmeSaysHowToPrintTheBooklet() throws IOException {
        String readme = read("README.md");
        assertTrue(readme.contains("## Print the drive team booklet"));
        assertTrue(readme.contains("(docs/booklet/BIOBUZZ-drive-team-booklet.pdf)"));
        assertTrue(readme.contains("(docs/booklet/booklet.html)"));
        assertTrue(readme.contains("tools/render-booklet.sh"));
        assertTrue("the script is in the repository", exists("tools/render-booklet.sh"));
    }

    /**
     * Situation: the committed docs/booklet/booklet.html and controller drawings, compared with what the code makes now (with the
     * commit and date written in the committed copy). Expected: identical. If it fails: run tools/render-booklet.sh and commit docs/booklet.
     */
    @Test
    public void theCommittedBookletIsWhatTheCodeMakes() throws IOException {
        String committed = read("docs/booklet/" + BookletMain.HTML_FILE);
        String commit = meta(committed, "built-from-commit");
        String date = meta(committed, "built-on");
        assertTrue("docs/booklet/booklet.html is out of date: run tools/render-booklet.sh and commit docs/booklet",
                DriveTeamBooklet.html(pages, commit, date).equals(committed));
        for (String[] f : BookletMain.controllerFiles()) {
            OpMode m = OpMode.valueOf(f[1]);
            int pad = Integer.parseInt(f[2]);
            String fresh = ControllerSvg.draw(m, pad, m.driverStationName + " (" + m.role + ") - gamepad " + pad);
            assertTrue("docs/booklet/" + f[0] + " is out of date: run tools/render-booklet.sh", fresh.equals(read("docs/booklet/" + f[0])));
        }
        assertTrue("the PDF is committed next to the HTML", exists("docs/booklet/BIOBUZZ-drive-team-booklet.pdf"));
    }

    /** Situation: building twice. Expected: the same text (no clock, no random order). */
    @Test
    public void buildingTwiceGivesTheSameBooklet() {
        assertEquals(html, DriveTeamBooklet.html(DriveTeamBooklet.pages(sources, new TimingModel()), "abc1234", "2026-12-05"));
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private static DriveTeamBooklet.Page page(String id) {
        for (DriveTeamBooklet.Page p : pages) {
            if (p.id.equals(id)) {
                return p;
            }
        }
        throw new AssertionError("no page " + id);
    }

    private static String section(DriveTeamBooklet.Page p) {
        int at = html.indexOf("\" id=\"" + p.id + "\" data-page=\"");   // the class may also say "two-line"
        return html.substring(at, html.indexOf("</section>", at));
    }

    /**
     * Situation: the partner page tells partners about the HIDE routes. Expected: every HIDE route whose drive overlaps our LOADING
     * ZONE at any time is named on it (the page never says a HIDE route stays out when its path crosses the zone).
     */
    @Test
    public void thePartnerPageNamesEveryHideRouteThatCrossesTheZone() {
        String partner = null;
        for (DriveTeamBooklet.Page p : pages) {
            if (p.id.equals("partner")) {
                partner = visibleText(p.body);
            }
        }
        List<AutoRoute> routes = RouteCatalog.all();
        for (int i = 0; i < routes.size(); i++) {
            AutoRoute r = routes.get(i);
            if (!RouteStepList.forBoth(r, new TimingModel()).ending().equals("HIDE")) {
                continue;
            }
            double[] t = org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.timesInOwnLoadingZone(
                    org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis.of(r.forAlliance(Alliance.RED),
                            new org.firstinspires.ftc.teamcode.logic.field.FieldModel(), new TimingModel()));
            if (!Double.isNaN(t[0])) {
                assertTrue("route " + (i + 1) + " crosses the LOADING ZONE: the partner page must say so", partner.contains("route " + (i + 1) + " at "));
            }
        }
        assertFalse("no promise that HIDE never drives into the zone", partner.contains("never drive into the zone"));
    }

    /** Situation: the route time on paper and on the Auto Route Picker. Expected: the same whole seconds (rounded, 19.4 -> 19, 19.5 -> 20). */
    @Test
    public void routeTimesRoundTheSameWayAsTheDriverStation() {
        assertEquals(19L, RouteStepList.aboutSeconds(19.4));
        assertEquals(20L, RouteStepList.aboutSeconds(19.5));
        for (AutoRoute r : RouteCatalog.all()) {
            RouteStepList s = RouteStepList.forBoth(r, new TimingModel());
            assertEquals(r.id(), "about " + Math.round(s.seconds()) + " s of 30 s", s.timeText());
        }
    }

    private static int count(String s, String part) {
        int n = 0;
        for (int i = s.indexOf(part); i >= 0; i = s.indexOf(part, i + 1)) {
            n++;
        }
        return n;
    }

    private static String meta(String page, String name) {
        Matcher m = Pattern.compile("<meta name=\"" + name + "\" content=\"([^\"]*)\"").matcher(page);
        assertTrue("docs/booklet/booklet.html has no " + name + ": run tools/render-booklet.sh", m.find());
        return m.group(1).replace("&amp;", "&").replace("&quot;", "\"").replace("&lt;", "<").replace("&gt;", ">");
    }

    /** GitHub heading anchors of a Markdown text. */
    private static Set<String> anchors(String text) {
        Set<String> out = new HashSet<String>();
        for (String line : text.split("\n")) {
            if (line.startsWith("#")) {
                String h = line.replaceFirst("^#+\\s*", "").trim().toLowerCase(Locale.ROOT);
                out.add(h.replaceAll("[^a-z0-9 _-]", "").replace(' ', '-'));
            }
        }
        return out;
    }

    private static String normalize(String path) {
        List<String> parts = new ArrayList<String>();
        for (String p : path.split("/")) {
            if (p.equals("..")) {
                if (!parts.isEmpty()) {
                    parts.remove(parts.size() - 1);
                }
            } else if (!p.isEmpty() && !p.equals(".")) {
                parts.add(p);
            }
        }
        StringBuilder b = new StringBuilder();
        for (String p : parts) {
            b.append(b.length() == 0 ? "" : "/").append(p);
        }
        return b.toString();
    }

    private static boolean exists(String relativeToRepoRoot) {
        return new File("../" + relativeToRepoRoot).exists() || new File(relativeToRepoRoot).exists();
    }
}
