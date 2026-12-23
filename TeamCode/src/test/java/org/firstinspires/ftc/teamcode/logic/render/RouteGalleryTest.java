package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.RouteGalleryTipsTest.catalogAndRemoved;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.all;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.parse;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.withClass;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;
import org.w3c.dom.Document;
import org.w3c.dom.Element;

/** The gallery page, its files and the command line tool. */
public class RouteGalleryTest {
    @Rule
    public TemporaryFolder temp = new TemporaryFolder();

    // ---- helpers -----------------------------------------------------------------------------------

    static Element section(Document page, String routeId) {
        for (Element s : withClass(page, "section", "route")) {
            if (routeId.equals(s.getAttribute("id"))) {
                return s;
            }
        }
        fail("no section for " + routeId);
        return null;
    }

    static String rowValue(Element section, String name) {
        for (Element tr : all(section, "tr")) {
            List<Element> th = all(tr, "th");
            if (!th.isEmpty() && th.get(0).getTextContent().equals(name)) {
                return all(tr, "td").get(0).getTextContent();
            }
        }
        fail("no row '" + name + "'");
        return null;
    }

    static AutoRoute simple(String id, String title) {
        return AutoRoute.builder(id).title(title).description("d").startTile("C1").start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).waitSeconds(1).build();
    }

    // ---- the set of files --------------------------------------------------------------------------

    @Test
    public void theGalleryIsAnIndexPlusARedAndABlueSvgPerRoute() {
        Map<String, String> files = RouteGallery.build(RouteCatalog.all());
        assertEquals(1 + 2 * RouteCatalog.all().size(), files.size());
        assertEquals("index.html first", "index.html", files.keySet().iterator().next());
        for (AutoRoute r : RouteCatalog.all()) {
            int n = RouteCatalog.menuNumber(r.id());
            String nn = String.format(java.util.Locale.ROOT, "%02d_", n);
            assertTrue(files.containsKey(nn + r.id() + "_red.svg"));
            assertTrue(files.containsKey(nn + r.id() + "_blue.svg"));
            assertEquals(nn + r.id() + "_blue.svg", RouteGallery.svgFileName(n, r, Alliance.BLUE));
        }
    }

    /** Situation: the gallery files sorted by name. Expected: the diagrams come in menu order (Route 1 first), RED and BLUE together. */
    @Test
    public void theSvgFileNamesSortInMenuOrder() {
        List<String> sorted = new ArrayList<String>(RouteGallery.build(RouteCatalog.all()).keySet());
        sorted.remove(RouteGallery.INDEX_FILE);
        Collections.sort(sorted);
        assertEquals(2 * RouteCatalog.all().size(), sorted.size());
        for (int i = 0; i < sorted.size(); i++) {
            AutoRoute r = RouteCatalog.all().get(i / 2);
            assertTrue(sorted.get(i), sorted.get(i).startsWith(String.format(Locale.ROOT, "%02d_%s_", i / 2 + 1, r.id())));
        }
        assertEquals("01_" + FlowerRoutes.FLOWER_COLLECT_PARK + "_blue.svg", sorted.get(0));
    }

    /** The gallery file name of a catalog route: its menu number, id and alliance. */
    private static String svg(AutoRoute r, Alliance a) {
        return RouteGallery.svgFileName(RouteCatalog.menuNumber(r.id()), r, a);
    }

    /** Text as written in HTML or SVG ("&" as "&amp;"). */
    private static String xml(String text) {
        return text.replace("&", "&amp;");
    }

    /** Situation: each diagram and its section on the page. Expected: the heading says "Route N: <menu name>", the full title is shown too. */
    @Test
    public void theHeadingsShowTheMenuNumberAndName() {
        Map<String, String> files = RouteGallery.buildDebug(RouteCatalog.all());
        String page = files.get(RouteGallery.INDEX_FILE);
        for (AutoRoute r : RouteCatalog.all()) {
            int n = RouteCatalog.menuNumber(r.id());
            String heading = "Route " + n + ": " + org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames.of(r);
            // the page and the picture are HTML/SVG: "&" (M&Ms) is written "&amp;"
            assertTrue(r.id(), page.contains("<h2>" + xml(heading) + "</h2>"));
            String svg = files.get(RouteGallery.svgFileName(n, r, Alliance.RED));
            assertTrue(r.id(), svg.contains(xml(heading + " | " + r.title())));
        }
    }

    /** Situation: the print gallery (docs/autos). Expected: each diagram is the renderer's print picture with the route's menu number. */
    @Test
    public void theSvgFilesAreTheRenderersPrintPictures() {
        Map<String, String> files = RouteGallery.build(RouteCatalog.all());
        for (AutoRoute r : RouteCatalog.all()) {
            int n = RouteCatalog.menuNumber(r.id());
            for (Alliance a : Alliance.values()) {
                String svg = files.get(RouteGallery.svgFileName(n, r, a));
                assertEquals(r.id() + " " + a, RouteSvgRenderer.render(r, a, new TimingModel(), n), svg);
                assertTrue(r.id() + " " + a, svg.contains("data-style=\"print\""));
            }
        }
    }

    /** Situation: the programmer gallery ({@code --debug}). Expected: each diagram is the debug picture with the validator's findings. */
    @Test
    public void theDebugSvgFilesAreTheRenderersOutputWithTheValidatorsFindings() {
        Map<String, String> files = RouteGallery.buildDebug(RouteCatalog.all());
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                assertEquals(r.id() + " " + a, RouteSvgRenderer.renderDebug(r, a, new RouteValidator().validate(r.forAlliance(a)), new TimingModel(),
                        AutoPlanning.Diagram.RENDER_GALLERY_SHOWS_START_BANDS, RouteCatalog.menuNumber(r.id())), files.get(RouteGallery.svgFileName(RouteCatalog.menuNumber(r.id()), r, a)));
            }
        }
    }

    @Test
    public void routeIdsThatCannotBeFileNamesOrRepeatAreRejected() {
        for (String bad : new String[] {"a/b", "a b", "..", "a.svg", "a:b", "a*b"}) {
            try {
                RouteGallery.build(Collections.singletonList(simple(bad, "x")));
                fail("id '" + bad + "' must be rejected");
            } catch (IllegalArgumentException expected) {
                assertTrue(expected.getMessage(), expected.getMessage().contains("file name"));
            }
        }
        try {
            RouteGallery.build(Arrays.asList(simple("same", "one"), simple("same", "two")));
            fail("duplicate ids must be rejected");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("same"));
        }
    }

    @Test
    public void buildingTwiceGivesIdenticalFiles() {
        assertEquals(RouteGallery.build(RouteCatalog.all()), RouteGallery.build(RouteCatalog.all()));
    }

    // ---- the page ----------------------------------------------------------------------------------

    @Test
    public void theIndexIsWellFormedAndHasOneSectionAndOneSummaryRowPerRoute() throws Exception {
        String html = RouteGallery.debugIndexHtml(RouteCatalog.all());
        Document page = parse(html);
        assertEquals("html", page.getDocumentElement().getLocalName());
        assertEquals("en", page.getDocumentElement().getAttribute("lang"));
        assertEquals("BIOBUZZ autonomous routes", all(page, "title").get(0).getTextContent());
        assertEquals(RouteCatalog.all().size(), withClass(page, "section", "route").size());
        List<Element> rows = withClass(page, "tr", "summary-row");
        assertEquals(RouteCatalog.all().size(), rows.size());
        for (int i = 0; i < rows.size(); i++) {
            AutoRoute r = RouteCatalog.all().get(i);
            assertEquals("same order as the catalog", r.id(), rows.get(i).getAttribute("data-route"));
            assertEquals("the summary links to the section", "#" + r.id(), all(rows.get(i), "a").get(0).getAttribute("href"));
            assertNotNull(section(page, r.id()));
        }
        for (int i = 0; i < html.length(); i++) {
            assertTrue("plain ASCII, got " + (int) html.charAt(i), html.charAt(i) < 128);
        }
    }

    @Test
    public void everySectionShowsTheRedAndTheBlueDiagramInOnePair() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(RouteCatalog.all()));
        for (AutoRoute r : RouteCatalog.all()) {
            Element s = section(page, r.id());
            List<Element> pair = withClass(s, "div", "pair");
            assertEquals(1, pair.size());
            List<Element> imgs = all(pair.get(0), "img");
            assertEquals(2, imgs.size());
            assertEquals(svg(r, Alliance.RED), imgs.get(0).getAttribute("src"));
            assertEquals(svg(r, Alliance.BLUE), imgs.get(1).getAttribute("src"));
            assertEquals(SvgWriter.n(AutoPlanning.Diagram.RENDER_CANVAS_PX), imgs.get(0).getAttribute("width"));
            assertEquals(SvgWriter.n(AutoPlanning.Diagram.RENDER_CANVAS_PX), imgs.get(0).getAttribute("height"));
            for (Element img : imgs) {
                assertTrue("alt text names the route and the alliance: " + img.getAttribute("alt"),
                        img.getAttribute("alt").contains(r.title()) && img.getAttribute("alt").contains("alliance"));
            }
            assertEquals(svg(r, Alliance.RED), all(pair.get(0), "a").get(0).getAttribute("href"));
        }
    }

    @Test
    public void theMetadataTableStatesTheNumbersOfTheRoute() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndRemoved()));
        Element garden = section(page, RemovedRoutes.GARDEN_THREE);
        assertEquals("RED C1, BLUE D6", rowValue(garden, "Start tile"));
        assertEquals(String.format(Locale.ROOT, "(%.1f, %.1f) in, heading -90 deg", TileGrid.centerX(2), BioBuzzConstants.Robot.FRONT_EXTENT_IN), rowValue(garden, "Start pose, RED"));
        assertEquals(String.format(Locale.ROOT, "(%.1f, %.1f) in, heading 90 deg", FieldGeometry.SIZE_IN - TileGrid.centerX(2),
                FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN), rowValue(garden, "Start pose, BLUE"));
        assertEquals("5", rowValue(garden, "Steps"));
        assertTrue(rowValue(garden, "Estimated time"), rowValue(garden, "Estimated time").contains("placeholder"));
        assertEquals("23 = LEAVE 3 + PARK 0 + our HIVE TIP 20", rowValue(garden, "Our AUTO points"));
        assertEquals("the camera stops the feeder only after the 4th is launched: 4 fired, 0 kept + 3 taken = 3 at the end",
                "hold 4 at the start, +3 taken, -4 fired, 3 at the end (balance -1)", rowValue(garden, "POLLEN"));
        assertEquals("1 (the first needs 3 POLLEN into the UP cell, each later one 8; 1 POLLEN to spare)",
                rowValue(garden, "Our HIVE TIPs"));
        assertEquals("the one WARN: the spare is probably spent", "1 WARN", rowValue(garden, "Validator"));
        Element c1 = section(page, "red_c1");
        // red_c1 keeps its real findings: 3 ERRORs (the HIVE, 2 over the line; its old start y 9.2 is legal with the 8.639 in front) and 1 WARN
        int c1Errors = 0;
        int c1Warns = 0;
        for (Issue i : RouteValidator.check(RemovedRoutes.redC1())) {
            if (i.isError()) {
                c1Errors++;
            } else {
                c1Warns++;
            }
        }
        assertEquals("3 ERROR, 1 WARN", c1Errors + " ERROR, " + c1Warns + " WARN");
        assertEquals("3 ERROR, 1 WARN", rowValue(c1, "Validator"));
        assertTrue(rowValue(c1, "Ends"), rowValue(c1, "Ends").startsWith("LEAVE yes, PARK yes"));
    }

    // ---- writing the files -------------------------------------------------------------------------

    private static String read(File f) throws IOException {
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    /** Runs the command line tool on {@code dir} and returns what it printed. */
    private static String runTool(File dir) throws Exception {
        return runTool(dir.getPath());
    }

    /** Runs the command line tool with these arguments and returns what it printed. */
    private static String runTool(String... args) throws Exception {
        PrintStream old = System.out;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setOut(new PrintStream(captured, true, "UTF-8"));
        try {
            RenderRoutesMain.main(args);
        } finally {
            System.setOut(old);
        }
        return captured.toString("UTF-8");
    }

    @Test
    public void writeCreatesTheDirectoryAndTheFilesMatchBuild() throws Exception {
        File dir = new File(temp.getRoot(), "nested/out");
        List<String> written = RouteGallery.write(dir, RouteCatalog.all());
        Map<String, String> expected = RouteGallery.build(RouteCatalog.all());
        assertEquals(new ArrayList<String>(expected.keySet()), written);
        for (Map.Entry<String, String> e : expected.entrySet()) {
            assertEquals(e.getKey(), e.getValue(), read(new File(dir, e.getKey())));
        }
        assertEquals(written, RouteGallery.write(dir, RouteCatalog.all()));
    }

    @Test
    public void theCommandLineToolWritesIntoTheGivenDirectoryAndSummarisesTheRoutes() throws Exception {
        File dir = temp.newFolder("cli");
        String out = runTool(dir);
        assertTrue(out, out.contains("Wrote " + (1 + 2 * RouteCatalog.all().size()) + " files"));
        assertTrue(out, out.contains("print style"));
        for (AutoRoute r : RouteCatalog.all()) {
            assertTrue(out, out.contains(r.id()));
            assertTrue(new File(dir, svg(r, Alliance.RED)).isFile());
            assertTrue(new File(dir, svg(r, Alliance.BLUE)).isFile());
        }
        assertFalse("no catalog route is refused: " + out, out.matches("(?s).*[^0-9][1-9][0-9]* ERROR.*"));
        assertTrue(out, out.contains("1 WARN"));
        assertTrue(out, out.contains("1st tip"));
        for (String line : out.split("\\r?\\n")) {
            for (AutoRoute r : RouteCatalog.all()) {
                if (line.startsWith(r.id() + " ")) {
                    assertTrue(line, line.contains(r.firstTip().name()));
                }
            }
        }
        assertTrue(new File(dir, "index.html").isFile());
        assertFalse("nothing stale to report in a fresh folder", out.contains("Note:"));
    }

    /** Situation: the tool run with --debug and a folder. Expected: the programmer gallery is written there, the same as buildDebug. */
    @Test
    public void theCommandLineToolWritesTheProgrammerGalleryWithDebug() throws Exception {
        File dir = temp.newFolder("debug");
        String out = runTool("--debug", dir.getPath());
        assertTrue(out, out.contains("programmer SVG diagrams"));
        Map<String, String> expected = RouteGallery.buildDebug(RouteCatalog.all());
        for (Map.Entry<String, String> e : expected.entrySet()) {
            assertEquals(e.getKey(), e.getValue(), read(new File(dir, e.getKey())));
        }
        assertFalse("the default debug folder is under build/, which git ignores", RenderRoutesMain.DEBUG_DIR.startsWith("docs"));
        assertTrue(RenderRoutesMain.DEBUG_DIR.startsWith("build/"));
    }

    @Test
    public void theCommandLineToolReportsOldDiagramsOfRemovedRoutesInsteadOfDeletingThem() throws Exception {
        File dir = temp.newFolder("stale");
        File old = new File(dir, "removed_route_red.svg");
        assertTrue(old.createNewFile());
        String out = runTool(dir);
        assertTrue(out, out.contains("removed_route_red.svg belongs to no route"));
        assertTrue("left alone", old.isFile());
    }

    // ---- FLOWER collects --------------------------------------------------------------------------------

    private static AutoRoute flowerRoute() {
        return AutoRoute.builder("flower_pickup").title("FLOWER collect").startTile("B1").start(35, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90)
                .shootUp(4).intakeFlower(2.634, 47.281, 4).build();
    }

    @Test
    public void aFlowerCollectIsDescribedWithItsTimeAndDrawnWithItsArrows() throws Exception {
        List<AutoRoute> routes = Collections.singletonList(flowerRoute());
        String html = RouteGallery.debugIndexHtml(routes);
        Matcher m = Pattern.compile("FLOWER collect: 4 POLLEN in about (\\d+\\.\\d) s with the shovel").matcher(html);
        assertTrue(html, m.find());
        assertFalse("no wheel words are left", html.contains("WHEEL CANNOT REACH"));
        Map<String, String> files = RouteGallery.buildDebug(routes);
        for (String name : new String[] {"01_flower_pickup_red.svg", "01_flower_pickup_blue.svg"}) {
            String svg = files.get(name);
            assertTrue(name, svg.contains("class=\"collect\""));
            assertFalse(name + ": no wiggle is drawn", svg.contains("wiggle x"));
        }
    }

    // ---- the committed copy ------------------------------------------------------------------------

    /** The folder with the committed gallery (Gradle starts in TeamCode; the second path covers the repository root). */
    private static File committedGalleryFolder() {
        for (String candidate : new String[] {"../docs/autos", "docs/autos"}) {
            if (new File(candidate, "index.html").isFile()) {
                return new File(candidate);
            }
        }
        throw new AssertionError("docs/autos/index.html was not found from " + new File(".").getAbsolutePath()
                + ": the committed gallery is part of the repository, run tools/render-autos.sh (or .bat) and commit the result");
    }

    /** The text with CRLF turned into LF (git may check files out with CRLF on Windows; that is not a difference). */
    private static String lineFeeds(String text) {
        return text.replace("\r\n", "\n");
    }

    @Test
    public void theCommittedGalleryCoversEveryRouteOfTheCatalog() throws Exception {
        File dir = committedGalleryFolder();
        String index = read(new File(dir, "index.html"));
        for (AutoRoute r : RouteCatalog.all()) {
            for (String name : new String[] {svg(r, Alliance.RED), svg(r, Alliance.BLUE)}) {
                assertTrue("docs/autos/" + name + " is missing: run tools/render-autos.sh (or .bat) and commit the result",
                        new File(dir, name).isFile());
                assertTrue("docs/autos/index.html does not show " + name + ": run tools/render-autos.sh (or .bat) and commit the result",
                        index.contains("src=\"" + name + "\""));
            }
        }
    }

    /** docs/autos is what the code draws now (line ends aside); if not, run tools/render-autos.sh. */
    @Test
    public void theCommittedGalleryIsExactlyWhatTheCurrentCodeDraws() throws Exception {
        File dir = committedGalleryFolder();
        Map<String, String> fresh = RouteGallery.build(RouteCatalog.all());
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, String> e : fresh.entrySet()) {
            File committed = new File(dir, e.getKey());
            if (!committed.isFile()) {
                problems.add(e.getKey() + " is missing");
                continue;
            }
            String why = firstDifference(lineFeeds(read(committed)), lineFeeds(e.getValue()));
            if (why != null) {
                problems.add(e.getKey() + " is out of date: " + why);
            }
        }
        File[] files = dir.listFiles();
        for (File f : files == null ? new File[0] : files) {
            if ((f.getName().endsWith("_red.svg") || f.getName().endsWith("_blue.svg")) && !fresh.containsKey(f.getName())) {
                problems.add(f.getName() + " belongs to no route of the catalog any more (delete it)");
            }
        }
        assertTrue("docs/autos is not what the code draws now; run tools/render-autos.sh (or .bat) and commit docs/autos:\n  "
                + String.join("\n  ", problems), problems.isEmpty());
    }

    @Test
    public void theGalleryComparisonSeesAChangedWordAndIgnoresLineEnds() {
        String page = RouteGallery.debugIndexHtml(RouteCatalog.all());
        assertNull("the same text is not different", firstDifference(page, page));
        assertNull("CRLF is not a difference", firstDifference(lineFeeds(page.replace("\n", "\r\n")), page));
        String old = page.replace("HIVE TIP", "HIVE tip");
        String why = firstDifference(old, page);
        assertNotNull("a changed word is reported", why);
        assertTrue(why, why.contains("line "));
    }

    /** Null if the texts are equal, else a sentence naming the first line that differs (each version cut to 160 characters). */
    private static String firstDifference(String committed, String fresh) {
        if (committed.equals(fresh)) {
            return null;
        }
        String[] a = committed.split("\n", -1);
        String[] b = fresh.split("\n", -1);
        for (int i = 0; i < Math.max(a.length, b.length); i++) {
            String x = i < a.length ? a[i] : "(no such line)";
            String y = i < b.length ? b[i] : "(no such line)";
            if (!x.equals(y)) {
                return "first difference at line " + (i + 1) + ": committed [" + cut(x) + "] but now [" + cut(y) + "]";
            }
        }
        return "the texts differ";
    }

    private static String cut(String line) {
        return line.length() <= 160 ? line : line.substring(0, 160) + "...";
    }
}
