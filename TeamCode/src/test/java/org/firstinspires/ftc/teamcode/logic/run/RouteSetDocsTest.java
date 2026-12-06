package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteSet;

/**
 * The drive-team docs type the set titles and their route numbers by hand. These tests build the same text from
 * {@link RouteSet} and {@link RoutePicker}, so renaming a set or adding a route fails here until the docs are fixed.
 */
public class RouteSetDocsTest {

    /** README and CONTROLS.md: "SELF TIP (routes 1–12), PARTNER TIP (13–30), NO TIP (31–34), TEAM ROUTES (35–36)". */
    @Test
    public void readmeAndControlsListTheSetsAndTheirRoutes() throws IOException {
        List<String> parts = new ArrayList<String>();
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        for (int s = 0; s < p.setCount(); s++) {
            List<Integer> n = p.routeNumbersInSet();
            String range = n.get(0) + "–" + n.get(n.size() - 1);     // en dash, as in the docs
            parts.add(p.routeSet().title + " (" + (s == 0 ? "routes " : "") + range + ")");
            pressNextSet(p);
        }
        String list = String.join(", ", parts);
        for (String doc : new String[]{"README.md", "docs/CONTROLS.md"}) {
            assertTrue(doc + " must say '" + list + "'", flat(read(doc)).contains(list));
        }
    }

    /** AUTOS.md's how-to-pick table: "**TIP 1** (set SELF TIP, routes 1 to 12)" ... "(set TEAM ROUTES, routes 35 and 36)". */
    @Test
    public void autosTableNamesEachGroupsSetAndRoutes() throws IOException {
        String autos = flat(read("docs/AUTOS.md"));
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        for (int s = 0; s < p.setCount(); s++) {
            List<Integer> n = p.routeNumbersInSet();
            String join = n.size() == 2 ? " and " : " to ";
            String row = "**" + p.routeSet().group + "** (set " + p.routeSet().title + ", routes " + n.get(0) + join + n.get(n.size() - 1) + ")";
            assertTrue("AUTOS.md must say '" + row + "'", autos.contains(row));
            pressNextSet(p);
        }
    }

    /** The opening set line: README says "Set 1/4: SELF TIP", AUTOS.md shows the whole Driver Station line. */
    @Test
    public void theDocsShowTheOpeningSetLine() throws IOException {
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        String start = "Set 1/" + p.setCount() + ": " + p.routeSet().title;
        assertTrue("README.md must say '" + start + "'", flat(read("README.md")).contains("`" + start + "`"));
        assertTrue("AUTOS.md must show '" + p.setLine() + "'", flat(read("docs/AUTOS.md")).contains("`" + p.setLine() + "`"));
    }

    /** One RB press (down, then up). */
    private static void pressNextSet(RoutePicker p) {
        p.buttons(false, true, false, false, false, false);
        p.buttons(false, false, false, false, false, false);
    }

    /** A repo file as text (Gradle starts in TeamCode, an IDE may start in the repository root). */
    private static String read(String relativeToRepoRoot) throws IOException {
        File a = new File("../" + relativeToRepoRoot);
        File use = a.exists() ? a : new File(relativeToRepoRoot);
        if (!use.exists()) {
            throw new AssertionError("Cannot find " + relativeToRepoRoot + " from " + new File(".").getAbsolutePath());
        }
        return new String(Files.readAllBytes(use.toPath()), StandardCharsets.UTF_8);
    }

    /** Text with whitespace runs turned into single spaces, so a wrapped sentence still matches. */
    private static String flat(String text) {
        return text.replaceAll("\\s+", " ");
    }
}
