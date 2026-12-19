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

    /**
     * README and CONTROLS.md: "SELF TIP (routes 1–2, 10), PARTNER TIP (3–5, 11), NO TIP (6), TEAM ROUTES (7–9, 12)": runs of neighbours
     * as a range, the rest by commas (2026-12-18: routes 10 to 12 close three sets; one route: no range).
     */
    @Test
    public void readmeAndControlsListTheSetsAndTheirRoutes() throws IOException {
        List<String> parts = new ArrayList<String>();
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        for (int s = 0; s < p.setCount(); s++) {
            List<Integer> n = p.routeNumbersInSet();
            String range = runs(n, "–");     // en dash, as in the docs
            String word = s > 0 ? "" : n.size() == 1 ? "route " : "routes ";
            parts.add(p.routeSet().title + " (" + word + range + ")");
            pressNextSet(p);
        }
        String list = String.join(", ", parts);
        for (String doc : new String[]{"README.md", "docs/CONTROLS.md"}) {
            assertTrue(doc + " must say '" + list + "'", flat(read(doc)).contains(list));
        }
    }

    /**
     * AUTOS.md's how-to-pick table: "**SELF TIP** (routes 1, 2 and 10)", "**PARTNER TIP** (routes 3 to 5 and 11)", "**NO TIP** (route 6)",
     * "**TEAM ROUTES** (routes 7 to 9 and 12)" (a run of three or more as "a to b", the last item after "and").
     */
    @Test
    public void autosTableNamesEachGroupsSetAndRoutes() throws IOException {
        String autos = flat(read("docs/AUTOS.md"));
        RoutePicker p = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        for (int s = 0; s < p.setCount(); s++) {
            List<Integer> n = p.routeNumbersInSet();
            String numbers = (n.size() == 1 ? "route " : "routes ") + words(n);
            String row = "**" + p.routeSet().title + "** (" + numbers + ")";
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

    /** Runs of neighbours joined by {@code dash}, the rest by commas: 1, 2, 10 = "1–2, 10". */
    private static String runs(List<Integer> n, String dash) {
        StringBuilder b = new StringBuilder();
        for (int k = 0; k < n.size(); ) {
            int end = k;
            while (end + 1 < n.size() && n.get(end + 1) == n.get(end) + 1) {
                end++;
            }
            b.append(k == 0 ? "" : ", ").append(n.get(k)).append(end > k ? dash + n.get(end) : "");
            k = end + 1;
        }
        return b.toString();
    }

    /** In words: 1, 2, 10 = "1, 2 and 10"; 3, 4, 5, 11 = "3 to 5 and 11"; 2, 3 = "2 and 3". */
    private static String words(List<Integer> n) {
        List<String> items = new ArrayList<String>();
        for (int k = 0; k < n.size(); ) {
            int end = k;
            while (end + 1 < n.size() && n.get(end + 1) == n.get(end) + 1) {
                end++;
            }
            if (end - k >= 2) {
                items.add(n.get(k) + " to " + n.get(end));
            } else {
                for (int i = k; i <= end; i++) {
                    items.add("" + n.get(i));
                }
            }
            k = end + 1;
        }
        return items.size() == 1 ? items.get(0)
                : String.join(", ", items.subList(0, items.size() - 1)) + " and " + items.get(items.size() - 1);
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
