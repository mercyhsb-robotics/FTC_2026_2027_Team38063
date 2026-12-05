package org.firstinspires.ftc.teamcode.logic.render;

import java.io.File;
import java.io.IOException;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;

/**
 * Writes the route gallery of {@link RouteCatalog} to the folder in args[0] (default {@link #DEFAULT_DIR}); prints a line per route.
 * Run {@code tools/render-autos.sh} or {@code .bat}. Exits normally even if a route has ERROR findings: they describe the route.
 */
public final class RenderRoutesMain {
    /** Default output folder, relative to the repository root. */
    public static final String DEFAULT_DIR = "docs/autos";

    private RenderRoutesMain() {
    }

    public static void main(String[] args) throws IOException {
        File dir = new File(args.length > 0 ? args[0] : DEFAULT_DIR);
        List<AutoRoute> routes = RouteCatalog.all();
        List<String> written = RouteGallery.write(dir, routes);
        System.out.println("Wrote " + written.size() + " files to " + dir.getAbsolutePath() + " (" + RouteGallery.INDEX_FILE + " and "
                + (written.size() - 1) + " SVG diagrams).");
        System.out.println();
        System.out.println(String.format(Locale.ROOT, "%-28s %7s %7s %7s  %-8s %s", "route", "time", "points", "POLLEN", "1st tip",
                "validator"));
        for (AutoRoute route : routes) {
            RouteAnalysis a = route.analyze();
            List<Issue> issues = RouteValidator.check(route);
            int errors = 0;
            for (Issue i : issues) {
                if (i.isError()) {
                    errors++;
                }
            }
            String status = issues.isEmpty() ? "no findings" : errors + " ERROR, " + (issues.size() - errors) + " WARN";
            System.out.println(String.format(Locale.ROOT, "%-28s %6.1fs %7d %7d  %-8s %s", route.id(), a.totalSeconds(), a.points(),
                    a.pollenBalance(), route.firstTip(), status));
        }
        // diagrams of removed routes stay behind: report them, do not delete
        File[] existing = dir.listFiles();
        if (existing != null) {
            for (File f : existing) {
                String name = f.getName();
                boolean diagram = name.endsWith("_red.svg") || name.endsWith("_blue.svg");
                if (diagram && !written.contains(name)) {
                    System.out.println();
                    System.out.println("Note: " + name + " belongs to no route in the catalog any more; delete it if the route was removed.");
                }
            }
        }
    }
}
