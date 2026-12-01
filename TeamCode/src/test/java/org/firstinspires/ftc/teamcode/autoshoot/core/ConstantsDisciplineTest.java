package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.lang.reflect.Field;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Keeps the "one constants file" rule honest: valid constants, PLACEHOLDERS match ADD markers, no hidden tunable numbers in logic classes.
 * Marker = first word of a constant's comment: FIXED (manual or CAD), ADD (waiting for a measurement), VERIFY (check once), TUNE (adjust).
 */
public class ConstantsDisciplineTest {
    /** The robot code's folder, below src/main/java. */
    private static final String PKG = "org/firstinspires/ftc/teamcode/";

    /** Finds a main-source file whether tests start in TeamCode or in the repository root; throws if neither exists. */
    private static File source(String relative) {
        File a = new File("src/main/java/" + PKG + relative);
        if (a.exists()) {
            return a;
        }
        File b = new File("TeamCode/src/main/java/" + PKG + relative);
        if (b.exists()) {
            return b;
        }
        throw new AssertionError("Cannot find " + relative + " from " + new File(".").getAbsolutePath());
    }

    /** Reads a whole source file as UTF-8 text. */
    private static String read(File f) throws IOException {
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }


    /**
     * Situation: the real BioBuzzConstants run through ConstantsCheck (as at INIT).
     * Expected: no errors AND no warnings, so a suspicious value must be fixed or reconsidered.
     */
    @Test
    public void theShippedConstantsAreValid() {
        ConstantsCheck.Report r = ConstantsCheck.run();
        assertTrue("constants errors: " + r.errors, r.ok());
        assertTrue("constants warnings: " + r.warnings, r.warnings.isEmpty());
    }

    /**
     * Situation: BioBuzzConstants.java read as text; every constant whose comment starts with ADD is compared with PLACEHOLDERS.
     * Expected: the two sets are identical (the TeleOp shows PLACEHOLDERS at INIT).
     */
    @Test
    public void theTrackedPlaceholdersMatchTheAddMarkersInTheSource() throws IOException {
        String src = read(source("BioBuzzConstants.java"));
        Set<String> marked = new TreeSet<String>();
        // Group 1 = the /** */ comment text, group 2 = the name of the constant that follows it.
        // 'final' is optional: tunable constants are plain 'public static' so the Kinetic dashboard can change them live.
        Pattern doc = Pattern.compile("/\\*\\*(.*?)\\*/\\s*public static (?:final )?[\\w\\[\\]<>.]+ (\\w+)", Pattern.DOTALL);
        Matcher m = doc.matcher(src);
        while (m.find()) {
            // Strip the leading * of each comment line.
            String body = m.group(1).replaceAll("(?m)^\\s*\\*", "").trim();
            // ADD marks a placeholder waiting for a measurement.
            if (body.startsWith("ADD")) {
                // Spell it 'Group.NAME', the way PLACEHOLDERS does.
                marked.add(enclosingGroup(src, m.start()) + "." + m.group(2));
            }
        }
        Set<String> listed = new TreeSet<String>(Arrays.asList(BioBuzzConstants.PLACEHOLDERS));
        assertEquals("PLACEHOLDERS must list exactly the constants whose comment starts with ADD", marked, listed);
    }

    /** The nested class (Robot, Shooter, ...) a source position falls in: the last 'public static final class X' before it. */
    private static String enclosingGroup(String src, int index) {
        Matcher c = Pattern.compile("public static final class (\\w+)").matcher(src.substring(0, index));
        String last = "";
        while (c.find()) {
            last = c.group(1);
        }
        return last;
    }

    /**
     * Situation: each 'Group.NAME' string in PLACEHOLDERS, for example 'Vision.CAMERA_HEIGHT_IN'.
     * Expected: BioBuzzConstants has a nested class Group with a public field NAME (so a typo is not silently ignored).
     */
    @Test
    public void everyTrackedPlaceholderNamesARealConstant() throws Exception {
        for (String name : BioBuzzConstants.PLACEHOLDERS) {
            String[] parts = name.split("\\.");
            assertEquals(name, 2, parts.length);
            // Reflection (finding a class or field by name at run time): getField throws if the name does not exist.
            Class<?> group = Class.forName("org.firstinspires.ftc.teamcode.BioBuzzConstants$" + parts[0]);
            Field f = group.getField(parts[1]);
            assertTrue(name, f != null);
        }
    }


    /** Files of autoshoot/routes that are DATA (poses, headings, counts an author types in); the rest of that package is scanned. */
    private static final Set<String> ROUTE_DATA_FILES = new HashSet<String>(Arrays.asList(
            "RouteCatalog.java", "SelfTipRoutes.java", "PartnerTipRoutes.java", "StartShortcuts.java"));

    /**
     * Files that decide or command hardware, so no tunable number may appear: autoshoot core, hardware, routes (not the data files),
     * run, diagnostics (not ConstantsCheck.java), plus Launcher.java and BioBuzzRobot.java. autoshoot/render is not scanned (pixel layout).
     */
    private static List<File> logicFiles() {
        List<File> out = new ArrayList<File>();
        for (String dir : new String[]{"autoshoot/core", "autoshoot/hardware", "autoshoot/routes", "autoshoot/run", "diagnostics"}) {
            File[] files = source(dir).listFiles();
            if (files != null) {
                for (File f : files) {
                    if (f.getName().endsWith(".java") && !f.getName().equals("ConstantsCheck.java")
                            && !(dir.equals("autoshoot/routes") && ROUTE_DATA_FILES.contains(f.getName()))) {
                        out.add(f);
                    }
                }
            }
        }
        out.add(source("mechanisms/launcher/Launcher.java"));
        out.add(source("teleop/BioBuzzRobot.java"));
        return out;
    }

    /**
     * Situation: the list of scanned files, asked by name.
     * Expected: the logic files of autoshoot/routes are scanned; route data files are not.
     */
    @Test
    public void everyLogicFileOfTheRoutesPackageIsScannedAndOnlyTheRouteDataIsNot() {
        Set<String> scanned = new TreeSet<String>();
        for (File f : logicFiles()) {
            if (f.getParentFile().getName().equals("routes")) {
                scanned.add(f.getName());
            }
        }
        for (String logic : new String[]{"RouteValidator.java", "RouteAnalysis.java", "TimingModel.java", "TipRules.java", "TipModel.java", "Sweep.java",
                "AllianceField.java", "DrivePath.java", "AutoRoute.java", "Step.java", "FlowerWiggle.java", "FlowerWiggleSequence.java", "FlowerPress.java",
                "WheelChoice.java", "PressRules.java", "LegSweeps.java", "StartRules.java", "StartPoseSearch.java", "StartRobustness.java", "Wall.java",
                "RouteTemplate.java"}) {
            assertTrue(logic + " must be scanned; scanned: " + scanned, scanned.contains(logic));
        }
        for (String data : ROUTE_DATA_FILES) {
            assertTrue(data + " is route data and is not scanned", !scanned.contains(data));
        }
        assertTrue("scanned " + scanned.size() + " route files", scanned.size() >= 20);
    }

    /**
     * Allowed numbers (maths, indexing, unit conversion): 0 to 4, 0.5, rounding guards 1e-9 and 1e-6,
     * 1.0e9 (ns per s), 1000 (ms per s), 100.0 (percent).
     */
    private static final Set<String> ALLOWED = new HashSet<String>(Arrays.asList(
            "0", "1", "2", "3", "4", "0.0", "1.0", "2.0", "0.5", "1e-9", "1e-6", "1.0e9",
            "1000", "1000.0", "100.0"));

    /**
     * Situation: the text of every logic file, with comments, string literals, annotations and named 'static final' constants removed.
     * Expected: no number is left except the ALLOWED ones; a failure lists file, line and number (move it to BioBuzzConstants).
     */
    @Test
    public void noTunableNumbersAreHiddenInTheLogicClasses() throws IOException {
        List<String> violations = new ArrayList<String>();
        for (File f : logicFiles()) {
            violations.addAll(hiddenNumbers(f.getName(), read(f)));
        }
        Collections.sort(violations);
        assertTrue("Tunable numbers belong in BioBuzzConstants (or a named private constant):\n  "
                + join(violations), violations.isEmpty());
    }

    /**
     * The tunable numbers hidden in one Java file's text, as "file:line  number  code" entries. Comments, strings, annotations and named
     * {@code static final} constants are removed first, and the ALLOWED numbers are skipped.
     */
    private static List<String> hiddenNumbers(String fileName, String text) {
        // Numbers (optional exponent or f/L suffix) that are not part of a longer name such as x1.
        Pattern number = Pattern.compile("(?<![\\w.])(\\d+\\.\\d+(?:[eE][+-]?\\d+)?|\\d+(?:[eE][+-]?\\d+)?)[fFdDlL]?(?![\\w.])");
        List<String> violations = new ArrayList<String>();
        // Block comments take their line breaks with them, so reported line numbers are smaller than real ones: search for the code shown.
        text = text.replaceAll("(?s)/\\*.*?\\*/", "");
        String[] lines = text.split("\\r?\\n");
        for (int i = 0; i < lines.length; i++) {
            // Drop // comments and blank out strings, so their words are not read as numbers.
            String line = lines[i].replaceAll("//.*$", "").replaceAll("\"([^\"\\\\]|\\\\.)*\"", "\"\"");
            if (line.contains("static final") || line.trim().startsWith("@")) {
                continue; // a NAMED constant is fine
            }
            Matcher m = number.matcher(line);
            while (m.find()) {
                if (!ALLOWED.contains(m.group(1))) {
                    violations.add(fileName + ":" + (i + 1) + "  " + m.group(1) + "   " + lines[i].trim());
                }
            }
        }
        return violations;
    }

    /**
     * Situation: a made-up validator rule with a hidden number ({@code minRetreat - 6.5}), then with a named constant instead.
     * Expected: the hidden one is reported with line and number; the named ones and the ALLOWED numbers are not.
     */
    @Test
    public void theScannerSeesAThresholdHiddenInAValidatorStyleRule() {
        String hidden = "final class RouteRule {\n"
                + "    private static final double EPS = 1e-9;\n"
                + "    static boolean tooShort(double retreatIn) {\n"
                + "        return retreatIn < 6.5 - EPS;          // 6.5 is a hidden tunable\n"
                + "    }\n"
                + "}\n";
        List<String> found = hiddenNumbers("RouteRule.java", hidden);
        assertEquals(found.toString(), 1, found.size());
        assertTrue(found.get(0), found.get(0).contains("6.5"));
        assertTrue(found.get(0), found.get(0).startsWith("RouteRule.java:4"));

        String named = "final class RouteRule {\n"
                + "    private static final double MIN_RETREAT_IN = 6.5;\n"
                + "    static boolean tooShort(double retreatIn) {\n"
                + "        return retreatIn < MIN_RETREAT_IN - 1e-9 && retreatIn / 2.0 > 0.5 * retreatIn - 1;\n"
                + "    }\n"
                + "    static boolean tooShort2(double retreatIn) {\n"
                + "        return retreatIn < BioBuzzConstants.Auto.FLOWER_RETREAT_LENGTH_IN;   // 7.25 in a comment is fine\n"
                + "    }\n"
                + "}\n";
        assertTrue(hiddenNumbers("RouteRule.java", named).toString(), hiddenNumbers("RouteRule.java", named).isEmpty());
    }

    /** Joins the violation lines into one block for the failure message. */
    private static String join(List<String> lines) {
        StringBuilder sb = new StringBuilder();
        for (String l : lines) {
            sb.append(l).append("\n  ");
        }
        return sb.toString();
    }
}
