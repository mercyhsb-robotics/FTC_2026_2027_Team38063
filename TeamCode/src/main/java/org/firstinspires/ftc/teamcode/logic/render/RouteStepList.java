package org.firstinspires.ftc.teamcode.logic.render;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.StartPlacement;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * A route in plain words for printed pages: title, one summary line and a numbered step list with times.
 * Step N here is badge N on the diagram. Only step 1 (where to start) differs between RED and BLUE.
 * Used by the print diagrams (docs/autos) and the drive team booklet.
 */
public final class RouteStepList {
    /** One numbered step. */
    public static final class Line {
        /** The number on the diagram (1 = the start). */
        public final int number;
        public final StepKind kind;
        /** What the robot does, in plain words, without the time. */
        public final String text;
        /** Route clock (s) when the step starts and ends. */
        public final double startSec;
        public final double endSec;

        Line(int number, StepKind kind, String text, double startSec, double endSec) {
            this.number = number;
            this.kind = kind;
            this.text = text;
            this.startSec = startSec;
            this.endSec = endSec;
        }

        /** "0-6 s", or "at 9.9 s" for a step that takes no time; a wait for a tip says its times are the plan ("planned 3.4-12.5 s"). */
        public String timeText() {
            String t = endSec - startSec < 0.05 ? "at " + sec(startSec) + " s" : sec(startSec) + "-" + sec(endSec) + " s";
            return kind == StepKind.WAIT_FOR_TIP ? "planned " + t : t;
        }

        /** The text and the time: "Shoot 4 POLLEN into the UP cell (0-6 s)". */
        public String fullText() {
            return text + " (" + timeText() + ")";
        }
    }

    private final AutoRoute route;
    private final RouteAnalysis analysis;
    private final int menuNumber;
    private final List<Line> lines;
    private final String startRed;
    private final String startBlue;
    /** True for the one list a page shows beside both pictures (RED words, with the BLUE tile where it differs). */
    private final boolean both;

    private RouteStepList(AutoRoute route, RouteAnalysis analysis, int menuNumber, boolean both) {
        this.route = route;
        this.analysis = analysis;
        this.menuNumber = menuNumber;
        this.both = both;
        this.startRed = startText(route.forAlliance(Alliance.RED));
        this.startBlue = startText(route.forAlliance(Alliance.BLUE));
        List<Line> out = new ArrayList<Line>();
        for (RouteAnalysis.StepInfo info : analysis.steps()) {
            String text;
            if (info.step.kind() == StepKind.START) {
                text = both ? bothStartText(route.forAlliance(Alliance.RED), route.forAlliance(Alliance.BLUE))
                        : route.alliance() == Alliance.RED ? startRed : startBlue;
            } else {
                text = words(info);
            }
            boolean last = info.index == analysis.steps().size() - 1;
            if (last && analysis.leave() && TileGrid.nameAt(info.to.x, info.to.y).equals(TileGrid.nameAt(route.startPose().x, route.startPose().y))) {
                // LEAVE is scored where the robot ends: touching no wall. Ending in the start tile still counts.
                text += " (it ends touching no wall, so LEAVE counts even in its start tile)";
            }
            out.add(new Line(info.index + 1, info.step.kind(), text, info.startSec, info.endSec()));
        }
        this.lines = Collections.unmodifiableList(out);
    }

    /** The steps of {@code route} for {@code alliance}, with the default timing. */
    public static RouteStepList of(AutoRoute route, Alliance alliance) {
        return of(route, alliance, new TimingModel());
    }

    /** The steps of {@code route} for {@code alliance} with {@code timing}. */
    public static RouteStepList of(AutoRoute route, Alliance alliance, TimingModel timing) {
        AutoRoute own = route.forAlliance(alliance);
        return new RouteStepList(own, RouteAnalysis.of(own, new FieldModel(), timing), RouteCatalog.menuNumber(route.id()), false);
    }

    /** One list for a page that shows RED and BLUE side by side: step 1 names both starts. */
    public static RouteStepList forBoth(AutoRoute route, TimingModel timing) {
        AutoRoute red = route.forAlliance(Alliance.RED);
        return new RouteStepList(red, RouteAnalysis.of(red, new FieldModel(), timing), RouteCatalog.menuNumber(route.id()), true);
    }

    /** As {@link #of(AutoRoute, Alliance, TimingModel)} from an analysis the caller already has (its route's alliance). */
    static RouteStepList of(RouteAnalysis analysis, int menuNumber) {
        return new RouteStepList(analysis.route(), analysis, menuNumber, false);
    }

    /** The Driver Station menu number (0 = not in the catalog). */
    public int menuNumber() {
        return menuNumber;
    }

    /** The short menu name, e.g. "TIP 1: shoot 4, park". */
    public String menuName() {
        return RouteMenuNames.of(route);
    }

    /** "Route 3 - TIP 1: shoot 4, park" (the menu name alone if the route has no number), as printed ({@link #printName}). */
    public String title() {
        return menuNumber <= 0 ? printName(menuName()) : "Route " + menuNumber + " - " + printName(menuName());
    }

    /** A menu name as printed on paper: "M^2" (how the Driver Station writes it) becomes "M\u00b2". */
    public static String printName(String menuName) {
        return menuName.replace("M^2", "M\u00b2");
    }

    /** The start tile of the route for an alliance, e.g. "C1". */
    public String startTile(Alliance alliance) {
        AutoRoute r = route.forAlliance(alliance);
        return TileGrid.nameAt(r.startPose().x, r.startPose().y);
    }

    /** How the route ends: "PARK", "HIDE", "LEAVE" or "stays at start (no LEAVE)". */
    public String ending() {
        if (analysis.park()) {
            return "PARK";
        }
        if (RouteMenuNames.of(route).toLowerCase(Locale.ROOT).contains("hide")) {
            return "HIDE";
        }
        return analysis.leave() ? "LEAVE" : "stays at start (no LEAVE)";
    }

    /** The planned time (s) of the whole route. */
    public double seconds() {
        return analysis.totalSeconds();
    }

    /** "about 14 s of 30 s" (rounded the same way as the Auto Route Picker's INIT line, {@link #aboutSeconds}). */
    public String timeText() {
        return "about " + aboutSeconds(analysis.totalSeconds()) + " s of " + Math.round(GameRules.AUTO_DURATION_SEC) + " s";
    }

    /** A route time rounded to whole seconds for "about N s": the one rule for paper and the Driver Station (19.4 -> 19, 19.5 -> 20). */
    public static long aboutSeconds(double seconds) {
        return Math.round(seconds);
    }

    /** Our robot's AUTO points (a partner's tip is never counted). */
    public int points() {
        return analysis.points();
    }

    /**
     * What the points count, e.g. "28 AUTO points (tip, LEAVE and PARK only)": the HIVE tip our volley makes, LEAVE and PARK. POLLEN
     * in the HIVE and a partner's tip are not counted.
     */
    public String pointsText() {
        List<String> parts = new ArrayList<String>();
        if (analysis.tipPoints() > 0) {
            parts.add("tip");
        }
        if (analysis.leavePoints() > 0) {
            parts.add("LEAVE");
        }
        if (analysis.parkPoints() > 0) {
            parts.add("PARK");
        }
        String what = parts.isEmpty() ? "" : parts.size() == 1 ? " for " + parts.get(0)
                : parts.size() == 2 ? " for " + parts.get(0) + " and " + parts.get(1)
                : " for " + parts.get(0) + ", " + parts.get(1) + " and " + parts.get(2);
        // POLLEN in the HIVE score too, but how many land is not known: they are named, not counted
        String pollen = !shoots() ? "" : analysis.partnerTipAssumed() ? ", plus POLLEN scored after the partner's tip" : ", plus POLLEN scored";
        return points() + " AUTO points" + what + pollen;
    }

    /** True if the route shoots POLLEN. */
    private boolean shoots() {
        for (RouteAnalysis.StepInfo info : analysis.steps()) {
            if (info.step.kind() == StepKind.SHOOT) {
                return true;
            }
        }
        return false;
    }

    /** "start tile C1  |  ends: PARK  |  about 10 s of 30 s  |  28 AUTO points (...)" for one alliance (null = both tiles). */
    public String summary(Alliance alliance) {
        String tile = alliance == null ? "start tile RED " + startTile(Alliance.RED) + ", BLUE " + startTile(Alliance.BLUE)
                : "start tile " + startTile(alliance);
        return tile + "  |  ends: " + ending() + "  |  " + timeText() + "  |  " + pointsText();
    }

    /** The numbered steps; step 1 is the start. */
    public List<Line> lines() {
        return lines;
    }

    /** Where to put the robot for an alliance, e.g. "Start in tile C1, front on audience wall, centered on C1". */
    public String startLine(Alliance alliance) {
        return alliance == Alliance.RED ? startRed : startBlue;
    }

    /** What the alliance partner must do for this route, or "" if the route does not need the partner. */
    public String partnerNote() {
        if (!analysis.partnerTipAssumed()) {
            return "";
        }
        double latest = analysis.latestPartnerTipSec();
        StringBuilder sb = new StringBuilder();
        if (Double.isInfinite(latest)) {
            sb.append("Partner tips our HIVE first (usually at ").append(sec(analysis.partnerTipSec())).append(" s); any tip time works.");
        } else {
            sb.append("Partner must tip our HIVE by ").append(sec1(PartnerTeamRoutes.quotedLatestTip(analysis))).append(" s (usually at ")
                    .append(sec1(analysis.partnerTipSec())).append(" s).");
        }
        RouteAnalysis g = analysis.giveUpPlan();
        double giveUp = giveUpSec();
        if (g != null && analysis.dependsOnTipConfirmation() && !Double.isNaN(giveUp)) {
            // the give-up time is a little later than the tip-by time: the camera needs a moment to be sure of a tip
            sb.append(" Our robot waits until ").append(sec1(giveUp)).append(" s (its camera needs a moment to be sure of the tip)");
            sb.append("; with no tip seen, it skips its shot");
            boolean hide = ending().equals("HIDE");
            sb.append(g.park() ? " and still parks." : g.leave() ? (hide ? " and still drives to its hiding corner (LEAVE points)."
                    : " and still drives off its start (LEAVE points).") : ".");
        }
        return sb.toString();
    }

    /** When the robot stops waiting for the tip (s), or NaN if it never waits for one. */
    public double giveUpSec() {
        for (RouteAnalysis.StepInfo info : analysis.steps()) {
            if (info.step.kind() == StepKind.WAIT_FOR_TIP) {
                return ((Step.WaitForTip) info.step).giveUpSec();
            }
        }
        return Double.NaN;
    }

    // ---- words for one step ----

    private String words(RouteAnalysis.StepInfo info) {
        Step step = info.step;
        boolean last = info.index == analysis.steps().size() - 1;
        switch (step.kind()) {
            case DRIVE:
                return driveWords(info, (Step.Drive) step) + (last ? lastDriveEnd(info) : "");
            case INTAKE:
                return intakeWords(info, (Step.Intake) step);
            case SHOOT:
                return shootWords(info, (Step.Shoot) step);
            case WAIT_FOR_TIP:
                return (analysis.partnerTipAssumed() ? "Wait until the camera sees the partner's tip" : "Wait until the camera sees the HIVE tip")
                        + ", at most until " + sec1(((Step.WaitForTip) step).giveUpSec()) + " s";
            case WAIT: {
                Step.Wait wait = (Step.Wait) step;
                if (!wait.isUntil()) {
                    return "Wait " + sec(wait.seconds()) + " s";
                }
                // a hold that is already over in the plan only matters when the robot gets here early (after skipping its shot)
                return wait.untilSec() <= info.startSec + 0.05 ? "If it is early, wait here until " + sec(wait.untilSec()) + " s; usually no wait"
                        : "Hold until " + sec(wait.untilSec()) + " s";
            }
            case PARK:
                return (analysis.park() ? "Park partly in the LOADING ZONE" : "Stop (not inside the LOADING ZONE)")
                        + (info.pollenAfter > 0 ? ", holding " + info.pollenAfter + " POLLEN for TeleOp" : "");
            default:
                return step.describe();
        }
    }

    /**
     * Route labels that are RED-only words ("up the left corridor": BLUE drives down the right side) or code words, in words that fit
     * both pictures. Labels not listed keep their own words.
     */
    private static final String[][] PLAIN_DRIVE = {
            {"up the left corridor", "Drive along the corridor between the HIVE and our alliance wall"},
            {"up the corridor", "Drive along the corridor between the HIVE and our alliance wall"},
            {"corridor", "Drive along the corridor between the HIVE and our alliance wall"},
            {"up the side", "Drive up the field, on our side of the HIVE"},
            {"up the wall", "Drive along our alliance wall"},
            {"up past the zone", "Drive past the LOADING ZONE"},
            {"up, wide of the POLLEN", "Drive around the POLLEN on the floor (do not touch it)"},
            {"below the FLOWER", "Drive past the FLOWER, between it and the HIVE"},
            {"to the rear shot", "Drive to the second shot spot"},
            {"back to the shot", "Drive back to the shot spot"},
            {"to the shooting pose", "Drive to the shot spot"},
            {"step to the shooting pose", "Step to the shot spot"},
            {"step toward the cell", "Turn to face the cell and creep forward"},
            {"past Coastside", "Drive past the COASTSIDE CIRCUITS robot"},
            {"under the HIVE", "Drive under the HIVE and out the other side"},
            {"slide left", "Slide left (the robot's own left)"},
    };

    /** How the last step ends: "then stop", and what the robot still holds for TeleOp. */
    private static String lastDriveEnd(RouteAnalysis.StepInfo info) {
        return info.pollenAfter > 0 ? " and wait there holding " + info.pollenAfter + " POLLEN for TeleOp" : ", then stop";
    }

    /** Labels that already start with what the robot does ("slide left") are kept; the others get "Drive" in front. */
    private String driveWords(RouteAnalysis.StepInfo info, Step.Drive drive) {
        String label = drive.label().trim();
        String text = null;
        for (String[] p : PLAIN_DRIVE) {
            if (p[0].equals(label)) {
                text = p[1];
            }
        }
        if (text != null) {
            // a leg to the shot spot that also turns the robot (a side shot): say so, the picture shows the turned robot
            double turn = Math.abs(Math.toDegrees(org.firstinspires.ftc.teamcode.logic.geometry.Angles.normalize(info.to.heading - info.from.heading)));
            if (label.equals("to the shooting pose") && turn > 5.0) {
                text += ", turning sideways to aim";
            }
            return text;
        }
        if (label.equals("along the wall")) {
            // the drawn leg is the planned straight line: sideways, and a little off the wall at the same time
            double dx = Math.abs(info.to.x - info.from.x);
            double dy = Math.abs(info.to.y - info.from.y);
            boolean endWall = info.from.y < 24.0 || info.from.y > new FieldModel().size() - 24.0;
            return endWall == (dx > dy) ? "Slide to tile " + tileText(info.to.x, info.to.y) + ", easing off the wall"
                    : "Drive along the wall to tile " + tileText(info.to.x, info.to.y);
        }
        if (label.equals("top of the lane")) {
            return "Move to the shot spot in tile " + tileText(info.to.x, info.to.y);
        }
        if (label.equals("across")) {
            return "Drive across the field to tile " + tileText(info.to.x, info.to.y);
        }
        if (label.isEmpty()) {
            text = "Drive to the next spot";
        } else if (startsWithVerb(label)) {
            text = upperFirst(label);
        } else if (label.startsWith("top ")) {
            text = "Drive to the " + label;
        } else if (label.equals("to zone")) {
            text = "Drive to the LOADING ZONE";
        } else {
            text = "Drive " + label;
        }
        if (drive.allowsUnderHive() && !label.toUpperCase(Locale.ROOT).contains("HIVE")) {
            text += " (under the HIVE)";
        }
        // "the corner" alone does not say which one: name its tile
        if (text.contains("the corner") && !text.contains("the corner at")) {
            text = text.replaceFirst("the corner", "the corner at tile " + java.util.regex.Matcher.quoteReplacement(tileText(info.to.x, info.to.y)));
        }
        return text;
    }

    private static boolean startsWithVerb(String label) {
        for (String verb : new String[] {"line up", "hide", "slide", "step", "turn", "back up", "drive", "move", "go "}) {
            if (label.startsWith(verb)) {
                return true;
            }
        }
        return false;
    }

    /**
     * A tile: on the one list for both pictures, in RED words with the BLUE tile ("C5 (BLUE: D2)"); on the list of one alliance's
     * picture, that alliance's tile only.
     */
    private String tileText(double x, double y) {
        if (!both) {
            return TileGrid.nameAt(x, y);
        }
        double size = new FieldModel().size();
        boolean red = route.alliance() == Alliance.RED;
        double rx = red ? x : size - x;
        double ry = red ? y : size - y;
        return TileGrid.nameAt(rx, ry) + " (BLUE: " + TileGrid.nameAt(size - rx, size - ry) + ")";
    }

    /** Which FLOWER: "the FLOWER on our alliance wall", "the FLOWER on the rear wall (BLUE: audience wall)". */
    private String flowerName(Point2 c) {
        double size = new FieldModel().size();
        if (c.x < 10.0 || c.x > size - 10.0) {
            boolean redWall = c.x < 10.0;
            return (redWall == (route.alliance() == Alliance.RED)) ? "the FLOWER on our alliance wall" : "the FLOWER on the other alliance's wall";
        }
        if (!both) {
            return c.y < 10.0 ? "the FLOWER on the audience wall" : "the FLOWER on the rear wall";    // this picture's own wall
        }
        // RED words with the BLUE wall, for the one list of both pictures
        boolean audience = (c.y < 10.0) == (route.alliance() == Alliance.RED);
        return audience ? "the FLOWER on the audience wall (BLUE: rear wall)" : "the FLOWER on the rear wall (BLUE: audience wall)";
    }

    private String intakeWords(RouteAnalysis.StepInfo info, Step.Intake in) {
        if (in.source() == IntakeSource.FLOWER) {
            int cycles = info.press != null ? info.press.cycles : in.expectedCount();
            String wheel = (info.press != null ? info.press.wheel : in.wheel()).name().toLowerCase(Locale.ROOT);
            String which = wheel.equals("auto") ? "a" : "the " + wheel;
            String flower = info.press != null ? flowerName(analysis.field().flowerCenter(info.press.flower)) : "the FLOWER";
            return "Release " + flower + ": wiggle " + which + " wheel " + cycles + (cycles == 1 ? " time" : " times") + " to knock its "
                    + in.expectedCount() + " POLLEN onto the field";
        }
        if (in.source() == IntakeSource.GARDEN) {
            return "Pick up " + in.expectedCount() + " POLLEN at the GARDEN: drive in slowly with intake on, back out";
        }
        return "Pick up " + in.expectedCount() + " POLLEN from the floor";
    }

    private String shootWords(RouteAnalysis.StepInfo info, Step.Shoot shoot) {
        StringBuilder sb = new StringBuilder("Shoot ").append(shoot.count()).append(" POLLEN");
        if (info.shootPose != null && info.shootPose.distanceTo(route.startPose()) < 0.5) {
            sb.append(" from the start");
        }
        boolean cameUp = info.targetWasUp && info.upSideBefore != analysis.field().initialUpSide();
        // a cell the tip turned UP is drawn as DOWN (how it starts) with "UP after tip" in it
        sb.append(cameUp ? " into the cell the tip turned UP" : info.targetWasUp ? " into the UP cell" : " at the DOWN cell (they do not count)");
        if (info.tipped) {
            sb.append(": this tips the HIVE (+").append(GameRules.TIP_POINTS).append(" points)");
        }
        if (route.id().equals(PartnerTeamRoutes.M2) && shoot.count() < GameRules.PRELOAD_POLLEN) {
            // M^2 shoots fewer on purpose: TEAM M's next 4 into the same cell must not tip it
            sb.append(" (only ").append(shoot.count()).append(", so TEAM M's next 4 do not tip it)");
        }
        return sb.toString();
    }

    /** "Start in tile C1: front on the audience wall, centered on C1". */
    private static String startText(AutoRoute r) {
        String where = seams(plainWalls(StartPlacement.shortText(r)));
        if (where.startsWith("In the ")) {
            return "Start " + lowerFirst(where);     // "Start in the A6 corner: ..." (the corner already names the tile)
        }
        return "Start in tile "+ TileGrid.nameAt(r.startPose().x, r.startPose().y) + ": " + lowerFirst(where);
    }

    /**
     * Wall and edge words that read the same on both pictures: "red wall" is "the RED alliance wall", and the robot's "left edge" is
     * its "side edge" (the BLUE robot's left edge is on the right of the page).
     */
    static String plainWalls(String where) {
        return where.replace("left side on red wall", "side on the RED alliance wall").replace("left side on blue wall", "side on the BLUE alliance wall")
                .replace("right side on red wall", "side on the RED alliance wall").replace("right side on blue wall", "side on the BLUE alliance wall")
                .replace("left edge on", "robot's left edge on").replace("right edge on", "robot's right edge on")
                .replace("on red wall", "on the RED alliance wall").replace("on blue wall", "on the BLUE alliance wall")
                .replace("facing red wall", "facing the RED alliance wall").replace("facing blue wall", "facing the BLUE alliance wall")
                .replace("on audience wall", "on the audience wall").replace("on rear wall", "on the rear wall")
                .replace("facing audience wall", "facing the audience wall").replace("facing rear wall", "facing the rear wall");
    }

    /** "side edge on A6/B6 seam" -> "side edge on the line between A6 and B6" (a seam is the line between two floor tiles). */
    static String seams(String where) {
        return where.replaceAll("on ([A-F][1-6])/([A-F][1-6]) seam", "on the line between $1 and $2");
    }

    /**
     * Step 1 of the one list for both pictures, each tile once and each wall word with its BLUE word:
     * "Start: RED tile C1, BLUE tile D6; front on the audience wall (BLUE: rear wall), centered in the tile".
     */
    static String bothStartText(AutoRoute red, AutoRoute blue) {
        String r = ownWall(seams(plainWalls(StartPlacement.shortText(red))), Alliance.RED);
        String b = ownWall(seams(plainWalls(StartPlacement.shortText(blue))), Alliance.BLUE);
        String redTile = TileGrid.nameAt(red.startPose().x, red.startPose().y);
        String blueTile = TileGrid.nameAt(blue.startPose().x, blue.startPose().y);
        r = r.replace("centered on " + redTile, "centered in the tile");
        b = b.replace("centered on " + blueTile, "centered in the tile");
        String head;
        if (r.startsWith("In the ") && b.startsWith("In the ") && r.contains(": ") && b.contains(": ")) {
            // "In the A6 corner: ..." names the tile already
            head = "Start: RED " + lowerFirst(r.substring(0, r.indexOf(": "))) + ", BLUE " + lowerFirst(b.substring(0, b.indexOf(": ")));
            r = r.substring(r.indexOf(": ") + 2);
            b = b.substring(b.indexOf(": ") + 2);
        } else {
            head = "Start: RED tile " + redTile + ", BLUE tile " + blueTile;
        }
        r = lowerFirst(r);
        b = lowerFirst(b);
        String[] rc = r.split(", ");
        String[] bc = b.split(", ");
        if (rc.length != bc.length) {
            return head + "; RED " + r + "; BLUE " + b;
        }
        StringBuilder sb = new StringBuilder(head).append("; ");
        for (int i = 0; i < rc.length; i++) {
            sb.append(i == 0 ? "" : ", ").append(merged(rc[i], bc[i]));
        }
        return sb.toString();
    }

    /** The start's own alliance wall as "our alliance wall": the same words for RED and BLUE. */
    private static String ownWall(String where, Alliance a) {
        return where.replace("the " + a + " alliance wall", "our alliance wall");
    }

    /** One clause for both: "front on the audience wall" + "front on the rear wall" -> "front on the audience wall (BLUE: rear wall)". */
    private static String merged(String red, String blue) {
        if (red.equals(blue)) {
            return red;
        }
        String[] r = red.split(" ");
        String[] b = blue.split(" ");
        int same = 0;
        while (same < r.length - 1 && same < b.length - 1 && r[same].equals(b[same])) {
            same++;
        }
        StringBuilder rest = new StringBuilder();
        for (int i = same; i < b.length; i++) {
            rest.append(i == same ? "" : " ").append(b[i]);
        }
        return red + " (BLUE: " + rest + ")";
    }

    /** Seconds with one decimal always ("20.0"), for the tip-by and give-up times a partner is told. */
    static String sec1(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    static String sec(double v) {
        String s = String.format(Locale.ROOT, "%.1f", v);
        return s.endsWith(".0") ? s.substring(0, s.length() - 2) : s;
    }

    private static String lowerFirst(String s) {
        if (s.isEmpty() || s.length() > 1 && Character.isUpperCase(s.charAt(1))) {
            return s;      // "NOT LEGAL", "UP": keep capitals
        }
        return Character.toLowerCase(s.charAt(0)) + s.substring(1);
    }

    private static String upperFirst(String s) {
        return s.isEmpty() ? s : Character.toUpperCase(s.charAt(0)) + s.substring(1);
    }
}
