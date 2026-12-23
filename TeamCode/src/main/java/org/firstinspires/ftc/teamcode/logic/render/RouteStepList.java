package org.firstinspires.ftc.teamcode.logic.render;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * A route in plain words for printed pages: title, summary line and numbered steps with times (step N is badge N on the diagram).
 * Used by the print diagrams (docs/autos) and the drive team booklet.
 */
public final class RouteStepList {
    /** One numbered step. */
    public static final class Line {
        /** The number on the diagram (1 = the start). */
        public final int number;
        public final StepKind kind;
        /** What the robot does, without the time. */
        public final String text;
        /** Route clock (s) when the step starts and ends. */
        public final double startSec;
        public final double endSec;
        /** True for a step only for "no tip seen": its times are on the no-tip timeline. */
        public final boolean noTip;

        Line(int number, StepKind kind, String text, double startSec, double endSec, boolean noTip) {
            this.number = number;
            this.kind = kind;
            this.text = text;
            this.startSec = startSec;
            this.endSec = endSec;
            this.noTip = noTip;
        }

        /** "0-6 s", "at 9.9 s", "planned 3.4-12.5 s" (a tip wait) or "no tip: 16.3-17.6 s". */
        public String timeText() {
            String t = endSec - startSec < 0.05 ? "at " + sec(startSec) + " s" : sec(startSec) + "-" + sec(endSec) + " s";
            if (noTip) {
                return "no tip: " + t;
            }
            return kind == StepKind.WAIT_FOR_TIP ? "planned " + t : t;
        }

        /** "Shoot 4 POLLEN into the UP cell (0-6 s)". */
        public String fullText() {
            return text + " (" + timeText() + ")";
        }
    }

    /** The mark of a collect the robot skips if no tip is seen (still full); explained on the key page. */
    public static final String NO_SHOT_SKIP = "skip if no tip";
    /** The mark of a step that runs only if no tip is seen; explained on the key page. */
    public static final String NO_TIP_ONLY = "only if no tip";

    private final AutoRoute route;
    private final RouteAnalysis analysis;
    private final int menuNumber;
    private final List<Line> lines;

    /** {@code both}: one list beside both pictures (RED words, with the BLUE tile where it differs). */
    private RouteStepList(AutoRoute route, RouteAnalysis analysis, int menuNumber, boolean both) {
        this.route = route;
        this.analysis = analysis;
        this.menuNumber = menuNumber;
        StepWords words = new StepWords(analysis, both);
        List<Line> out = new ArrayList<Line>();
        for (RouteAnalysis.StepInfo info : analysis.steps()) {
            // a step only for "no tip seen" reads as the give-up plan plays it: the full plan skips it
            RouteAnalysis.StepInfo shown = analysis.stepAsPlayed(info.index);
            // step 1 is short (tile and the main wall): every placing detail is on the place line ({@link #placeText})
            String text = info.step.kind() == StepKind.START ? StartWords.shortStart(route, both) : words.words(shown);
            out.add(new Line(info.index + 1, info.step.kind(), text, shown.startSec, shown.endSec(), route.giveUpOnly(info.index)));
        }
        this.lines = Collections.unmodifiableList(out);
    }

    /** The steps of {@code route} for {@code alliance}, with the default timing. */
    public static RouteStepList of(AutoRoute route, Alliance alliance) {
        AutoRoute own = route.forAlliance(alliance);
        return new RouteStepList(own, RouteAnalysis.of(own, new FieldModel(), new TimingModel()), RouteCatalog.menuNumber(route.id()), false);
    }

    /** One list for a page that shows RED and BLUE side by side: step 1 names both starts. */
    public static RouteStepList forBoth(AutoRoute route, TimingModel timing) {
        AutoRoute red = route.forAlliance(Alliance.RED);
        return new RouteStepList(red, RouteAnalysis.of(red, new FieldModel(), timing), RouteCatalog.menuNumber(route.id()), true);
    }

    /** From an analysis the caller already has (its route's alliance). */
    static RouteStepList of(RouteAnalysis analysis, int menuNumber) {
        return new RouteStepList(analysis.route(), analysis, menuNumber, false);
    }
    /** The short menu name, e.g. "WAIT, SHOOT 4, FLOWER, SHOOT 4, PARK". */
    public String menuName() {
        return RouteMenuNames.of(route);
    }

    /** "Route 3 \u00b7 MENU NAME" as printed (the menu name alone if the route has no number). */
    public String title() {
        return menuNumber <= 0 ? printName(menuName()) : "Route " + menuNumber + " \u00b7 " + printName(menuName());
    }

    /** A menu name as printed on paper: "M^2" becomes "M\u00b2". */
    public static String printName(String menuName) {
        return menuName.replace("M^2", "M\u00b2");
    }

    /** The start tile for an alliance, e.g. "C1". */
    public String startTile(Alliance alliance) {
        AutoRoute r = route.forAlliance(alliance);
        return TileGrid.nameAt(r.startPose().x, r.startPose().y);
    }

    /** How the route ends: "PARK", "LEAVE" or "Stays at start (no LEAVE)". */
    public String ending() {
        if (analysis.park()) {
            return "PARK";
        }
        return analysis.leave() ? "LEAVE" : "Stays at start (no LEAVE)";
    }

    /** The planned time (s) of the whole route. */
    public double seconds() {
        return analysis.totalSeconds();
    }

    /** "about 14 s of 30 s". */
    public String timeText() {
        return "about " + aboutSeconds(analysis.totalSeconds()) + " s of " + Math.round(GameRules.AUTO_DURATION_SEC) + " s";
    }

    /** A route time in whole seconds: the one rule for paper and the Driver Station (19.4 -> 19, 19.5 -> 20). */
    public static long aboutSeconds(double seconds) {
        return Math.round(seconds);
    }

    /** Our robot's AUTO points (a partner's tip is never counted). */
    public int points() {
        return analysis.points();
    }

    /** E.g. "28 AUTO points for tip, LEAVE and PARK + scored POLLEN" (how many POLLEN land is not known, so they are not counted). */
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
        boolean shoots = false;
        for (RouteAnalysis.StepInfo info : analysis.steps()) {
            shoots |= info.step.kind() == StepKind.SHOOT;
        }
        return points() + " AUTO points" + what + (shoots ? " + scored POLLEN" : "");
    }

    /** The summary line for one alliance (null = both tiles). */
    public String summary(Alliance alliance) {
        String tile = alliance == null ? "Start tile RED " + startTile(Alliance.RED) + ", BLUE " + startTile(Alliance.BLUE)
                : "Start tile " + startTile(alliance);
        return tile + "  |  Ends: " + ending() + "  |  " + timeText() + "  |  " + pointsText();
    }

    /** The numbered steps; step 1 is the start. */
    public List<Line> lines() {
        return lines;
    }

    /** Where to put the robot, for both pictures, in full (the route page's place line). */
    public String placeText() {
        return StartWords.placeText(route);
    }

    /** What the alliance partner must do for this route, or "" if the route does not need the partner. */
    public String partnerNote() {
        return new PartnerNotes(route, analysis).full();
    }

    /** {@link #partnerNote} in fewer words, for the note box of a route page. */
    public String partnerNoteShort() {
        return new PartnerNotes(route, analysis).brief();
    }

    /** Step words without the notes only our drive team needs, e.g. for a partner's page. */
    public static String withoutDriveTeamNotes(String text) {
        return text.replace("; " + NO_SHOT_SKIP + ")", ")").replace(" (" + NO_SHOT_SKIP + ")", "");
    }

    /** The hold time (s) of an "If early, hold until 11 s" step, NaN for any other step. */
    public static double ifEarlyHoldSec(String text) {
        if (!text.startsWith(StepWords.IF_EARLY) || !text.endsWith(" s")) {
            return Double.NaN;
        }
        return Double.parseDouble(text.substring(StepWords.IF_EARLY.length(), text.length() - 2));
    }

    /** Seconds with one decimal always ("20.0"), for the times a partner is told. */
    static String sec1(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    static String sec(double v) {
        String s = String.format(Locale.ROOT, "%.1f", v);
        return s.endsWith(".0") ? s.substring(0, s.length() - 2) : s;
    }

    static String lowerFirst(String s) {
        if (s.isEmpty() || s.length() > 1 && Character.isUpperCase(s.charAt(1))) {
            return s;      // "NOT LEGAL", "UP": keep capitals
        }
        return Character.toLowerCase(s.charAt(0)) + s.substring(1);
    }
}
