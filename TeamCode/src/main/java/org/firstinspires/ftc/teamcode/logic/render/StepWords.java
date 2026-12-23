package org.firstinspires.ftc.teamcode.logic.render;

import java.util.Locale;
import java.util.regex.Matcher;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/** The words of one numbered step (not step 1, see {@link StartWords}). */
final class StepWords {
    /** Start of the words of a hold that is already over in the plan. */
    static final String IF_EARLY = "If early, hold until ";

    /** RED-only words and code words of route labels, as short words that fit both pictures. Other labels keep their own words. */
    private static final String[][] PLAIN_DRIVE = {
            {"up the left corridor", "Drive the side corridor"},
            {"up the corridor", "Drive the side corridor"},
            {"corridor", "Drive the side corridor"},
            {"up the wall", "Drive along our wall"},
            {"up past the zone", "Drive past LOADING ZONE"},
            {"up, wide of the POLLEN", "Drive around the POLLEN"},
            {"below the FLOWER", "Drive past FLOWER (HIVE side)"},
            {"past the FLOWER", "Drive past FLOWER"},
            {"to the rear shot", "Drive to 2nd shot spot"},
            {"up the corridor to the rear shot", "Side corridor to 2nd shot spot"},
            {"down the corridor", "Drive the side corridor"},
            {"down the corridor to the GARDEN", "Corridor to GARDEN"},
            {"down the corridor, no tip", "Side corridor"},
            {"to the corridor, no tip", "To the corridor"},
            {"line up for the GARDEN sweep", "Line up for GARDEN SWEEP"},
            {"down the side corridor", "Drive the side corridor"},
            {"back up the corridor", "Corridor back to shot spot"},
            {"to the rear FLOWER", "Drive to 2nd FLOWER"},
            {"above the spill", "Drive clear of fallen POLLEN"},
            {"up to the wall", "Drive to shot spot"},
            {"back to the shot", "Back to shot spot"},
            {"to the shooting pose", "Drive to shot"},
            {"to the shot", "Drive to shot"},
            {"to the anchor shot", "To anchor spot"},
            {"step to the shooting pose", "Step to shot"},
            {"step toward the cell", "Short step, back facing cell"},
            {"to the zone", "Drive to LOADING ZONE"},
            {"to zone", "Drive to LOADING ZONE"},
            {"into the zone", "Drive into LOADING ZONE"},
            {"slide into the zone", "Slide into zone"},
            {"past Coastside", "Drive past COASTSIDE robot"},
            {"under the HIVE", "Drive under the HIVE"},
            {"slide left", "Slide left (robot's left)"},
            {"off the wall", "Drive off wall"},
            {"away from the wall", "Drive off wall"},
            {"to the FLOWER", "Drive to FLOWER"},
            {"in front of the FLOWER", "Drive to FLOWER"},
            {"line up in front of the GARDEN", "Line up at GARDEN"},
            {"up the side", "Drive up our side of HIVE"},
            {"down the side", "Down the side"},
            {"across and down the side", "Cross past TEAM M, down the side"},
            {"across, down the side and into the zone", "Cross past TEAM M, slow into zone"},
            {"above the HIVE", "Drive above HIVE"},
            {"out of the corner", "Out of the corner"},
    };

    private final AutoRoute route;
    private final RouteAnalysis analysis;
    /** One list for both pictures: tiles are named in RED words with the BLUE tile. */
    private final boolean both;

    StepWords(RouteAnalysis analysis, boolean both) {
        this.route = analysis.route();
        this.analysis = analysis;
        this.both = both;
    }
    /** The words of a step, with its no-tip mark: "(only if no tip)" or "(skip if no tip)". */
    String words(RouteAnalysis.StepInfo info) {
        String text = plainWords(info);
        if (route.giveUpOnly(info.index)) {
            return text + " (" + RouteStepList.NO_TIP_ONLY + ")";
        }
        // a pick-up has its own mark (intakeWords); here the drive to it
        return route.skippedOnGiveUp(info.index) && info.step.kind() == StepKind.DRIVE ? text + " (" + RouteStepList.NO_SHOT_SKIP + ")" : text;
    }

    private String plainWords(RouteAnalysis.StepInfo info) {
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
                // short: one line in the booklet column (the partner note says whose tip)
                return "Wait for tip (until " + RouteStepList.sec1(((Step.WaitForTip) step).giveUpSec()) + " s)";
            case WAIT: {
                Step.Wait wait = (Step.Wait) step;
                if (!wait.isUntil()) {
                    return "Wait " + RouteStepList.sec(wait.seconds()) + " s";
                }
                // a hold that is already over in the plan only matters when the robot gets here early (after skipping its shot)
                return wait.untilSec() <= info.startSec + 0.05 ? IF_EARLY + RouteStepList.sec(wait.untilSec()) + " s"
                        : "Hold until " + RouteStepList.sec(wait.untilSec()) + " s";
            }
            case PARK:
                return (analysis.park() ? "Park" : "Stop (outside LOADING ZONE)")
                        + (info.pollenAfter > 0 ? ", holding " + info.pollenAfter + " POLLEN" : "");
            default:
                return step.describe();
        }
    }

    /** A short fragment for a drive: "Drive the side corridor", "Cross to B5 (BLUE: E2), past TEAM M". */
    private String driveWords(RouteAnalysis.StepInfo info, Step.Drive drive) {
        String label = drive.label().trim();
        for (String[] p : PLAIN_DRIVE) {
            if (p[0].equals(label)) {
                return listedWords(info, label, p[1]);
            }
        }
        if (label.equals("along the wall")) {
            // the drawn leg is the planned straight line: sideways, and a little off the wall at the same time
            double dx = Math.abs(info.to.x - info.from.x);
            double dy = Math.abs(info.to.y - info.from.y);
            boolean endWall = info.from.y < 24.0 || info.from.y > new FieldModel().size() - 24.0;
            return endWall == (dx > dy) ? "Slide to " + tileText(info.to.x, info.to.y) + ", off wall"
                    : "Along wall to " + tileText(info.to.x, info.to.y);
        }
        if (label.equals("top of the lane")) {
            return "To shot spot in " + tileText(info.to.x, info.to.y);
        }
        if (label.equals("across")) {
            // across on our half: say which way (never "across the field": the other half is not ours in AUTO)
            double size = new FieldModel().size();
            boolean red = route.alliance() == Alliance.RED;
            double fromWall = red ? info.from.x : size - info.from.x;
            double toWall = red ? info.to.x : size - info.to.x;
            String to = tileText(info.to.x, info.to.y);
            if (route.id().equals(PartnerTeamRoutes.M2)) {
                return "Cross to " + to + ", past TEAM M";
            }
            return (toWall < fromWall ? "Toward our wall to " : "Toward center line to ") + to;
        }
        String text;
        if (label.isEmpty()) {
            text = "Drive to next spot";
        } else if (startsWithVerb(label)) {
            text = upperFirst(label);
        } else {
            text = "Drive " + label;
        }
        if (drive.allowsUnderHive() && !label.toUpperCase(Locale.ROOT).contains("HIVE")) {
            text += " (under HIVE)";
        }
        // "the corner" alone does not say which one: name its tile
        if (text.contains("the corner")) {
            text = text.replaceFirst("the corner", "corner " + Matcher.quoteReplacement(tileText(info.to.x, info.to.y)));
        }
        return text;
    }

    /** The words of a label of {@link #PLAIN_DRIVE}. */
    private String listedWords(RouteAnalysis.StepInfo info, String label, String text) {
        // a leg to the shot spot that also turns the robot (a side shot): say so, the picture shows the turned robot
        double turn = Math.abs(Math.toDegrees(Angles.normalize(info.to.heading - info.from.heading)));
        if (label.equals("to the shooting pose") && turn > 5.0) {
            return text + ", turning to aim";
        }
        // to a SIDE FLOWER: the same name as its collect step and the menu name
        if (text.equals("Drive to FLOWER") && info.index + 1 < analysis.steps().size()
                && analysis.steps().get(info.index + 1).step instanceof Step.Intake) {
            Step.Intake next = (Step.Intake) analysis.steps().get(info.index + 1).step;
            if (next.source() == IntakeSource.FLOWER) {
                return "Drive to " + RouteMenuNames.flowerWord(next.target());
            }
        }
        return text;
    }

    /** How the last step ends: "stop", and what the robot still holds for TeleOp. */
    private static String lastDriveEnd(RouteAnalysis.StepInfo info) {
        return info.pollenAfter > 0 ? ", hold " + info.pollenAfter + " POLLEN" : ", stop";
    }

    private static boolean startsWithVerb(String label) {
        for (String verb : new String[] {"line up", "hide", "slide", "step", "turn", "back up", "drive", "move", "go ", "into "}) {
            if (label.startsWith(verb)) {
                return true;
            }
        }
        return false;
    }

    /** A tile: in RED words with the BLUE tile on the list for both pictures, else this picture's tile. */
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

    private String intakeWords(RouteAnalysis.StepInfo info, Step.Intake in) {
        boolean skip = skippedIfNoShot(info);
        if (in.source() == IntakeSource.FLOWER) {
            // "SIDE FLOWER" as in the menu name; the shovel is explained on the key page
            String flower = "Collect " + RouteMenuNames.flowerWord(in.target());
            return skip ? flower + " (" + RouteStepList.NO_SHOT_SKIP + ")" : flower;
        }
        if (in.source() == IntakeSource.GARDEN) {
            // the wiggle: at the wall it backs up and drives in again, no stop (Auto.GARDEN_WIGGLE_COUNT, GARDEN_WIGGLE_BACK_IN; key page)
            int wiggles = info.straightPickup != null ? info.straightPickup.wiggles : 0;
            String wiggle = wiggles <= 0 ? "" : wiggles == 1 ? "wiggle" : "wiggle x" + wiggles;
            // both marks: "POLLEN" and "at" left out, and "Get" (not "Take") since the 58 in/s cruise (12.1-17.5 s), so it stays
            // one line in the booklet column
            String what = skip ? "Get GARDEN " + in.expectedCount() : "Take " + in.expectedCount() + " POLLEN at GARDEN";
            String marks = wiggle.isEmpty() ? (skip ? RouteStepList.NO_SHOT_SKIP : "") : skip ? wiggle + "; " + RouteStepList.NO_SHOT_SKIP : wiggle;
            return marks.isEmpty() ? what : what + " (" + marks + ")";
        }
        return "Pick up " + in.expectedCount() + " POLLEN from floor";
    }

    private String shootWords(RouteAnalysis.StepInfo info, Step.Shoot shoot) {
        String shot = "Shoot " + shoot.count();
        Pose2 moved = plannerShotPose(analysis, info);
        if (moved != null) {
            // the route's spot is too close to an end of the shot table: the planner picks another one (on our half in AUTO)
            double dx = moved.x - info.shootPose.x;
            double dy = moved.y - info.shootPose.y;
            boolean red = route.alliance() == Alliance.RED;
            String way = Math.abs(dx) >= Math.abs(dy) ? ((dx < 0) == red ? "toward our wall" : "toward center line")
                    : "to " + tileText(moved.x, moved.y);
            return "Step " + Math.round(Math.hypot(dx, dy)) + " in. " + way + ", " + RouteStepList.lowerFirst(shot);
        }
        if (stepsFirst(info)) {
            return "Small step, then " + RouteStepList.lowerFirst(shot);
        }
        if (route.id().equals(PartnerTeamRoutes.M2) && shoot.count() < GameRules.PRELOAD_POLLEN) {
            // M^2 shoots fewer on purpose: with TEAM M's next 4 the cell still holds too few to tip
            return shot + " (+ TEAM M's 4 = " + (shoot.count() + 4) + ", no tip)";
        }
        boolean cameUp = info.targetWasUp && info.upSideBefore != analysis.field().initialUpSide();
        if (info.tipped && route.giveUpOnly(info.index)) {
            return "Tip HIVE with " + shoot.count();     // short: its no-tip mark and "no tip:" time follow
        }
        if (info.tipped) {
            return shot + ", tips the HIVE (+" + GameRules.TIP_POINTS + " points)";
        }
        // a cell the tip turned UP is drawn as DOWN (how it starts) with "UP after tip" in it
        return shot + (cameUp ? " into new UP cell" : info.targetWasUp ? " into UP cell" : " at DOWN cell (no points)");
    }

    /** Where the robot steps to when the route's shot spot is outside the planner's range band (same planner as the AUTO run); null if it stays. */
    static Pose2 plannerShotPose(RouteAnalysis a, RouteAnalysis.StepInfo info) {
        if (info.step.kind() != StepKind.SHOOT || info.shootPose == null || info.shootPoseIsNominal || info.targetSide == null) {
            return null;
        }
        ScoringPlanner.Config cfg = ScoringPlanner.Config.fromConstants(ShotTable.fromConstants());
        cfg.area = a.field().ownHalf(AutoPlanning.Checker.SIDE_LINE_MARGIN_IN);
        ScoringPlanner planner = new ScoringPlanner(a.field().model(), cfg);
        CellSpec cell = a.field().cell(info.targetSide);
        if (planner.inBand(planner.standAt(info.shootPose, cell, info.shootPose).rangeIn)) {
            return null;
        }
        ScoringPlanner.Solution sol = planner.solve(info.shootPose, cell);
        return sol.ok() && sol.pose.distanceTo(info.shootPose) >= 1.0 ? sol.pose : null;
    }

    /** True if the give-up plan (still full) skips this FLOWER collect, or takes nothing at this GARDEN. */
    private boolean skippedIfNoShot(RouteAnalysis.StepInfo info) {
        RouteAnalysis g = analysis.giveUpPlan();
        if (g == null || g.steps().size() != analysis.steps().size()) {
            return false;
        }
        RouteAnalysis.StepInfo n = g.steps().get(info.index);
        boolean takesNone = info.step.kind() == StepKind.INTAKE && info.pollenAfter > info.pollenBefore && n.pollenAfter <= n.pollenBefore;
        return n.skipped || takesNone;
    }

    /** True if the shot spot is outside the planner's range band (shot table less RANGE_MARGIN_IN), so the robot steps first. */
    private boolean stepsFirst(RouteAnalysis.StepInfo info) {
        if (info.shootPose == null || info.shootPoseIsNominal || info.targetSide == null) {
            return false;
        }
        ShotTable table = ShotTable.fromConstants();
        double margin = BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
        double range = RouteShotGeometry.standoff(info.shootPose, analysis.field().cell(info.targetSide));
        return range < table.minRange() + margin - 1e-6 || range > table.maxRange() - margin + 1e-6;
    }

    private static String upperFirst(String s) {
        return s.isEmpty() ? s : Character.toUpperCase(s.charAt(0)) + s.substring(1);
    }
}
