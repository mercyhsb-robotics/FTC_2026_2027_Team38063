package org.firstinspires.ftc.teamcode.config;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.AutoShoot;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings.Park;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings.Positioning;
import org.firstinspires.ftc.teamcode.config.AutoPlanning.Checker;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Driving;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Gate;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.IntakePower;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Robot;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shooter;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.HiveSolid;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.StartRules;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/**
 * Checks the config/ settings at INIT, so a value that cannot work never drives the robot. LiveRanges holds the one-setting rules,
 * ShovelCheck the shovel's, this file the other rules between settings. The fixed constants' own ranges are in FixedSettingsTest.
 */
public final class ConstantsCheck {

    /** The result of a check. */
    public static final class Report {
        /** Problems that make the robot unsafe or unable to run; INIT stops if there is any. */
        public final List<String> errors = new ArrayList<String>();
        /** Suspicious-but-legal values; shown to the team, does not stop the robot. */
        public final List<String> warnings = new ArrayList<String>();
        /** Names ("Group.NAME") of constants still marked ADD, i.e. waiting for a real measurement. */
        public final List<String> placeholders = new ArrayList<String>();

        /** True if there are no errors (warnings and placeholders do not count). */
        public boolean ok() {
            return errors.isEmpty();
        }
    }

    private ConstantsCheck() {
    }

    /** Auto Route Picker (at INIT and again at PLAY). A setting only the TeleOps use is a warning here: it never stops an auto. */
    public static Report run() {
        return runAll(false);
    }

    /** BioBuzzRobot: the TeleOp settings are errors, the auto-only ones warnings. */
    public static Report runBioBuzz() {
        return runAll(true);
    }

    /** Manual TeleOp: only what it uses. A rule between two settings is a warning: it still starts and clamps or ignores the bad value. */
    public static Report runManual() {
        Report r = new Report();
        LiveRanges.checkManual(r);
        checkJamPowers(r, Shooter.FEEDER_REVERSE_POWER, Shooter.FLYWHEEL_UNJAM_POWER, Controls.UNJAM_MAX_POWER);
        checkManualSettings(r, false);
        ShovelCheck.checkServoTravel(r, false);
        return r;
    }

    private static Report runAll(boolean forTeleOp) {
        Report r = new Report();
        Report autoOnly = new Report();
        Report teleOp = new Report();
        r.placeholders.addAll(Arrays.asList(BioBuzzConstants.PLACEHOLDERS));
        LiveRanges.check(r, autoOnly, teleOp);
        checkShooting(r, autoOnly);
        ShovelCheck.checkServoTravel(r, true);
        ShovelCheck.checkCollect(r);
        checkRobotEdges(r, Robot.FRONT_EXTENT_IN, Robot.REAR_EXTENT_IN, Robot.LEFT_EXTENT_IN, Robot.RIGHT_EXTENT_IN,
                Robot.LENGTH_IN, Robot.WIDTH_IN, Robot.FRAME_FRONT_IN, Robot.WEDGE_INNER_SIDE_IN, Robot.WEDGE_OUTER_SIDE_IN,
                Shovel.extendedReachIn(), Shovel.swingReachIn(), Robot.LAUNCH_POINT_FORWARD_IN, Robot.LAUNCH_POINT_LEFT_IN);
        if (Robot.LENGTH_IN > 18.0 || Robot.WIDTH_IN > 18.0 || Robot.HEIGHT_IN > 18.0) {
            r.warnings.add("The robot is larger than the 18 in start cube (rule R102).");
        }
        if (Robot.LAUNCH_POINT_FORWARD_IN >= 0) {
            r.warnings.add("Robot.LAUNCH_POINT_FORWARD_IN is not negative, but the shooter fires out the BACK.");
        }
        checkAimAfterPreSpin(autoOnly, Auto.AIM_AFTER_PRESPIN_SEC, Auto.AIM_SPINUP_SEC);
        checkHiveSolid(r, Checker.HIVE_SOLID_HEIGHT_IN, Math.max(Robot.HEIGHT_IN, BioBuzzConstants.Vision.CAMERA_HEIGHT_IN),
                FieldGeometry.HIVE_LOWEST_CELL_POINT_IN, Checker.HIVE_LANE_MARGIN_IN, Robot.FRAME_FRONT_IN + Robot.REAR_EXTENT_IN);
        checkTeleOpSettings(teleOp);
        (forTeleOp ? r.errors : r.warnings).addAll(teleOp.errors);
        (forTeleOp ? r.warnings : r.errors).addAll(autoOnly.errors);
        r.warnings.addAll(teleOp.warnings);
        r.warnings.addAll(autoOnly.warnings);
        return r;
    }

    /** The shot table, the shot counter and the gate. */
    private static void checkShooting(Report r, Report autoOnly) {
        try {
            ShotTable table = ShotTable.fromConstants();     // a bad row throws
            double lo = table.minRange() + Shooter.RANGE_MARGIN_IN;
            double hi = table.maxRange() - Shooter.RANGE_MARGIN_IN;
            if (hi <= lo) {
                r.errors.add("Shooter.RANGE_MARGIN_IN is too large for the shot table: no range is left to shoot from.");
            }
            if (AutoShoot.PREFERRED_RANGE_IN < lo || AutoShoot.PREFERRED_RANGE_IN > hi) {
                r.warnings.add("AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN (" + AutoShoot.PREFERRED_RANGE_IN + ") is outside the usable shot range ["
                        + lo + ", " + hi + "].");
            }
            checkStandoffBand(autoOnly, Checker.SHOOT_STANDOFF_MIN_IN, Checker.SHOOT_STANDOFF_MAX_IN, table.minRange(), table.maxRange());
            checkNominalStandoff(autoOnly, Checker.SHOOT_STANDOFF_NOMINAL_IN, Checker.SHOOT_STANDOFF_MIN_IN, Checker.SHOOT_STANDOFF_MAX_IN,
                    Shooter.RANGE_MARGIN_IN);
        } catch (IllegalArgumentException e) {
            r.errors.add("Shooter.SHOT_TABLE: " + e.getMessage());
        }
        if (Shooter.SHOT_DIP_FRAC >= Shooter.AT_SPEED_BELOW_FRAC) {
            r.warnings.add("Shooter.SHOT_DIP_FRAC is not smaller than AT_SPEED_BELOW_FRAC: the speed window will close"
                    + " before a dip is counted, so shots may be missed by the counter.");
        }
        if (Shooter.VOLLEY_MAX_SEC < Shooter.FEED_SECONDS_PER_SHOT * GameRules.POLLEN_CAPACITY) {
            r.warnings.add("Shooter.VOLLEY_MAX_SEC is shorter than FEED_SECONDS_PER_SHOT x GameRules.POLLEN_CAPACITY: a full"
                    + " volley may be cut short.");
        }
        checkHopperEmptyTime(r, Shooter.EMPTY_AFTER_LAST_SHOT_SEC, Auto.TIME_PER_SHOT_SEC);
        checkJamPowers(r, Shooter.FEEDER_REVERSE_POWER, Shooter.FLYWHEEL_UNJAM_POWER, Controls.UNJAM_MAX_POWER);
        checkGateStill(r, Gate.STILL_SPEED_IN_PER_SEC, Gate.STILL_TURN_DEG_PER_SEC, AutoShoot.SHOT_MAX_SPEED_IN_S, AutoShoot.SHOT_MAX_OMEGA_DEG_S);
        if (AutoShoot.ALIGN_TIMEOUT_SEC <= AutoShoot.ALIGN_SETTLE_SEC) {
            r.errors.add("AutoAimSettings.AutoShoot.ALIGN_TIMEOUT_SEC must be longer than ALIGN_SETTLE_SEC.");
        }
    }

    /** Settings only the TeleOps use: buttons, park assist, Manual controls and the default start. */
    private static void checkTeleOpSettings(Report r) {
        if (Controls.UNJAM_INDEXER_BUTTON == Controls.UNJAM_SHOOTER_BUTTON) {
            r.errors.add("Controls.UNJAM_INDEXER_BUTTON and UNJAM_SHOOTER_BUTTON are the same button.");
        }
        List<Button> driving = Arrays.asList(Controls.SHOOT_BUTTON, Controls.HAND_SHOOT_BUTTON, Controls.MANUAL_SHOOT_BUTTON,
                Controls.FLOWER_BUTTON, Controls.DRIVE_MODE_BUTTON, Controls.HEADING_RESET_BUTTON);
        for (Button unjam : new Button[]{Controls.UNJAM_INDEXER_BUTTON, Controls.UNJAM_SHOOTER_BUTTON}) {
            if (driving.contains(unjam)) {
                r.errors.add("A jam-clearing button (" + unjam + ") is also used for shooting, the FLOWER assist, the drive-mode switch or the heading zero.");
            }
        }
        if (driving.contains(Controls.REVERSE_INTAKE_BUTTON)) {
            r.errors.add("An intake reverse button (" + Controls.REVERSE_INTAKE_BUTTON + ") is also used for auto-shooting, the drive-mode switch or the heading zero.");
        }
        // Buttons clash only if both are read at the same time: after PLAY, or at INIT (SHOOT also steps the start choice there).
        checkDifferent(r, Controls.SHOOT_BUTTON, Controls.FLOWER_BUTTON, Controls.HAND_SHOOT_BUTTON, Controls.DRIVE_MODE_BUTTON,
                Controls.HEADING_RESET_BUTTON, Controls.INTAKE_BUTTON, Controls.SLOW_MODE_BUTTON);
        checkDifferent(r, Controls.SHOOT_BUTTON, Controls.ALLIANCE_RED_BUTTON, Controls.ALLIANCE_BLUE_BUTTON);
        checkParkButton(r, Controls.PARK_BUTTON);
        if (driving.contains(Controls.HIVE_FLIP_BUTTON) || Arrays.asList(Controls.UNJAM_INDEXER_BUTTON, Controls.UNJAM_SHOOTER_BUTTON,
                Controls.INTAKE_BUTTON, Controls.REVERSE_INTAKE_BUTTON, Controls.SLOW_MODE_BUTTON).contains(Controls.HIVE_FLIP_BUTTON)) {
            r.errors.add("Controls.HIVE_FLIP_BUTTON (" + Controls.HIVE_FLIP_BUTTON + ") is also used for something else in TeleOp.");
        }
        checkManualSettings(r, true);
        checkParkOverlap(r, Park.MIN_OVERLAP_IN, Checker.PARK_MIN_OVERLAP_IN, Park.ARRIVE_IN,
                FieldGeometry.RED_LOADING_ZONE_X_MAX_IN - FieldGeometry.RED_LOADING_ZONE_X_MIN_IN, AutoShoot.WALL_CLEARANCE_IN);
        try {
            checkLegalStart(r, new FieldModel(), "AutoAimSettings.Positioning.DEFAULT_START_*", Pose2.ofDegrees(Positioning.DEFAULT_START_X_IN,
                    Positioning.DEFAULT_START_Y_IN, Positioning.DEFAULT_START_HEADING_DEG));
        } catch (RuntimeException e) {
            r.errors.add("Field geometry is invalid, so AutoAimSettings.Positioning.DEFAULT_START_* cannot be checked: " + e.getMessage());
        }
    }

    private static void checkDifferent(Report r, Button... buttons) {
        for (int i = 0; i < buttons.length; i++) {
            for (int j = i + 1; j < buttons.length; j++) {
                if (buttons[i] == buttons[j]) {
                    r.errors.add("Controls assigns the button " + buttons[i] + " to two functions.");
                }
            }
        }
    }

    /** The park button must not be any other TeleOp button. */
    static void checkParkButton(Report r, Button park) {
        Button[] others = {Controls.SHOOT_BUTTON, Controls.FLOWER_BUTTON, Controls.HAND_SHOOT_BUTTON, Controls.DRIVE_MODE_BUTTON,
                Controls.HEADING_RESET_BUTTON, Controls.ALLIANCE_RED_BUTTON, Controls.ALLIANCE_BLUE_BUTTON, Controls.UNJAM_INDEXER_BUTTON,
                Controls.UNJAM_SHOOTER_BUTTON, Controls.INTAKE_BUTTON, Controls.REVERSE_INTAKE_BUTTON,
                Controls.HIVE_FLIP_BUTTON};
        String[] names = {"SHOOT", "FLOWER", "HAND_SHOOT", "DRIVE_MODE", "HEADING_RESET", "ALLIANCE_RED", "ALLIANCE_BLUE", "UNJAM_INDEXER",
                "UNJAM_SHOOTER", "INTAKE", "REVERSE_INTAKE", "HIVE_FLIP"};
        for (int i = 0; i < others.length; i++) {
            if (park == others[i]) {
                r.errors.add("Controls.PARK_BUTTON (" + park + ") is also used by Controls." + names[i] + "_BUTTON: pick a button nothing else uses, or the robot would"
                        + " park and do that job at the same time.");
            }
        }
    }

    /** Manual-control settings; BioBuzzRobot uses the same mechanisms. */
    private static void checkManualSettings(Report r, boolean crossFieldIsError) {
        checkManualControls(r, crossFieldIsError, Driving.SLOW_MODE_SCALE, Shooter.MANUAL_SPEED_STEP_TPS, Shooter.MANUAL_SPEED_MIN_TPS,
                Shooter.MANUAL_SPEED_MAX_TPS, Shooter.MANUAL_TARGET_TPS,
                new Button[]{Controls.SLOW_MODE_BUTTON, Controls.SPEED_UP_BUTTON,
                        Controls.SPEED_DOWN_BUTTON, Controls.SPEED_RESET_BUTTON,
                        Controls.UNJAM_INDEXER_BUTTON, Controls.UNJAM_SHOOTER_BUTTON,
                        Controls.REVERSE_INTAKE_BUTTON, Controls.SHOVEL_BUTTON,
                        Controls.DRIVE_MODE_BUTTON, Controls.HEADING_RESET_BUTTON, Controls.MANUAL_SHOOT_BUTTON},
                new String[]{"Controls.SLOW_MODE_BUTTON", "Controls.SPEED_UP_BUTTON", "Controls.SPEED_DOWN_BUTTON", "Controls.SPEED_RESET_BUTTON",
                        "Controls.UNJAM_INDEXER_BUTTON", "Controls.UNJAM_SHOOTER_BUTTON", "Controls.REVERSE_INTAKE_BUTTON",
                        "Controls.SHOVEL_BUTTON", "Controls.DRIVE_MODE_BUTTON", "Controls.HEADING_RESET_BUTTON", "Controls.MANUAL_SHOOT_BUTTON"});
        checkHeadingReset(r, Driving.HEADING_RESET_HOLD_SEC);
        checkImuLostAfter(r, Driving.IMU_LOST_AFTER_FAILED_READS);
        checkImuBack(r, Driving.IMU_BACK_AFTER_GOOD_READS, Driving.IMU_BACK_MAX_JUMP_DEG);
        checkHubOrientation(r, HardwareNames.HUB_LOGO_FACING, HardwareNames.HUB_USB_FACING);
        checkReversePowers(r, IntakePower.ROLLER_REVERSE_POWER);
        checkTriggerThreshold(r, Driving.TRIGGER_THRESHOLD);
        checkFeedGate(r, Shooter.MANUAL_MIN_TPS, Shooter.MANUAL_TARGET_TPS, crossFieldIsError);
    }

    /** The "hopper empty" wait must be longer than the time between two POLLEN, or a volley can end after 1 or 2 shots. */
    static void checkHopperEmptyTime(Report r, double emptyAfterSec, double secondsPerShot) {
        if (emptyAfterSec <= secondsPerShot) {
            r.warnings.add("Shooter.EMPTY_AFTER_LAST_SHOT_SEC (" + emptyAfterSec + " s) is not longer than Auto.TIME_PER_SHOT_SEC (" + secondsPerShot
                    + " s): the next POLLEN may not be seen in time, so a volley can end after only 1 or 2 shots.");
        }
    }

    /** The gate may open only while the robot is slow enough to shoot: its still limits are at most the feeder's own. */
    static void checkGateStill(Report r, double stillSpeedInPerSec, double stillTurnDegPerSec, double shotMaxSpeedInPerSec, double shotMaxTurnDegPerSec) {
        if (stillSpeedInPerSec > shotMaxSpeedInPerSec) {
            r.errors.add("Gate.STILL_SPEED_IN_PER_SEC (" + stillSpeedInPerSec + " in/s) is above AutoShoot.SHOT_MAX_SPEED_IN_S ("
                    + shotMaxSpeedInPerSec + " in/s): the gate could open while the robot moves too fast to shoot.");
        }
        if (stillTurnDegPerSec > shotMaxTurnDegPerSec) {
            r.errors.add("Gate.STILL_TURN_DEG_PER_SEC (" + stillTurnDegPerSec + " deg/s) is above AutoShoot.SHOT_MAX_OMEGA_DEG_S ("
                    + shotMaxTurnDegPerSec + " deg/s): the gate could open while the robot turns too fast to shoot.");
        }
    }

    /** Longer than a spin-up only warns: the plan then uses AIM_SPINUP_SEC. */
    static void checkAimAfterPreSpin(Report r, double aimAfterPreSpinSec, double aimSpinUpSec) {
        if (aimAfterPreSpinSec > aimSpinUpSec) {
            r.warnings.add("Auto.AIM_AFTER_PRESPIN_SEC (" + aimAfterPreSpinSec + " s) is longer than Auto.AIM_SPINUP_SEC (" + aimSpinUpSec
                    + " s): a flywheel that already spins cannot make a volley slower, so the route plan uses " + aimSpinUpSec + " s.");
        }
    }

    /** WARN if the route checker's standoff band (in) reaches past the shot table's ranges (in). */
    static void checkStandoffBand(Report r, double bandMin, double bandMax, double tableMin, double tableMax) {
        if (bandMin < tableMin || bandMax > tableMax) {
            r.warnings.add("AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN and SHOOT_STANDOFF_MAX_IN (" + bandMin + " to " + bandMax
                    + " in) reach past Shooter.SHOT_TABLE (" + tableMin + " to " + tableMax + " in): a route may shoot from a range with no measured speed.");
        }
    }

    /** WARN if a SHOOT without its own pose would be drawn (in) where the robot never shoots: outside the band less {@code margin}. */
    static void checkNominalStandoff(Report r, double nominal, double bandMin, double bandMax, double margin) {
        if (nominal < bandMin + margin || nominal > bandMax - margin) {
            r.warnings.add("AutoPlanning.Checker.SHOOT_STANDOFF_NOMINAL_IN (" + nominal + " in) is outside the robot's range band ("
                    + (bandMin + margin) + " to " + (bandMax - margin) + " in): a SHOOT without its own pose is drawn where the robot never shoots.");
        }
    }

    /** Right-trigger feed gate (ticks/s): at or above the target speed the feeder never runs. */
    static void checkFeedGate(Report r, double minTps, double targetTps, boolean asError) {
        if (!(minTps > 0.0 && minTps < targetTps)) {
            String problem = "Shooter.MANUAL_MIN_TPS (" + minTps + ") must be above 0 and below Shooter.MANUAL_TARGET_TPS (" + targetTps
                    + "), or the right-trigger shot never feeds.";
            (asError ? r.errors : r.warnings).add(problem);
        }
    }

    /** The hub's logo face and USB edge are at right angles, so they must point along different lines on the robot. */
    static void checkHubOrientation(Report r, HubFacing logo, HubFacing usb) {
        if (logo == null || usb == null) {
            r.errors.add("HardwareNames.HUB_LOGO_FACING and HardwareNames.HUB_USB_FACING must both be set.");
        } else if (!HubFacing.atRightAngles(logo, usb)) {
            r.errors.add("HardwareNames.HUB_LOGO_FACING (" + logo + ") and HardwareNames.HUB_USB_FACING (" + usb
                    + ") point along the same line: the hub's logo face and its USB edge are at right angles, so pick two directions that are not opposites or equal.");
        }
    }

    /** Heading reset hold time (s): above 0, or a brush fires it. */
    public static void checkHeadingReset(Report r, double holdSec) {
        if (!(holdSec > 0.0 && holdSec <= 5.0)) {
            r.errors.add("Driving.HEADING_RESET_HOLD_SEC (" + holdSec + ") must be above 0 and at most 5 seconds.");
        }
    }

    /** Failed IMU reads in a row before IMU LOST; 200 is 2 to 4 s of a frozen heading. */
    public static void checkImuLostAfter(Report r, int reads) {
        if (reads < 1 || reads > 200) {
            r.errors.add("Driving.IMU_LOST_AFTER_FAILED_READS (" + reads + ") must be 1 to 200 reads.");
        }
    }

    /** End of IMU LOST: good reads in a row, and the heading jump limit (deg). */
    public static void checkImuBack(Report r, int goodReads, double maxJumpDeg) {
        if (goodReads < 1 || goodReads > 200) {
            r.errors.add("Driving.IMU_BACK_AFTER_GOOD_READS (" + goodReads + ") must be 1 to 200 reads.");
        }
        if (!(maxJumpDeg > 0.0 && maxJumpDeg <= 180.0)) {
            r.errors.add("Driving.IMU_BACK_MAX_JUMP_DEG (" + maxJumpDeg + ") must be above 0 and at most 180 degrees.");
        }
    }

    /** Jam-clearing reverse powers: above 0 and at most {@code max} (a fast reverse can hurt the mechanism). */
    public static void checkJamPowers(Report r, double feederReverse, double flywheelUnjam, double max) {
        if (feederReverse <= 0.0 || feederReverse > max) {
            r.errors.add("Shooter.FEEDER_REVERSE_POWER must be above 0 and at most " + max
                    + ": the jam-clearing reverse is meant to be slow.");
        }
        if (flywheelUnjam <= 0.0 || flywheelUnjam > max) {
            r.errors.add("Shooter.FLYWHEEL_UNJAM_POWER must be above 0 and at most " + max
                    + ": the jam-clearing reverse is meant to be slow.");
        }
    }

    /** Trigger threshold: above 0 (a resting trigger reads a little above zero) and below 1 (1 never counts). */
    public static void checkTriggerThreshold(Report r, double threshold) {
        if (!(threshold > 0.0 && threshold < 1.0)) {
            r.errors.add("Driving.TRIGGER_THRESHOLD (" + threshold + ") must be above 0 and below 1: it is how far a trigger must be pulled to count as pressed.");
        }
    }

    /** Reverse power of the intake roller: above 0 and at most 1. */
    public static void checkReversePowers(Report r, double intakePower) {
        if (!(intakePower > 0.0 && intakePower <= 1.0)) {
            r.errors.add("IntakePower.ROLLER_REVERSE_POWER (" + intakePower + ") must be above 0 and at most 1.");
        }
    }

    /** Slow mode, the D-pad speed range (ticks/s) and its step, and no two jobs on one button; {@code names[i]} names {@code buttons[i]}. */
    public static void checkManualControls(Report r, boolean crossFieldIsError, double slowScale, double stepTps, double minTps, double maxTps,
                                           double normalTps, Button[] buttons, String[] names) {
        // One-setting rules: Kinetic's ranges are the same, so these never come from a Kinetic edit.
        if (!(slowScale >= 0.1 && slowScale <= 1.0)) {
            r.errors.add("Driving.SLOW_MODE_SCALE (" + slowScale + ") must be between 0.1 and 1: it is the share of full speed that slow mode drives at.");
        }
        if (!(minTps > 0.0)) {
            r.errors.add("Shooter.MANUAL_SPEED_MIN_TPS (" + minTps + ") must be above 0.");
        }
        double top = BioBuzzConstants.Shooter.MANUAL_SPEED_TOP_TPS;
        if (!(maxTps > 0.0 && maxTps <= top)) {
            r.errors.add("Shooter.MANUAL_SPEED_MAX_TPS (" + maxTps + ") must be above 0 and at most " + top
                    + " (Shooter.MANUAL_SPEED_TOP_TPS; the flywheel motor tops out near 2800 ticks per second).");
        }
        if (!(stepTps > 0.0)) {
            r.errors.add("Shooter.MANUAL_SPEED_STEP_TPS (" + stepTps + ") must be above 0.");
        }
        // Rules between two settings: no Kinetic range can hold them. Manual TeleOp clamps or ignores the bad value.
        List<String> crossField = crossFieldIsError ? r.errors : r.warnings;
        if (!(minTps < maxTps)) {
            crossField.add("Shooter.MANUAL_SPEED_MIN_TPS (" + minTps + ") must be below Shooter.MANUAL_SPEED_MAX_TPS (" + maxTps
                    + "): Manual TeleOp ignores the D-pad speed buttons until it is.");
        } else {
            if (!(normalTps >= minTps && normalTps <= maxTps)) {
                r.warnings.add("Shooter.MANUAL_TARGET_TPS (" + normalTps + ") must be between Shooter.MANUAL_SPEED_MIN_TPS (" + minTps
                        + ") and Shooter.MANUAL_SPEED_MAX_TPS (" + maxTps + "): Manual TeleOp shoots at the nearest end instead.");
            }
            if (!(stepTps <= (maxTps - minTps) / 2.0)) {
                crossField.add("Shooter.MANUAL_SPEED_STEP_TPS (" + stepTps + ") must be at most half of the speed range ("
                        + minTps + " to " + maxTps + ").");
            }
        }
        for (int i = 0; i < buttons.length; i++) {
            for (int j = i + 1; j < buttons.length; j++) {
                if (buttons[i] == buttons[j]) {
                    crossField.add(names[i] + " and " + names[j] + " are both " + buttons[i] + ": two jobs on one button would fire together.");
                }
            }
        }
    }

    /** Park depth (in): deep enough to still count after stopping {@code arriveIn} short, and possible in the zone. */
    static void checkParkOverlap(Report r, double minOverlap, double safeOverlap, double arriveIn, double zoneDepth, double wallClearance) {
        if (minOverlap < safeOverlap + arriveIn) {
            r.errors.add("AutoAimSettings.Park.MIN_OVERLAP_IN (" + minOverlap + " in) must be at least AutoPlanning.Checker.PARK_MIN_OVERLAP_IN (" + safeOverlap + " in) plus AutoAimSettings.Park.ARRIVE_IN ("
                    + arriveIn + " in): the robot may stop that far short of its spot and must still count as parked.");
        }
        if (minOverlap > zoneDepth - wallClearance) {
            r.errors.add("AutoAimSettings.Park.MIN_OVERLAP_IN (" + minOverlap + " in) is more than the LOADING ZONE is deep (" + zoneDepth + " in) minus the wall clearance ("
                    + wallClearance + " in): the robot could never stand that deep in the zone, so the assist would never find a park spot.");
        }
    }

    /**
     * The HIVE solid must be at least as high as the robot and below the lowest cell. WARN if our half of the lane under the HIVE
     * is too narrow for {@code robotNarrowest} (in) plus the margins (G402: in AUTO the whole robot stays on our half).
     */
    static void checkHiveSolid(Report r, double solidHeight, double robotTallest, double lowestCell, double laneMargin, double robotNarrowest) {
        if (solidHeight < robotTallest) {
            r.errors.add("AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN (" + solidHeight
                    + " in) is lower than the tallest part of the robot (" + robotTallest + " in, the camera included): the legs of the HIVE would look shorter than the robot can reach them.");
        }
        if (solidHeight >= lowestCell) {
            r.errors.add("AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN (" + solidHeight + " in) reaches the lowest cell of the HIVE ("
                    + lowestCell + " in): the exact solid has no cells in it.");
            return;
        }
        // centered on 0: our half runs from the leg stub tip (lane[0] < 0) to the center line (0)
        double[] lane = HiveSolid.of(0.0, solidHeight).narrowestLane();
        double ownHalf = -lane[0];
        double room = ownHalf - laneMargin - AutoPlanning.Checker.SIDE_LINE_MARGIN_IN - robotNarrowest;
        if (room <= 0.0) {
            r.warnings.add("Our half of the lane under the HIVE (" + String.format(Locale.ROOT, "%.2f", ownHalf) + " in, leg stub to center line) is not wide enough for the robot ("
                    + robotNarrowest + " in across it at its best heading) with AutoPlanning.Checker.HIVE_LANE_MARGIN_IN (" + laneMargin + " in) at the leg and "
                    + "Checker.SIDE_LINE_MARGIN_IN (" + AutoPlanning.Checker.SIDE_LINE_MARGIN_IN + " in, G402) at the line: "
                    + String.format(Locale.ROOT, "%.2f", -room) + " in short, so no route may use allowUnderHive.");
        }
    }

    /**
     * HIVE cell numbers: the aim point follows from the tag row (tilted {@code tiltDeg}), and a DOWN cell is the UP cell turned
     * {@code tipDeg} about the pivot axle. "Out" is measured from the pivot plane. Used by the field CAD test.
     */
    public static void checkClusterGeometry(Report r, double tagRowOut, double tagRowZ, double originOut, double originZ, double downOut,
                                     double downZ, double pivotZ, double tipDeg, double tiltDeg, double rowBehindFront, double originAbove) {
        final double tolerance = 0.02;
        double tilt = Math.toRadians(tiltDeg);
        double expectedOriginOut = tagRowOut + rowBehindFront * Math.cos(tilt) - originAbove * Math.sin(tilt);
        double expectedOriginZ = tagRowZ + rowBehindFront * Math.sin(tilt) + originAbove * Math.cos(tilt);
        if (Math.abs(expectedOriginOut - originOut) > tolerance || Math.abs(expectedOriginZ - originZ) > tolerance) {
            r.errors.add("FieldGeometry.UP_CELL_ORIGIN_* (the aim point: " + originOut + " in out, " + originZ + " in up) does not follow from the tag row ("
                    + tagRowOut + " in out, " + tagRowZ + " in up): moving " + rowBehindFront + " in up the cell's " + tiltDeg + " degree axis and "
                    + originAbove + " in out of the sticker plane gives " + String.format(Locale.ROOT, "%.3f out, %.3f up", expectedOriginOut, expectedOriginZ) + ".");
        }
        // A tip turns the UP tag row by tipDeg about the pivot axle onto the DOWN row.
        double tip = Math.toRadians(tipDeg);
        double up = tagRowZ - pivotZ;
        double expectedDownOut = tagRowOut * Math.cos(tip) + up * Math.sin(tip);
        double expectedDownZ = pivotZ - tagRowOut * Math.sin(tip) + up * Math.cos(tip);
        if (Math.abs(expectedDownOut - downOut) > tolerance || Math.abs(expectedDownZ - downZ) > tolerance) {
            r.errors.add("FieldGeometry.DOWN_CELL_TAG_ROW_* (" + downOut + " in out, " + downZ + " in up) is not the UP tag row turned " + tipDeg
                    + " degrees about the pivot axle (" + pivotZ + " in up): that gives " + String.format(Locale.ROOT, "%.3f out, %.3f up", expectedDownOut, expectedDownZ) + ".");
        }
    }

    /** Robot edges from the center of rotation (in): they add up to the size, and the frame, wedges, shovel and ball exit fit them. */
    static void checkRobotEdges(Report r, double front, double rear, double left, double right, double length, double width,
                                double frameFront, double wedgeInner, double wedgeOuter, double shovelReach, double shovelSwing,
                                double lf, double ll) {
        final double sumTolerance = 0.01;
        if (front <= 0 || rear <= 0 || left <= 0 || right <= 0) {
            r.errors.add("Robot.FRONT_EXTENT_IN, REAR_EXTENT_IN, LEFT_EXTENT_IN and RIGHT_EXTENT_IN (how far each edge of the"
                    + " robot is from its center of rotation) must all be positive.");
            return;
        }
        if (Math.abs(front + rear - length) > sumTolerance) {
            r.errors.add("Robot.FRONT_EXTENT_IN (" + front + ") + REAR_EXTENT_IN (" + rear + ") = " + String.format(Locale.ROOT, "%.2f", front + rear)
                    + " in, but Robot.LENGTH_IN is " + length + " in: the distances from the center"
                    + " of rotation to the front and rear edges must add up to the robot's length. Re-measure the center of"
                    + " rotation, or fix the typo.");
        }
        if (Math.abs(left + right - width) > sumTolerance) {
            r.errors.add("Robot.LEFT_EXTENT_IN (" + left + ") + RIGHT_EXTENT_IN (" + right + ") = " + String.format(Locale.ROOT, "%.2f", left + right)
                    + " in, but Robot.WIDTH_IN is " + width + " in: the distances from the center"
                    + " of rotation to the left and right edges must add up to the robot's width. Re-measure the center of"
                    + " rotation, or fix the typo.");
        }
        // The corner wedges stick out past the frame: frame front < wedge tip (the front edge), and each wedge fits inside its side edge.
        if (frameFront <= 0 || frameFront >= front) {
            r.errors.add("Robot.FRAME_FRONT_IN (" + frameFront + ") must be more than 0 and less than FRONT_EXTENT_IN (" + front
                    + "): the frame front is behind the wedge tips, and the wedge tips are the robot's front edge.");
        }
        if (wedgeInner <= 0 || wedgeInner >= wedgeOuter || wedgeOuter > Math.min(left, right) + sumTolerance) {
            r.errors.add("Robot.WEDGE_INNER_SIDE_IN (" + wedgeInner + ") must be more than 0 and less than WEDGE_OUTER_SIDE_IN ("
                    + wedgeOuter + "), and the outer side at most the robot's side edge (" + Math.min(left, right) + " in).");
        }
        // The extended shovel reaches past the wedge tips (it scoops in front of the robot), and swinging reaches at least as far.
        if (shovelReach <= front || shovelSwing < shovelReach) {
            r.errors.add("Robot.SHOVEL_EXTENDED_REACH_IN (" + shovelReach + ") must be more than FRONT_EXTENT_IN (" + front
                    + "), and SHOVEL_SWING_REACH_IN (" + shovelSwing + ") at least SHOVEL_EXTENDED_REACH_IN.");
        }
        // The ball exit must lie on the robot. This also catches wrong units (mm typed as inches)
        // and a sign error (the shooter is at the back = NEGATIVE forward).
        double eps = 1e-9;
        if (lf < -rear - eps || lf > front + eps || ll > left + eps || ll < -right - eps) {
            r.warnings.add("Robot.LAUNCH_POINT_* (" + lf + " in forward, " + ll + " in left) is outside the robot's perimeter"
                    + " (" + (-rear) + " to " + front + " in forward, " + (-right) + " to " + left + " in left of the center of"
                    + " rotation).");
        }
    }

    /** A start pose (RED frame) must be a legal AUTO start (G304) for both alliances; {@code what} names it in the message. */
    static void checkLegalStart(Report r, FieldModel field, String what, Pose2 redStart) {
        Set<StartRules.Part> reported = EnumSet.noneOf(StartRules.Part.class);
        for (Alliance alliance : Alliance.values()) {
            AllianceField f = new AllianceField(field, alliance);
            for (StartRules.Finding finding : StartRules.check(f, alliance.fromRed(redStart, field.size()))) {
                if (!reported.add(finding.part)) {
                    continue;
                }
                String text = what + " is not a legal start (" + finding.part.rule + ", rule G304)" + (alliance == Alliance.BLUE ? " for the BLUE alliance" : "") + ": " + finding.message;
                if (finding.error) {
                    r.errors.add(text);
                } else {
                    r.warnings.add(text);
                }
            }
        }
    }
}
