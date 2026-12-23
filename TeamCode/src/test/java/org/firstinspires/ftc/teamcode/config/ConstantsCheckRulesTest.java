package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.ConstantsCheck.Report;

/** The INIT check's rules between two settings, except the robot's edges, the start pose, the shovel collect and the Manual controls. */
public class ConstantsCheckRulesTest {
    /** One line in {@code lines} holding every word, and nothing else in the report. */
    private static void only(Report r, List<String> lines, String... words) {
        assertEquals(r.errors + " " + r.warnings, 1, r.errors.size() + r.warnings.size());
        assertEquals(1, lines.size());
        for (String w : words) {
            assertTrue(lines.get(0), lines.get(0).contains(w));
        }
    }

    private static void nothing(Report r) {
        assertEquals("[] []", r.errors + " " + r.warnings);
    }

    private static Report empty(double emptyAfterSec, double perShotSec) {
        Report r = new Report();
        ConstantsCheck.checkHopperEmptyTime(r, emptyAfterSec, perShotSec);
        return r;
    }

    @Test
    public void aHopperEmptyWaitNotAboveTheTimeBetweenPollenWarns() {
        nothing(empty(1.1, 1.0));
        for (double wait : new double[]{1.0, 0.6}) {
            Report r = empty(wait, 1.0);
            only(r, r.warnings, "EMPTY_AFTER_LAST_SHOT_SEC", "TIME_PER_SHOT_SEC");
        }
    }

    private static Report gate(double stillSpeed, double stillTurn) {
        Report r = new Report();
        ConstantsCheck.checkGateStill(r, stillSpeed, stillTurn, 2.0, 10.0);
        return r;
    }

    /** The gate must not open while the robot moves too fast for the feeder. */
    @Test
    public void aGateStillLimitAboveTheFeedersIsAnError() {
        nothing(gate(2.0, 10.0));
        Report speed = gate(2.5, 10.0);
        only(speed, speed.errors, "STILL_SPEED_IN_PER_SEC", "SHOT_MAX_SPEED_IN_S");
        Report turn = gate(2.0, 12.0);
        only(turn, turn.errors, "STILL_TURN_DEG_PER_SEC", "SHOT_MAX_OMEGA_DEG_S");
    }

    private static Report feedGate(double minTps, double targetTps, boolean asError) {
        Report r = new Report();
        ConstantsCheck.checkFeedGate(r, minTps, targetTps, asError);
        return r;
    }

    /** At or above the target the feeder never runs; 0 feeds a stopped wheel. */
    @Test
    public void aFeedGateTheFlywheelCannotPassIsAProblem() {
        nothing(feedGate(1299, 1300, true));
        for (double[] c : new double[][]{{950, 900}, {1300, 1300}, {0, 1300}}) {
            Report e = feedGate(c[0], c[1], true);
            only(e, e.errors, "MANUAL_MIN_TPS", "MANUAL_TARGET_TPS");
            Report w = feedGate(c[0], c[1], false);
            only(w, w.warnings, "MANUAL_MIN_TPS", "MANUAL_TARGET_TPS");
        }
    }

    @Test
    public void anAimTimeAfterAPreSpinLongerThanASpinUpWarns() {
        Report equal = new Report();
        ConstantsCheck.checkAimAfterPreSpin(equal, 1.0, 1.0);
        nothing(equal);
        Report longer = new Report();
        ConstantsCheck.checkAimAfterPreSpin(longer, 1.5, 1.0);
        only(longer, longer.warnings, "AIM_AFTER_PRESPIN_SEC", "AIM_SPINUP_SEC");
    }

    /** A standoff band past the shot table's 33 to 43 in, and a nominal standoff outside the band less its margin. */
    @Test
    public void standoffsWithoutAMeasuredSpeedWarn() {
        Report inside = new Report();
        ConstantsCheck.checkStandoffBand(inside, 33.0, 43.0, 33.0, 43.0);
        ConstantsCheck.checkNominalStandoff(inside, 34.5, 33.0, 43.0, 1.5);
        nothing(inside);
        for (double[] band : new double[][]{{32.0, 43.0}, {33.0, 44.0}}) {
            Report r = new Report();
            ConstantsCheck.checkStandoffBand(r, band[0], band[1], 33.0, 43.0);
            only(r, r.warnings, "SHOOT_STANDOFF_MIN_IN", "SHOT_TABLE");
        }
        for (double nominal : new double[]{34.0, 42.0}) {
            Report r = new Report();
            ConstantsCheck.checkNominalStandoff(r, nominal, 33.0, 43.0, 1.5);
            only(r, r.warnings, "SHOOT_STANDOFF_NOMINAL_IN");
        }
    }

    private static Report hive(double solidHeight, double laneMargin, double robotAcross) {
        Report r = new Report();
        ConstantsCheck.checkHiveSolid(r, solidHeight, Math.max(BioBuzzConstants.Robot.HEIGHT_IN, BioBuzzConstants.Vision.CAMERA_HEIGHT_IN),
                FieldGeometry.HIVE_LOWEST_CELL_POINT_IN, laneMargin, robotAcross);
        return r;
    }

    /** Under the HIVE the robot must fit our half of the lane (G402): the frame does, the whole robot with the wedges does not. */
    @Test
    public void theHiveSolidHeightAndLaneMustFit() {
        double height = AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN;
        double margin = AutoPlanning.Checker.HIVE_LANE_MARGIN_IN;
        double frame = BioBuzzConstants.Robot.FRAME_FRONT_IN + BioBuzzConstants.Robot.REAR_EXTENT_IN;
        nothing(hive(height, margin, frame));
        nothing(hive(height, 1.0, 10.0));
        Report wedges = hive(height, margin, Math.min(BioBuzzConstants.Robot.WIDTH_IN, BioBuzzConstants.Robot.LENGTH_IN));
        only(wedges, wedges.warnings, "Our half of the lane", "G402", "allowUnderHive");
        Report wide = hive(height, 12.0, frame);
        only(wide, wide.warnings, "allowUnderHive");
        Report low = hive(12.0, 1.0, 10.0);
        only(low, low.errors, "HIVE_SOLID_HEIGHT_IN", "tallest part");
        Report high = hive(30.7, margin, frame);
        only(high, high.errors, "HIVE_SOLID_HEIGHT_IN", "lowest cell");
    }

    private static Report park(double minOverlap) {
        Report r = new Report();
        ConstantsCheck.checkParkOverlap(r, minOverlap, 3.0, 2.0, 11.573, 0.25);
        return r;
    }

    /** Stopping ARRIVE_IN short must still count as parked, and the zone must be deep enough. */
    @Test
    public void theParkDepthMustCountAndFitTheZone() {
        nothing(park(5.0));
        nothing(park(11.3));
        Report shallow = park(4.9);
        only(shallow, shallow.errors, "Park.MIN_OVERLAP_IN", "Park.ARRIVE_IN");
        Report deep = park(11.4);
        only(deep, deep.errors, "Park.MIN_OVERLAP_IN", "LOADING ZONE");
    }

    /** The shipped park button is free; each button with another job is refused by that job's name. */
    @Test
    public void theParkButtonHasNoOtherJob() throws Exception {
        Report shipped = new Report();
        ConstantsCheck.checkParkButton(shipped, Controls.PARK_BUTTON);
        nothing(shipped);
        for (String job : new String[]{"SHOOT", "FLOWER", "HAND_SHOOT", "DRIVE_MODE", "HEADING_RESET", "ALLIANCE_RED", "ALLIANCE_BLUE",
                "UNJAM_INDEXER", "UNJAM_SHOOTER", "INTAKE", "REVERSE_INTAKE"}) {
            Report r = new Report();
            ConstantsCheck.checkParkButton(r, (Button) Controls.class.getField(job + "_BUTTON").get(null));
            assertTrue(job + ": " + r.errors, r.errors.toString().contains("Controls." + job + "_BUTTON"));
        }
    }

    /** STOP + EXTENDED past the servo's 300 deg: Manual TeleOp still starts, BioBuzzRobot does not. */
    @Test
    public void aShovelPastTheServoRangeIsOnlyAWarningForManual() {
        double stop = BioBuzzConstants.Shovel.STOP_SERVO_DEG;
        double out = BioBuzzConstants.Shovel.EXTENDED_DEG;
        try {
            BioBuzzConstants.Shovel.EXTENDED_DEG = 180.0;
            BioBuzzConstants.Shovel.STOP_SERVO_DEG = BioBuzzConstants.Shovel.SERVO_RANGE_DEG - 175.0;
            Report manual = ConstantsCheck.runManual();
            only(manual, manual.warnings, "past the servo");
            assertTrue(ConstantsCheck.runBioBuzz().errors.toString().contains("past the servo"));
        } finally {
            BioBuzzConstants.Shovel.STOP_SERVO_DEG = stop;
            BioBuzzConstants.Shovel.EXTENDED_DEG = out;
        }
    }

    /** A jog that would stow the shovel inside the FLOWER stops BioBuzzRobot and the autos, not Manual TeleOp (it never jogs). */
    @Test
    public void aJogBelowStowedNeverStopsManualTeleOp() {
        double out = BioBuzzConstants.Shovel.EXTENDED_DEG;
        double jog = BioBuzzConstants.Shovel.COLLECT_JOG_DEG;
        try {
            BioBuzzConstants.Shovel.EXTENDED_DEG = 80.0;
            BioBuzzConstants.Shovel.COLLECT_JOG_DEG = 90.0;
            assertTrue(ConstantsCheck.runManual().ok());
            assertTrue(ConstantsCheck.runBioBuzz().errors.toString().contains("COLLECT_JOG_DEG"));
            assertTrue(ConstantsCheck.run().errors.toString().contains("COLLECT_JOG_DEG"));
        } finally {
            BioBuzzConstants.Shovel.EXTENDED_DEG = out;
            BioBuzzConstants.Shovel.COLLECT_JOG_DEG = jog;
        }
    }
}
