// STUDENTS change this file: the gamepad buttons of the OpModes (Xbox names; Menu = START, View = BACK).
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

/**
 * Gamepad buttons of every OpMode except Shooter Tuner, Gate Servo Setup and Shovel Servo Setup, plus rumble and light feedback. The
 * full map is docs/CONTROLS.md. Hard-wired in code: the sticks = drive and turn, Robot Check triggers, all Shooter Tuner, Gate Servo
 * Setup and Shovel Servo Setup buttons. A trigger counts as a button past Driving.TRIGGER_THRESHOLD.
 */
@KineticTunable(label = "Controls", description = "Gamepad buttons of every OpMode plus rumble and gamepad light feedback; the full map is docs/CONTROLS.md.")
public final class Controls {
    private Controls() {
    }

    // ---- both TeleOps (gamepad 1 or 2) ----
    /** TUNE: HOLD to take POLLEN in (the roller). */
    @KineticTunable(exclude = true)
    public static Button INTAKE_BUTTON = Button.RIGHT_BUMPER;
    /** TUNE: HOLD to run the feeder slowly BACKWARD (Shooter.FEEDER_REVERSE_POWER); beats shooting. */
    @KineticTunable(exclude = true)
    public static Button UNJAM_INDEXER_BUTTON = Button.Y;
    /** TUNE: HOLD to run the flywheel BACKWARD (Shooter.FLYWHEEL_UNJAM_POWER); brakes on release, beats shooting. */
    public static final Button UNJAM_SHOOTER_BUTTON = Button.B;
    /** TUNE: HOLD to run the intake roller BACKWARD (IntakePower.ROLLER_REVERSE_POWER); beats intake. */
    @KineticTunable(exclude = true)
    public static Button REVERSE_INTAKE_BUTTON = Button.A;
    /** TUNE: HOLD to drive and turn slowly (Driving.SLOW_MODE_SCALE). */
    public static final Button SLOW_MODE_BUTTON = Button.LEFT_BUMPER;
    /** TUNE: HOLD with the front facing away from your alliance wall to set the field heading (Driving.HEADING_RESET_HOLD_SEC). */
    @KineticTunable(exclude = true)
    public static Button HEADING_RESET_BUTTON = Button.BACK;
    /** TUNE: press to switch field-centric / robot-centric drive (1 buzz = field, 2 blips = robot). */
    @KineticTunable(exclude = true)
    public static Button DRIVE_MODE_BUTTON = Button.START;

    // ---- Manual TeleOp ----
    /** TUNE: HOLD to shoot (either gamepad): the feeder runs once the flywheel is fast enough. */
    public static final Button MANUAL_SHOOT_BUTTON = Button.RIGHT_TRIGGER;
    /** TUNE: shoot speed one step faster (Shooter.MANUAL_SPEED_STEP_TPS). */
    @KineticTunable(exclude = true)
    public static Button SPEED_UP_BUTTON = Button.DPAD_UP;
    /** TUNE: shoot speed one step slower. */
    public static final Button SPEED_DOWN_BUTTON = Button.DPAD_DOWN;
    /** TUNE: shoot speed back to Shooter.MANUAL_TARGET_TPS. */
    public static final Button SPEED_RESET_BUTTON = Button.DPAD_LEFT;
    /** TUNE: HOLD to put the FLOWER shovel out and run the intake (either gamepad). */
    public static final Button SHOVEL_BUTTON = Button.LEFT_TRIGGER;

    // ---- BioBuzzRobot (auto-aim TeleOp, gamepad 1) ----
    /** TUNE: HOLD to drive to the scoring pose and shoot. In INIT: press for the next start pose (NONE, AUTO, START PLACE). */
    @KineticTunable(exclude = true)
    public static Button SHOOT_BUTTON = Button.RIGHT_TRIGGER;
    /** TUNE: HOLD next to a FLOWER to line up on it and collect its POLLEN with the shovel (G407: come empty). */
    public static final Button FLOWER_BUTTON = Button.LEFT_TRIGGER;
    /** TUNE: HOLD to shoot by hand at Shooter.MANUAL_TARGET_TPS (either gamepad), no aiming. */
    public static final Button HAND_SHOOT_BUTTON = Button.DPAD_UP;
    /** TUNE: HOLD to park in the own LOADING ZONE. */
    @KineticTunable(exclude = true)
    public static Button PARK_BUTTON = Button.DPAD_DOWN;
    /** TUNE: press when the HIVE tipped and the robot missed it: the OTHER cell is UP (either gamepad). The camera must still see it. */
    public static final Button HIVE_FLIP_BUTTON = Button.X;

    // ---- INIT menus (gamepad 1) ----
    /** TUNE: press during INIT to choose RED. */
    @KineticTunable(exclude = true)
    public static Button ALLIANCE_RED_BUTTON = Button.DPAD_LEFT;
    /** TUNE: press during INIT to choose BLUE. */
    public static final Button ALLIANCE_BLUE_BUTTON = Button.DPAD_RIGHT;
    /** TUNE: Auto Route Picker: previous route in the set. */
    public static final Button MENU_PREVIOUS_ROUTE_BUTTON = Button.DPAD_UP;
    /** TUNE: Auto Route Picker: next route in the set. */
    public static final Button MENU_NEXT_ROUTE_BUTTON = Button.DPAD_DOWN;
    /** TUNE: Auto Route Picker: previous set. No menu button may be A, Menu or the Xbox button: Menu + A picks gamepad 1. */
    public static final Button MENU_PREVIOUS_SET_BUTTON = Button.LEFT_BUMPER;
    /** TUNE: Auto Route Picker: next set. */
    public static final Button MENU_NEXT_SET_BUTTON = Button.RIGHT_BUMPER;
    /** TUNE: Auto Route Picker: park at the other end of the LOADING ZONE (as the drive team sees it). */
    public static final Button MENU_PARK_SIDE_BUTTON = Button.X;

    // ---- 00 Robot Check (gamepad 1) ----
    /** TUNE: yes / continue: answers a question, starts a step or goes to the next one. */
    public static final Button ROBOT_CHECK_YES_BUTTON = Button.A;
    /** TUNE: no / there is a problem; also stops a running motor at once. */
    public static final Button ROBOT_CHECK_NO_BUTTON = Button.B;
    /** TUNE: skip this step (the safety step cannot be skipped). */
    public static final Button ROBOT_CHECK_SKIP_BUTTON = Button.Y;
    /** TUNE: do this part again. */
    public static final Button ROBOT_CHECK_REPEAT_BUTTON = Button.X;
    /** TUNE: finish the gamepad step early; must not be in GAMEPAD_BUTTONS_TO_CHECK. */
    public static final Button ROBOT_CHECK_GAMEPAD_FINISH_BUTTON = Button.RIGHT_STICK_BUTTON;
    /** TUNE: scroll the summary up. */
    public static final Button ROBOT_CHECK_SCROLL_UP_BUTTON = Button.DPAD_UP;
    /** TUNE: scroll the summary down. */
    public static final Button ROBOT_CHECK_SCROLL_DOWN_BUTTON = Button.DPAD_DOWN;
    /** FIXED: the buttons the gamepad step asks for once (the triggers are checked too); here they only get tested. */
    @KineticTunable(exclude = true)
    public static final Button[] GAMEPAD_BUTTONS_TO_CHECK = {
            Button.A, Button.B, Button.X, Button.Y,
            Button.DPAD_UP, Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT,
            Button.LEFT_BUMPER, Button.RIGHT_BUMPER, Button.BACK, Button.START};

    // ---- driver feedback ----
    /** TUNE: rumble when an action starts (ms). */
    public static final int RUMBLE_STARTED_MS = 60;
    /** TUNE: rumble when auto-score reaches its pose or it is time to park (ms). */
    public static final int RUMBLE_ARRIVED_MS = 100;
    /** TUNE: short blips when an action is done or robot-centric drive turns on. */
    public static final int RUMBLE_DONE_BLIPS = 2;
    /** TUNE: rumble on a fault (ms). */
    public static final int RUMBLE_FAULT_MS = 500;
    /** TUNE: gamepad light for RED (red, green, blue, each 0-1). */
    @KineticTunable(exclude = true)
    public static final double[] RED_LED = {1.0, 0.0, 0.0};
    /** TUNE: gamepad light for BLUE. */
    @KineticTunable(exclude = true)
    public static final double[] BLUE_LED = {0.0, 0.0, 1.0};

    // ---- safety ----
    /** FIXED (safety): the jam-clearing powers may never be set above this (0-1). */
    public static final double UNJAM_MAX_POWER = 0.5;
}
