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
    /** TUNE: HOLD with the robot's front facing away from you (away from your alliance wall) to set the field heading (Driving.HEADING_RESET_HOLD_SEC). */
    @KineticTunable(exclude = true)
    public static Button HEADING_RESET_BUTTON = Button.BACK;
    /** TUNE: press to switch field-centric / robot-centric drive (1 buzz = field, 2 blips = robot). Menu, far from auto-aim on the D-pad. */
    @KineticTunable(exclude = true)
    public static Button DRIVE_MODE_BUTTON = Button.START;

    // ---- Manual TeleOp ----
    /** TUNE: HOLD to shoot (Manual TeleOp, either gamepad): the flywheel spins up, the feeder runs once it is fast enough. */
    public static final Button MANUAL_SHOOT_BUTTON = Button.RIGHT_TRIGGER;
    /** TUNE: shoot speed one step faster (Shooter.MANUAL_SPEED_STEP_TPS). */
    @KineticTunable(exclude = true)
    public static Button SPEED_UP_BUTTON = Button.DPAD_UP;
    /** TUNE: shoot speed one step slower. */
    public static final Button SPEED_DOWN_BUTTON = Button.DPAD_DOWN;
    /** TUNE: shoot speed back to Shooter.MANUAL_TARGET_TPS. */
    public static final Button SPEED_RESET_BUTTON = Button.DPAD_LEFT;
    /** TUNE: HOLD to put the FLOWER shovel out and run the intake (Manual TeleOp, either gamepad); let go = shovel stowed. */
    public static final Button SHOVEL_BUTTON = Button.LEFT_TRIGGER;

    // ---- BioBuzzRobot (auto-aim TeleOp, gamepad 1) ----
    /** TUNE: HOLD to drive to the scoring pose and shoot (auto-score); the flywheel and feeder run until let go. In INIT: press for the next start pose (NONE, AUTO, START PLACE). */
    @KineticTunable(exclude = true)
    public static Button SHOOT_BUTTON = Button.RIGHT_TRIGGER;
    /** TUNE: HOLD next to a FLOWER: line up centered on the nearest one, put the shovel out, drive in and collect its POLLEN (G407: come empty). */
    public static final Button FLOWER_BUTTON = Button.LEFT_TRIGGER;
    /** TUNE: HOLD to shoot by hand at Shooter.MANUAL_TARGET_TPS (either gamepad), no aiming. */
    public static final Button HAND_SHOOT_BUTTON = Button.DPAD_UP;
    /** TUNE: HOLD to park in the own LOADING ZONE. */
    @KineticTunable(exclude = true)
    public static Button PARK_BUTTON = Button.DPAD_DOWN;

    // ---- INIT menus (gamepad 1) ----
    /** TUNE: press during INIT to choose RED; BLUE on the next button. */
    @KineticTunable(exclude = true)
    public static Button ALLIANCE_RED_BUTTON = Button.DPAD_LEFT;
    /** INIT menus on gamepad 1: press to choose the BLUE alliance. */
    public static final Button ALLIANCE_BLUE_BUTTON = Button.DPAD_RIGHT;
    /** TUNE: Auto Route Picker: previous and next route in the chosen set (wraps inside the set). */
    public static final Button MENU_PREVIOUS_ROUTE_BUTTON = Button.DPAD_UP;
    /** Auto Route Picker: press for the next route in the chosen set, wrapping inside the set. */
    public static final Button MENU_NEXT_ROUTE_BUTTON = Button.DPAD_DOWN;
    /** TUNE: Auto Route Picker: previous and next set (SELF TIP, PARTNER TIP, NO TIP, TEAM ROUTES; wraps). Not A, Menu or the Xbox button: Menu + A picks gamepad 1 (RunSettingsCheck warns). */
    public static final Button MENU_PREVIOUS_SET_BUTTON = Button.LEFT_BUMPER;
    /** Auto Route Picker: press for the next set of SELF TIP, PARTNER TIP, NO TIP and TEAM ROUTES, wrapping. */
    public static final Button MENU_NEXT_SET_BUTTON = Button.RIGHT_BUMPER;
    /** TUNE: Auto Route Picker: park at the other end of the LOADING ZONE (LEFT / RIGHT as the drive team sees it). Not A, B, Menu or the Xbox button: they pair the gamepads. */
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
    /** TUNE: scroll the summary up and down. */
    public static final Button ROBOT_CHECK_SCROLL_UP_BUTTON = Button.DPAD_UP;
    /** Robot Check: press to scroll the summary down. */
    public static final Button ROBOT_CHECK_SCROLL_DOWN_BUTTON = Button.DPAD_DOWN;
    /** FIXED: the buttons the gamepad step asks for once (the triggers are checked too); here they only get tested. */
    @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
    public static final Button[] GAMEPAD_BUTTONS_TO_CHECK = {
            Button.A, Button.B, Button.X, Button.Y,
            Button.DPAD_UP, Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT,
            Button.LEFT_BUMPER, Button.RIGHT_BUMPER, Button.BACK, Button.START};

    // ---- driver feedback ----
    /** TUNE: rumble feedback (ms) and the number of short blips when done. */
    public static final int RUMBLE_STARTED_MS = 60;
    /** Rumble length when auto-score reaches its pose or it is time to park; raising it makes that buzz longer. */
    public static final int RUMBLE_ARRIVED_MS = 100;
    /** Short rumble blips when an action finishes or robot-centric drive turns on; raising it adds more blips. */
    public static final int RUMBLE_DONE_BLIPS = 2;
    /** Full-strength rumble length on a fault such as a lost Pinpoint; raising it makes the fault buzz longer. */
    public static final int RUMBLE_FAULT_MS = 500;
    /** TUNE: gamepad light color per alliance (red, green, blue, each 0-1). */
    public static final double[] RED_LED = {1.0, 0.0, 0.0};
    /** Gamepad light color while BLUE is chosen, as red, green, blue each 0 to 1; a higher element is a brighter channel. */
    public static final double[] BLUE_LED = {0.0, 0.0, 1.0};

    // ---- safety ----
    /** FIXED (safety): the jam-clearing powers may never be set above this (0-1). */
    public static final double UNJAM_MAX_POWER = 0.5;
}
