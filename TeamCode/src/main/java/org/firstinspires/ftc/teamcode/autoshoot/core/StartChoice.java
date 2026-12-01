package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.Locale;

/**
 * The TeleOp's optional start pose, picked at INIT. NONE = no start pose (the position is unknown until the camera sees HIVE tags);
 * AUTO = where the autonomous just ended (only when it saved a fresh pose for this alliance); START_PLACE = the default start place
 * (the robot must stand exactly there). Default: AUTO when there is one, else NONE. A start pose is only a first guess: the camera
 * replaces it. Pure Java: the OpMode passes the poses in.
 */
public final class StartChoice {
    /** The choices, in the order a button press steps through them. */
    public enum Option { NONE, AUTO, START_PLACE }

    private Option option = Option.NONE;
    // True once the driver pressed the button: then the choice is kept when the alliance changes.
    private boolean driverChose;
    // Field poses for the current alliance; autoPose is null when the autonomous left none.
    private Pose2 autoPose;
    private Pose2 startPlace;

    /** Call every INIT loop with this alliance's poses ({@code autoPose} null = none). Keeps the choice valid and the default right. */
    public void update(Pose2 autoPose, Pose2 startPlace) {
        this.autoPose = autoPose;
        this.startPlace = startPlace;
        if (!driverChose) {
            option = autoPose != null ? Option.AUTO : Option.NONE;
        } else if (option == Option.AUTO && autoPose == null) {
            option = Option.NONE;          // the alliance changed: there is no autonomous pose for it
        }
    }

    /** The button was pressed: the next choice (AUTO is skipped when there is no autonomous pose). */
    public void next() {
        driverChose = true;
        Option[] all = Option.values();
        int i = option.ordinal();
        do {
            i = (i + 1) % all.length;
        } while (all[i] == Option.AUTO && autoPose == null);
        option = all[i];
    }

    public Option option() {
        return option;
    }

    /** True if the autonomous left a pose for this alliance. */
    public boolean autoAvailable() {
        return autoPose != null;
    }

    /** The chosen start pose (field frame), or null for NONE. */
    public Pose2 pose() {
        switch (option) {
            case AUTO:
                return autoPose;
            case START_PLACE:
                return startPlace;
            case NONE:
            default:
                return null;
        }
    }

    /** One line for the INIT screen. */
    public String describe() {
        switch (option) {
            case AUTO:
                return "AUTO: where the autonomous ended " + text(autoPose);
            case START_PLACE:
                return "START PLACE " + text(startPlace) + ": the robot must stand exactly there";
            case NONE:
            default:
                return "NONE: position unknown until the camera sees HIVE tags"
                        + (autoPose == null ? " (no autonomous pose for this alliance)" : "");
        }
    }

    /** x, y (in) and heading (deg) of a pose. */
    private static String text(Pose2 p) {
        return p == null ? "(none)" : String.format(Locale.US, "(x %.1f in, y %.1f in, heading %.0f deg)", p.x, p.y, p.headingDegrees());
    }
}
