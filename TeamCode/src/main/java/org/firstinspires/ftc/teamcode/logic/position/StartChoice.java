package org.firstinspires.ftc.teamcode.logic.position;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The TeleOp's optional start pose, picked at INIT. NONE = unknown until the camera sees HIVE tags; AUTO = where the autonomous just
 * ended; START_PLACE = the default start place (the robot must stand exactly there). Default: AUTO when there is one, else NONE. It is
 * only a first guess: the camera replaces it.
 */
public final class StartChoice {
    /** In the order a button press steps through them. */
    public enum Option { NONE, AUTO, START_PLACE }

    private Option option = Option.NONE;
    // The driver pressed the button: the choice is kept when the alliance changes.
    private boolean driverChose;
    // Field poses for the current alliance; autoPose is null when the autonomous left none.
    private Pose2 autoPose;
    private Pose2 startPlace;
    // The autonomous' snapshot behind autoPose; null when it did not come from refresh().
    private PoseStore.Snapshot autoSnap;

    /** Sets this alliance's poses ({@code autoPose} null = none). */
    public void update(Pose2 autoPose, Pose2 startPlace) {
        this.autoSnap = null;
        this.autoPose = autoPose;
        this.startPlace = startPlace;
        if (!driverChose) {
            option = autoPose != null ? Option.AUTO : Option.NONE;
        } else if (option == Option.AUTO && autoPose == null) {
            option = Option.NONE;
        }
    }

    /**
     * Reads the autonomous' pose from {@link PoseStore} again. Call in init(), every INIT loop and at PLAY: an old or already used pose
     * goes away.
     */
    public void refresh(long nowNanos, double maxAgeSec, Alliance alliance, Pose2 startPlace) {
        PoseStore.Snapshot s = PoseStore.loadStart(nowNanos, maxAgeSec);
        PoseStore.Snapshot mine = s != null && s.alliance == alliance ? s : null;
        update(mine != null ? mine.pose : null, startPlace);
        autoSnap = mine;
    }

    /**
     * PLAY: the start pose to use (null = none). The autonomous' pose is then marked used: a restarted TeleOp is never offered it again.
     */
    public Pose2 atPlay(long nowNanos, double maxAgeSec, Alliance alliance, Pose2 startPlace) {
        refresh(nowNanos, maxAgeSec, alliance, startPlace);
        PoseStore.markStartUsed();
        return pose();
    }

    /** The autonomous' fresh snapshot for this alliance, whatever the start option (for the HIVE belief and fill); null if none. */
    public PoseStore.Snapshot autoSnapshotAnyOption() {
        return autoSnap;
    }

    /** The button was pressed: the next choice (AUTO is skipped when there is none). */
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

    /** The full text for the match log. */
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

    /** The choice in a few words for the Driver Station. */
    public String screenText() {
        switch (option) {
            case AUTO:
                return "AUTO end pose";
            case START_PLACE:
                return "START PLACE (exact spot)";
            case NONE:
            default:
                return "NONE (camera finds it)";
        }
    }

    private static String text(Pose2 p) {
        return p == null ? "(none)" : String.format(Locale.US, "(x %.1f in, y %.1f in, heading %.0f deg)", p.x, p.y, p.headingDegrees());
    }
}
