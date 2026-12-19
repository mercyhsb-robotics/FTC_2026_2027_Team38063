package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.light.LightColor;
import org.firstinspires.ftc.teamcode.logic.light.LightPattern;
import org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * ADD 2026-12-18 (field log 12-18 12:17:50: the menu said RED, the robot stood on the BLUE start and ran the RED route): in INIT,
 * compares the camera's robot pose with the start of the route picked. A pose from 2 or more tags of one HIVE cell (heading measured)
 * near the OTHER alliance's start (the picked start turned half a turn about the field center) and much farther from the picked start
 * gives a warning line and an orange light. It never refuses PLAY: the camera can be wrong. Pure Java.
 */
public final class StartAllianceCheck {
    /** Fixed: the camera pose is at the other alliance's start when it is this close to it (in)... */
    public static final double MIRROR_POS_IN = 24.0;
    /** Fixed: ...and its heading this close to that start's heading (deg)... */
    public static final double MIRROR_HEADING_DEG = 45.0;
    /** Fixed: ...and at least this much farther (in) from the picked start than from the other alliance's start. */
    public static final double MIRROR_MARGIN_IN = 24.0;
    /** Fixed: a warning with no new 2-tag pose for this long (s) is dropped (the robot may have been moved to the right start). */
    public static final double KEEP_SEC = 1.5;
    /** A heading needs two tags of one cell. */
    private static final int MIN_TAGS = 2;

    private final TagPoseSolver solver;
    /** The picked start and alliance the warning is for ("" = none yet). */
    private String forChoice = "";
    private String warning;
    /** The camera clock of the 2-tag pose that set {@link #warning} (s). */
    private double warningSec = Double.NEGATIVE_INFINITY;

    public StartAllianceCheck(TagPoseSolver solver) {
        this.solver = solver;
    }

    /**
     * One INIT loop: the warning for the newest camera pose (kept while no new 2-tag pose comes, for {@link #KEEP_SEC} at most; cleared
     * when the menu changes), or null.
     * {@code pickedStart} is the picked route's start in the {@code menu} alliance's frame.
     */
    public String update(VisionFrame frame, Pose2 pickedStart, Alliance menu) {
        String choice = menu + " " + pickedStart;
        if (!choice.equals(forChoice)) {
            forChoice = choice;
            warning = null;
        }
        Pose2 camera = cameraPose(frame);
        if (camera != null) {
            warning = mismatch(camera, pickedStart, menu);
            warningSec = frame.nowSec;
        } else if (warning != null && !(frame != null && frame.nowSec - warningSec <= KEEP_SEC)) {
            warning = null;                   // no new 2-tag pose for a while: never keep telling the team to switch on an old view
        }
        return warning;
    }

    /** The robot pose from 2 or more tags of one cell (heading measured) on a new frame, or null (camera down, fewer tags, a bad fit). */
    Pose2 cameraPose(VisionFrame frame) {
        if (frame == null || !frame.usable() || !frame.newFrame || frame.tags.size() < MIN_TAGS) {
            return null;
        }
        TagPoseSolver.Fix fix = TagPoseSolver.best(solver.solve(frame.tags, Double.NaN));
        return fix != null && fix.hasHeading && fix.tagCount >= MIN_TAGS ? fix.robot : null;
    }

    /**
     * "CAMERA SAYS BLUE START, MENU SAYS RED: ..." if {@code camera} is at the other alliance's start ({@link #MIRROR_POS_IN},
     * {@link #MIRROR_HEADING_DEG}) and {@link #MIRROR_MARGIN_IN} farther from {@code pickedStart}; else null.
     */
    public static String mismatch(Pose2 camera, Pose2 pickedStart, Alliance menu) {
        Pose2 mirror = menu.opposite().fromRed(menu.toRed(pickedStart, FieldGeometry.SIZE_IN), FieldGeometry.SIZE_IN);
        double toMirror = camera.distanceTo(mirror);
        double toPicked = camera.distanceTo(pickedStart);
        double headingOff = Math.toDegrees(Math.abs(Angles.error(mirror.heading, camera.heading)));
        if (toMirror > MIRROR_POS_IN || headingOff > MIRROR_HEADING_DEG || toPicked < toMirror + MIRROR_MARGIN_IN) {
            return null;
        }
        return String.format(Locale.ROOT, "CAMERA SAYS %s START, MENU SAYS %s: check the alliance before PLAY (camera %.0f in from the %s start)",
                menu.opposite(), menu, toMirror, menu.opposite());
    }

    /** The Driver Station line for a {@link #mismatch} warning: "CAMERA SAYS BLUE START, MENU SAYS RED" (the distance is for the log). */
    public static String screenLine(String warning) {
        int colon = warning.indexOf(':');
        return colon < 0 ? warning : warning.substring(0, colon);
    }

    /** The INIT light: orange, slow flash, while there is a {@code warning}; else {@code normal}. */
    public static LightPattern light(LightPattern normal, String warning) {
        return warning == null ? normal
                : new LightPattern(LightColor.ORANGE, LightPattern.Flash.SLOW, "orange, flashing: the camera sees the other alliance's start");
    }
}
