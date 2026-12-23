package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/** A perimeter wall. A robot may only be set up against a wall of its own half (G304.C). */
public enum Wall {
    RED("red wall", false),
    BLUE("blue wall", false),
    AUDIENCE("audience wall", true),
    REAR("rear wall", true);

    private final String plainName;
    private final boolean runsAlongX;

    Wall(String plainName, boolean runsAlongX) {
        this.plainName = plainName;
        this.runsAlongX = runsAlongX;
    }

    public String plainName() {
        return plainName;
    }

    /** True for the audience and rear walls. */
    public boolean runsAlongX() {
        return runsAlongX;
    }

    /** Direction (rad) from the field toward this wall. */
    public double outwardRad() {
        switch (this) {
            case RED:
                return Math.PI;
            case BLUE:
                return 0.0;
            case AUDIENCE:
                return -Math.PI / 2.0;
            default:
                return Math.PI / 2.0;
        }
    }

    /** Distance (in) from the box to this wall; negative = through it. */
    public double gapIn(Rect bounds, double fieldSize) {
        switch (this) {
            case RED:
                return bounds.minX;
            case BLUE:
                return fieldSize - bounds.maxX;
            case AUDIENCE:
                return bounds.minY;
            default:
                return fieldSize - bounds.maxY;
        }
    }

    /** x or y of {@code p} along this wall. */
    public double along(Pose2 p) {
        return runsAlongX ? p.x : p.y;
    }

    /** {@code p} pushed straight until its footprint box touches this wall. */
    public Pose2 seated(Pose2 p, Rect boundsAtP, double fieldSize) {
        double move = gapIn(boundsAtP, fieldSize);    // how far to travel toward the wall
        switch (this) {
            case RED:
                return new Pose2(p.x - move, p.y, p.heading);
            case BLUE:
                return new Pose2(p.x + move, p.y, p.heading);
            case AUDIENCE:
                return new Pose2(p.x, p.y - move, p.heading);
            default:
                return new Pose2(p.x, p.y + move, p.heading);
        }
    }

    /** The walls a robot of this alliance may be set up against. */
    public static List<Wall> own(Alliance alliance) {
        List<Wall> out = new ArrayList<Wall>();
        out.add(alliance == Alliance.RED ? RED : BLUE);
        out.add(AUDIENCE);
        out.add(REAR);
        return Collections.unmodifiableList(out);
    }
}
