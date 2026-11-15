package org.firstinspires.ftc.teamcode.autoshoot.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.core.Rect;

/**
 * One of the four perimeter walls (x, y in inches): RED x = 0, BLUE x = field size, AUDIENCE y = 0, REAR y = field size.
 * A robot may only be set up against a wall of its OWN half (G304.C). "Along the wall" = x for audience and rear walls, y for the others.
 */
public enum Wall {
    /** The red wall, x = 0. */
    RED("red wall", false),
    /** The blue wall, x = field size. */
    BLUE("blue wall", false),
    /** The audience wall, y = 0. */
    AUDIENCE("audience wall", true),
    /** The rear wall, y = field size. */
    REAR("rear wall", true);

    private final String plainName;
    private final boolean runsAlongX;

    Wall(String plainName, boolean runsAlongX) {
        this.plainName = plainName;
        this.runsAlongX = runsAlongX;
    }

    /** The name in plain words, e.g. {@code "audience wall"}. */
    public String plainName() {
        return plainName;
    }

    /** True if the wall runs along the x axis (the audience and rear walls); false if along y (the red and blue walls). */
    public boolean runsAlongX() {
        return runsAlongX;
    }

    /**
     * Direction, rad, from the field toward this wall: pi (red), 0 (blue), -pi/2 (audience), pi/2 (rear).
     * A robot with its FRONT on this wall faces this way.
     */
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

    /** Distance from the box {@code bounds} to this wall, in: positive = floor between, 0 = touching, negative = pokes through. */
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

    /** The coordinate of {@code p} along this wall: x for the audience and rear walls, y for the red and blue walls. */
    public double along(Pose2 p) {
        return runsAlongX ? p.x : p.y;
    }

    /**
     * {@code p} moved straight toward or away from this wall (not along it) until the footprint box {@code boundsAtP} touches it,
     * like a robot pushed against the wall by hand.
     */
    public Pose2 seated(Pose2 p, Rect boundsAtP, double fieldSize) {
        double move = gapIn(boundsAtP, fieldSize);       // how far the footprint has to travel toward the wall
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

    /** The walls of this alliance's own half, the only ones a robot may be set up against. */
    public static List<Wall> own(Alliance alliance) {
        List<Wall> out = new ArrayList<Wall>();
        out.add(alliance == Alliance.RED ? RED : BLUE);
        out.add(AUDIENCE);
        out.add(REAR);
        return Collections.unmodifiableList(out);
    }
}
