package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;

/**
 * Rule G304 (where a robot may be set up before AUTO) in ONE place, used by the validator, {@link StartPoseSearch} and the diagrams.
 * Judged with the real robot outline {@link Footprint#of(Pose2)} (NOT centered on the rotation point). Parts A to E: see {@link Part}.
 */
public final class StartRules {
    private static final double EPS = 1e-9;
    private static final int ERROR_BIT = 1;
    private static final int WARN_BIT = 2;

    private StartRules() {
    }

    /** The parts of G304 that depend on where the robot stands. */
    public enum Part {
        /** A: the robot overhangs a field wall. */
        FIELD("G304.A"),
        /** A: the robot reaches over the center line into the other alliance's half. */
        OWN_SIDE("G304.A"),
        /** C: the robot touches no perimeter wall. */
        TOUCH_WALL("G304.C"),
        /** E: the robot is in its own LOADING ZONE. */
        LOADING_ZONE("G304.E"),
        /** D: the robot touches a FLOWER plate. */
        FLOWER("G304.D"),
        /** D (WARNING): the robot is over the wall bracket of a FLOWER. */
        FLOWER_BRACKET("G304.D"),
        /** B: the robot is attached to the HIVE frame. */
        HIVE("G304.B");

        /** Rule name in the manual, e.g. {@code "G304.C"}. */
        public final String rule;

        Part(String rule) {
            this.rule = rule;
        }
    }

    /** One problem with a start: the G304 part, ERROR (false = WARN) and a message. */
    public static final class Finding {
        public final Part part;
        public final boolean error;
        public final String message;

        Finding(Part part, boolean error, String message) {
            this.part = part;
            this.error = error;
            this.message = message;
        }

        @Override
        public String toString() {
            return (error ? "ERROR " : "WARN ") + part.rule + ": " + message;
        }
    }

    /** Every finding for a start, in the order A, C, E, D, B (empty = legal). */
    public static List<Finding> check(AllianceField field, Pose2 start) {
        List<Finding> out = new ArrayList<Finding>();
        scan(field, start, out);
        return Collections.unmodifiableList(out);
    }

    /** True if the start has no ERROR (a WARN does not make it illegal). */
    public static boolean isLegal(AllianceField field, Pose2 start) {
        return (scan(field, start, null) & ERROR_BIT) == 0;
    }

    /** True if the start has no finding at all, not even a WARN. The start search uses this. */
    public static boolean isLegalAndClear(AllianceField field, Pose2 start) {
        return scan(field, start, null) == 0;
    }

    /** Runs every test once. Findings go into {@code sink} (if not null). Returns a mask of {@link #ERROR_BIT} and {@link #WARN_BIT}. */
    private static int scan(AllianceField f, Pose2 start, List<Finding> sink) {
        int found = 0;
        Footprint fp = Footprint.of(start);
        double tol = AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
        String at = sink == null ? "" : "start footprint at " + pose(start);

        double outside = fp.overshootOutside(f.fieldRect());
        if (outside > tol) {
            found |= ERROR_BIT;
            if (sink != null) {
                sink.add(new Finding(Part.FIELD, true, at + " sticks out of the field by " + in(outside) + " (G304.A)" + wallHint(start, f.fieldRect())));
            }
        }
        double past = 0.0;
        for (int i = 0; i < 4; i++) {
            past = Math.max(past, f.pastCenterLine(fp.corner(i).x));
        }
        if (past > tol) {
            found |= ERROR_BIT;
            if (sink != null) {
                sink.add(new Finding(Part.OWN_SIDE, true, at + " reaches " + in(past)
                        + " into the opponent half; the robot must start fully inside its own columns (G304.A)"));
            }
        }
        Rect b = fp.bounds();
        double size = f.fieldRect().maxX;
        double gap = Math.min(Math.min(b.minX, b.minY), Math.min(size - b.maxX, size - b.maxY));
        if (gap > AutoPlanning.Checker.START_WALL_CONTACT_TOLERANCE_IN) {
            found |= ERROR_BIT;
            if (sink != null) {
                sink.add(new Finding(Part.TOUCH_WALL, true, at + " is " + in(gap) + " away from the nearest wall; it must touch a"
                        + " perimeter wall (G304.C, tolerance " + in(AutoPlanning.Checker.START_WALL_CONTACT_TOLERANCE_IN) + ")"));
            }
        }
        if (fp.overlaps(f.ownLoadingZone())) {
            found |= ERROR_BIT;
            if (sink != null) {
                sink.add(new Finding(Part.LOADING_ZONE, true, at + " overlaps the own LOADING ZONE " + f.ownLoadingZone()
                        + "; no robot may start there (G304.E)"));
            }
        }
        for (int i = 0; i < f.flowerPlates().size(); i++) {
            if (fp.overlaps(f.flowerPlates().get(i))) {
                found |= ERROR_BIT;
                if (sink != null) {
                    sink.add(new Finding(Part.FLOWER, true, at + " touches FLOWER " + (i + 1) + "; a start may not contact a FLOWER (G304.D)"));
                }
            } else if (BioBuzzConstants.Robot.HEIGHT_IN > FieldGeometry.FLOWER_BRACKET_BOTTOM_Z_IN && fp.overlaps(f.flowerBracket(i))) {
                // The bracket sticks out past the plate, so a robot can be clear of the plate but over the bracket.
                found |= WARN_BIT;
                if (sink != null) {
                    sink.add(new Finding(Part.FLOWER_BRACKET, false, at + " is over the wall bracket of FLOWER " + (i + 1) + " (it sticks out "
                            + in(FieldGeometry.FLOWER_BRACKET_PROTRUSION_IN) + " from the wall, " + in(FieldGeometry.FLOWER_BRACKET_ALONG_WALL_IN)
                            + " along it, at " + in(FieldGeometry.FLOWER_BRACKET_BOTTOM_Z_IN) + " to " + in(FieldGeometry.FLOWER_BRACKET_TOP_Z_IN)
                            + " above the floor): any part of the robot taller than " + in(FieldGeometry.FLOWER_BRACKET_BOTTOM_Z_IN)
                            + " there would be touching the FLOWER (G304.D). Slide the start along the wall"));
                }
            }
        }
        if (fp.overlaps(f.hiveFrame())) {
            found |= ERROR_BIT;
            if (sink != null) {
                sink.add(new Finding(Part.HIVE, true, at + " overlaps the HIVE frame " + f.hiveFrame()
                        + "; a start may not be attached to a FIELD element (G304.B)"));
            }
        }
        return found;
    }

    /** Hint for a start poking through a wall: the center's distance (in) to it and the distance the edge needs. Empty if none. */
    private static String wallHint(Pose2 start, Rect field) {
        double[] direction = {Math.PI, 0.0, -Math.PI / 2.0, Math.PI / 2.0};       // toward the wall at x = min, x = max, y = min, y = max
        double[] distance = {start.x - field.minX, field.maxX - start.x, start.y - field.minY, field.maxY - start.y};
        double[] wallAt = {field.minX, field.maxX, field.minY, field.maxY};
        String[] axis = {"x", "x", "y", "y"};
        RobotShape shape = RobotShape.fromConstants();
        int worst = -1;
        double worstPoke = EPS;
        for (int i = 0; i < 4; i++) {
            double poke = shape.reachTowardIn(start.heading, direction[i]) - distance[i];
            if (poke > worstPoke) {
                worstPoke = poke;
                worst = i;
            }
        }
        if (worst < 0) {
            return "";
        }
        double needed = shape.reachTowardIn(start.heading, direction[worst]);
        return ": its center of rotation is " + in(distance[worst]) + " from the wall at " + axis[worst] + " = "
                + String.format(Locale.ROOT, "%.1f", wallAt[worst])
                + " but the robot's edge that faces that wall reaches " + in(needed) + " from the center (front " + in(shape.frontIn())
                + ", rear " + in(shape.rearIn()) + ", sides " + in(shape.leftIn())
                + "); place the real robot with that edge ON the wall, its center " + in(needed) + " out";
    }

    private static String pose(Pose2 p) {
        return String.format(Locale.ROOT, "(%.1f, %.1f, %.0f deg)", p.x, p.y, p.headingDegrees());
    }

    private static String in(double v) {
        return String.format(Locale.ROOT, "%.1f in", v);
    }
}
