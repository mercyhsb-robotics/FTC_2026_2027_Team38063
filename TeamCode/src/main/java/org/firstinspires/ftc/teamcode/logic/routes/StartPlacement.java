package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Says where to put the robot before an AUTO, by its EDGES and CORNERS (not the rotation center). Left and right are the robot's own.
 * Straight or turned (degrees, clockwise or counter-clockwise seen from above). A start that touches no wall is illegal (G304.C).
 */
public final class StartPlacement {
    /** An angle this close (deg) to a whole number is said as that number (35.02 is "35"). */
    private static final double WHOLE_DEGREE_TOLERANCE = 0.05;

    /** Robot sides by {@link #sideIndex}: as "the part on the wall" and as "the edge to measure from". */
    private static final String[] SIDE_NAMES = {"Front", "Left side", "Back", "Right side"};
    private static final String[] EDGE_NAMES = {"Front", "Left", "Back", "Right"};
    /** Robot corners in {@link Footprint#corner} order. */
    private static final String[] CORNER_NAMES = {"Front-left", "Back-left", "Back-right", "Front-right"};

    private StartPlacement() {
    }

    /** The words for the start of a route, in the route's alliance frame. */
    public static String placementText(AutoRoute route) {
        return placementText(route.startPose(), route.alliance());
    }

    /** The short words for the Driver Station menu, e.g. "Front on audience wall, right edge 49.0 in from red wall". */
    public static String shortText(AutoRoute route) {
        return shortText(route.startPose(), route.alliance());
    }

    /** Short words for a start, in the frame of {@code alliance} (same facts as {@link #placementText}, fewer words). */
    public static String shortText(Pose2 start, Alliance alliance) {
        double size = FieldGeometry.SIZE_IN;
        Footprint fp = Footprint.of(start);
        Rect b = fp.bounds();
        List<Wall> touched = new ArrayList<Wall>();
        for (Wall wall : Wall.values()) {
            if (wall.gapIn(b, size) <= AutoPlanning.Checker.START_WALL_CONTACT_TOLERANCE_IN) {
                touched.add(wall);
            }
        }
        if (touched.isEmpty()) {
            return "NOT LEGAL: touches no wall (G304.C)";
        }
        double quarter = Math.PI / 2.0;
        double turns = start.heading / quarter;
        double faceRad = Math.rint(turns) * quarter;
        double offDeg = Math.toDegrees((turns - Math.rint(turns)) * quarter);
        Wall faced = wallInDirection(faceRad);
        boolean straight = Math.abs(offDeg) <= AutoPlanning.Checker.PLACEMENT_ALIGNED_TOLERANCE_DEG;
        Wall own = alliance == Alliance.RED ? Wall.RED : Wall.BLUE;
        StringBuilder sb = new StringBuilder();
        if (!straight) {
            // Turned: the corner on the wall, how far along, and the turn.
            Wall wall = touched.get(0);
            int cornerIndex = cornerOn(fp, wall);
            Point2 corner = fp.corner(cornerIndex);
            Wall reference = wall.runsAlongX() ? own : Wall.AUDIENCE;
            sb.append(CORNER_NAMES[cornerIndex]).append(" corner on ").append(wall.plainName()).append(", ")
                    .append(in(reference.gapIn(new Rect(corner.x, corner.x, corner.y, corner.y), size))).append(" from ").append(reference.plainName())
                    .append(", turned ").append(degrees(Math.abs(offDeg))).append(" deg ").append(offDeg > 0.0 ? "counter-clockwise" : "clockwise");
            if (faced != wall) {
                sb.append(" from facing ").append(faced.plainName());   // facing the wall it is on goes without saying
            }
            return sb.toString();
        }
        boolean facingSaid = false;
        for (int i = 0; i < touched.size(); i++) {
            String side = sideOn(start, touched.get(i));
            facingSaid |= side.equals("Front") || side.equals("Back");
            sb.append(i == 0 ? side : lower(side)).append(" on ").append(touched.get(i).plainName()).append(i < touched.size() - 1 ? " and " : "");
        }
        if (touched.size() == 1) {
            Wall reference = touched.get(0).runsAlongX() ? own : Wall.AUDIENCE;
            sb.append(", ").append(lower(edgeNamed(start, reference))).append(" edge ").append(in(reference.gapIn(b, size))).append(" from ").append(reference.plainName());
        }
        if (!facingSaid) {
            // "Front/Back on a wall" already says which way it faces; a side on the wall does not.
            sb.append(", facing ").append(faced.plainName());
        }
        return sb.toString();
    }

    /** The words for a start, in the frame of {@code alliance}. */
    public static String placementText(Pose2 start, Alliance alliance) {
        double size = FieldGeometry.SIZE_IN;
        Footprint fp = Footprint.of(start);
        Rect b = fp.bounds();
        List<Wall> touched = new ArrayList<Wall>();
        for (Wall wall : Wall.values()) {
            if (wall.gapIn(b, size) <= AutoPlanning.Checker.START_WALL_CONTACT_TOLERANCE_IN) {
                touched.add(wall);
            }
        }
        if (touched.isEmpty()) {
            return notTouching(b, size);
        }
        double quarter = Math.PI / 2.0;
        double turns = start.heading / quarter;
        double faceRad = Math.rint(turns) * quarter;
        double offDeg = Math.toDegrees((turns - Math.rint(turns)) * quarter);
        Wall faced = wallInDirection(faceRad);
        boolean straight = Math.abs(offDeg) <= AutoPlanning.Checker.PLACEMENT_ALIGNED_TOLERANCE_DEG;
        Wall own = alliance == Alliance.RED ? Wall.RED : Wall.BLUE;

        StringBuilder sb = new StringBuilder();
        if (straight && touched.size() == 1) {
            Wall wall = touched.get(0);
            sb.append(sideOn(start, wall)).append(" on the ").append(wall.plainName()).append(". ");
            Wall reference = wall.runsAlongX() ? own : Wall.AUDIENCE;
            sb.append(edgeNamed(start, reference)).append(" edge ").append(in(reference.gapIn(b, size))).append(" from the ").append(reference.plainName()).append(". ");
        } else if (straight) {
            for (int i = 0; i < touched.size(); i++) {
                sb.append(i == 0 ? sideOn(start, touched.get(i)) : lower(sideOn(start, touched.get(i)))).append(" on the ").append(touched.get(i).plainName());
                sb.append(i < touched.size() - 1 ? " and " : ". ");
            }
        } else {
            for (Wall wall : touched) {
                int cornerIndex = cornerOn(fp, wall);
                Point2 corner = fp.corner(cornerIndex);
                Wall reference = wall.runsAlongX() ? own : Wall.AUDIENCE;
                sb.append(CORNER_NAMES[cornerIndex]).append(" corner on the ").append(wall.plainName()).append(", ")
                        .append(in(reference.gapIn(new Rect(corner.x, corner.x, corner.y, corner.y), size))).append(" from the ").append(reference.plainName()).append(". ");
            }
            sb.append("Turned ").append(degrees(Math.abs(offDeg))).append(" degrees ").append(offDeg > 0.0 ? "counter-clockwise" : "clockwise")
                    .append(" (seen from above, as in the diagram) from facing the ").append(faced.plainName()).append(".");
            return sb.toString();
        }
        sb.append("Facing the ").append(faced.plainName()).append(".");
        return sb.toString();
    }

    // ---- helpers ----

    private static String notTouching(Rect b, double size) {
        Wall nearest = Wall.RED;
        double gap = Double.POSITIVE_INFINITY;
        for (Wall wall : Wall.values()) {
            if (wall.gapIn(b, size) < gap) {
                gap = wall.gapIn(b, size);
                nearest = wall;
            }
        }
        return "This is not a legal start: the robot touches no wall (rule G304.C). Its nearest edge is " + in(gap) + " from the " + nearest.plainName() + ".";
    }

    /** The wall a robot facing {@code rad} (a straight heading) has in front of it. */
    private static Wall wallInDirection(double rad) {
        Wall best = Wall.RED;
        double bestError = Double.POSITIVE_INFINITY;
        for (Wall wall : Wall.values()) {
            double e = Math.abs(Angles.error(rad, wall.outwardRad()));
            if (e < bestError) {
                bestError = e;
                best = wall;
            }
        }
        return best;
    }

    /** Which side of the robot faces {@code wall}: 0 front, 1 left, 2 back, 3 right (counter-clockwise from above). Straight robot only. */
    private static int sideIndex(Pose2 start, Wall wall) {
        double e = Angles.error(start.heading, wall.outwardRad());          // positive = wall on the left
        int quarters = (int) Math.rint(e / (Math.PI / 2.0));
        return ((quarters % 4) + 4) % 4;
    }

    /** "Front", "Left side", "Back" or "Right side": the part of the robot on the wall. */
    private static String sideOn(Pose2 start, Wall wall) {
        return SIDE_NAMES[sideIndex(start, wall)];
    }

    /** "Front", "Left", "Back" or "Right": the robot's edge nearest {@code reference}, to measure from. */
    private static String edgeNamed(Pose2 start, Wall reference) {
        return EDGE_NAMES[sideIndex(start, reference)];
    }

    /** Index (0-3) of the footprint corner nearest {@code wall}. */
    private static int cornerOn(Footprint fp, Wall wall) {
        int best = 0;
        double bestGap = Double.POSITIVE_INFINITY;
        double size = FieldGeometry.SIZE_IN;
        for (int i = 0; i < 4; i++) {
            Point2 c = fp.corner(i);
            double gap = wall.gapIn(new Rect(c.x, c.x, c.y, c.y), size);
            if (gap < bestGap) {
                bestGap = gap;
                best = i;
            }
        }
        return best;
    }

    private static String lower(String text) {
        return text.substring(0, 1).toLowerCase(Locale.ROOT) + text.substring(1);
    }

    private static String in(double v) {
        return String.format(Locale.ROOT, "%.1f in", v);
    }

    /** An angle in degrees as a person says it: whole if whole, else one decimal ("35", "12.5"). */
    private static String degrees(double v) {
        return Math.abs(v - Math.rint(v)) < WHOLE_DEGREE_TOLERANCE ? String.format(Locale.ROOT, "%.0f", v) : String.format(Locale.ROOT, "%.1f", v);
    }
}
