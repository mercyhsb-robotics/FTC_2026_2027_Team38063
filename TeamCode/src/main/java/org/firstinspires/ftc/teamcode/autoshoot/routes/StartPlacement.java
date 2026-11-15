package org.firstinspires.ftc.teamcode.autoshoot.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.Angles;
import org.firstinspires.ftc.teamcode.autoshoot.core.Footprint;
import org.firstinspires.ftc.teamcode.autoshoot.core.Point2;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.core.Rect;

/**
 * Says where to put the robot before an AUTO, by its EDGES and CORNERS (not the rotation center). Left and right are the robot's own.
 * Straight or turned (degrees, clockwise or counter-clockwise seen from above). A start that touches no wall is illegal (G304.C).
 */
public final class StartPlacement {
    /** An angle this close (deg) to a whole number is said as that number (35.02 is "35"). */
    private static final double WHOLE_DEGREE_TOLERANCE = 0.05;

    private StartPlacement() {
    }

    /** The words for the start of a route, in the route's alliance frame. */
    public static String placementText(AutoRoute route) {
        return placementText(route.startPose(), route.alliance());
    }

    /** The words for a start, in the frame of {@code alliance}. */
    public static String placementText(Pose2 start, Alliance alliance) {
        double size = BioBuzzConstants.Field.SIZE_IN;
        Footprint fp = Footprint.of(start);
        Rect b = fp.bounds();
        List<Wall> touched = new ArrayList<Wall>();
        for (Wall wall : Wall.values()) {
            if (wall.gapIn(b, size) <= BioBuzzConstants.Auto.START_WALL_CONTACT_TOLERANCE_IN) {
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
        boolean straight = Math.abs(offDeg) <= BioBuzzConstants.Auto.PLACEMENT_ALIGNED_TOLERANCE_DEG;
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
                Point2 corner = cornerOn(fp, wall);
                Wall reference = wall.runsAlongX() ? own : Wall.AUDIENCE;
                sb.append(cornerName(fp, corner)).append(" corner on the ").append(wall.plainName()).append(", ")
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
        switch (sideIndex(start, wall)) {
            case 0:
                return "Front";
            case 1:
                return "Left side";
            case 2:
                return "Back";
            default:
                return "Right side";
        }
    }

    /** "Front", "Left", "Back" or "Right": the robot's edge nearest {@code reference}, to measure from. */
    private static String edgeNamed(Pose2 start, Wall reference) {
        switch (sideIndex(start, reference)) {
            case 0:
                return "Front";
            case 1:
                return "Left";
            case 2:
                return "Back";
            default:
                return "Right";
        }
    }

    /** The corner of the footprint that is nearest {@code wall}. */
    private static Point2 cornerOn(Footprint fp, Wall wall) {
        Point2 best = fp.corner(0);
        double bestGap = Double.POSITIVE_INFINITY;
        double size = BioBuzzConstants.Field.SIZE_IN;
        for (int i = 0; i < 4; i++) {
            Point2 c = fp.corner(i);
            double gap = wall.gapIn(new Rect(c.x, c.x, c.y, c.y), size);
            if (gap < bestGap) {
                bestGap = gap;
                best = c;
            }
        }
        return best;
    }

    /** "Front-left", "Back-left", "Back-right" or "Front-right": which robot corner this point is. */
    private static String cornerName(Footprint fp, Point2 corner) {
        String[] names = {"Front-left", "Back-left", "Back-right", "Front-right"};
        int best = 0;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) {
            double d = Math.hypot(fp.corner(i).x - corner.x, fp.corner(i).y - corner.y);
            if (d < bestDistance) {
                bestDistance = d;
                best = i;
            }
        }
        return names[best];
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
