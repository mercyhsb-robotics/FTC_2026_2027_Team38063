package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Says where to put the robot before an AUTO, by its EDGES and the FLOOR TILES (not the rotation center). Left and right are the robot's own.
 * A straight start on a tile mark is said in tile words ("centered on C1", "back edge on A3/A4 seam", "in the A6 corner").
 * Any other start falls back to tape-measure words. A start that touches no wall is illegal (G304.C).
 * The words come from the pose in its own alliance frame, so BLUE gets its own tiles and walls.
 */
public final class StartPlacement {
    /** An angle this close (deg) to a whole number is said as that number (35.02 is "35"). */
    private static final double WHOLE_DEGREE_TOLERANCE = 0.05;
    /** A robot edge or middle this close (in) to a tile seam or a tile middle counts as on it. */
    static final double TILE_TOLERANCE_IN = 0.1;
    /** Added to the tape words of a straight start that is on no tile mark. */
    static final String NOT_ON_TILES = " (not on a tile mark: measure it)";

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
        if (touched.size() >= 2) {
            // In a corner: the two walls say it all.
            sb.append("In the ").append(cornerTile(touched)).append(" corner: ");
            for (int i = 0; i < touched.size(); i++) {
                sb.append(lower(sideOn(start, touched.get(i)))).append(" on ").append(touched.get(i).plainName()).append(i < touched.size() - 1 ? ", " : "");
            }
            return sb.toString();
        }
        Wall wall = touched.get(0);
        String side = sideOn(start, wall);
        sb.append(side).append(" on ").append(wall.plainName());
        if (!side.equals("Front") && !side.equals("Back")) {
            // "Front/Back on a wall" already says which way it faces; a side on the wall does not.
            sb.append(", facing ").append(faced.plainName());
        }
        String tiles = tileWords(start, wall);
        if (tiles != null) {
            return sb.append(", ").append(tiles).toString();
        }
        Wall reference = wall.runsAlongX() ? own : Wall.AUDIENCE;
        sb.append(", ").append(lower(edgeNamed(start, reference))).append(" edge ").append(in(reference.gapIn(b, size))).append(" from ").append(reference.plainName());
        return sb.append(NOT_ON_TILES).toString();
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
            String tiles = tileWords(start, wall);
            if (tiles != null) {
                sb.append(upper(tiles.replace("centered on ", "centered on tile ").replace(" edge on ", " edge on the "))).append(". ");
            } else {
                Wall reference = wall.runsAlongX() ? own : Wall.AUDIENCE;
                sb.append(edgeNamed(start, reference)).append(" edge ").append(in(reference.gapIn(b, size))).append(" from the ").append(reference.plainName())
                        .append(NOT_ON_TILES).append(". ");
            }
        } else if (straight) {
            sb.append("In the ").append(cornerTile(touched)).append(" corner: ");
            for (int i = 0; i < touched.size(); i++) {
                sb.append(lower(sideOn(start, touched.get(i)))).append(" on the ").append(touched.get(i).plainName());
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

    // ---- tile words ----

    /**
     * Tile words for a straight start with one side on {@code wall}: "centered on C1" (the robot's box middle on a tile middle),
     * "back edge on A3/A4 seam" (an edge on a seam; the tile the robot is in comes last), or null if it is on no tile mark.
     */
    public static String tileWords(Pose2 start, Wall wall) {
        Rect b = Footprint.of(start).bounds();
        double lo = wall.runsAlongX() ? b.minX : b.minY;
        double hi = wall.runsAlongX() ? b.maxX : b.maxY;
        int n = TileGrid.count();
        int across = besideWall(wall);
        for (int k = 0; k < n; k++) {
            double middle = (TileGrid.seamIn(k) + TileGrid.seamIn(k + 1)) / 2.0;
            if (Math.abs((lo + hi) / 2.0 - middle) <= TILE_TOLERANCE_IN) {
                return "centered on " + tileName(wall, k, across);
            }
        }
        // The robot's edges that face along the wall: toward the lower seams and toward the higher ones.
        Wall lowSide = wall.runsAlongX() ? Wall.RED : Wall.AUDIENCE;
        Wall highSide = wall.runsAlongX() ? Wall.BLUE : Wall.REAR;
        for (int k = 1; k < n; k++) {
            double seam = TileGrid.seamIn(k);
            if (Math.abs(lo - seam) <= TILE_TOLERANCE_IN) {
                return lower(edgeNamed(start, lowSide)) + " edge on " + tileName(wall, k - 1, across) + "/" + tileName(wall, k, across) + " seam";
            }
            if (Math.abs(hi - seam) <= TILE_TOLERANCE_IN) {
                return lower(edgeNamed(start, highSide)) + " edge on " + tileName(wall, k, across) + "/" + tileName(wall, k - 1, across) + " seam";
            }
        }
        return null;
    }

    /** True if a straight start is said in tile words (on a tile mark, or in a corner); a turned start never is. */
    public static boolean onTileMarks(Pose2 start) {
        String words = shortText(start, Alliance.RED);
        return !words.contains(NOT_ON_TILES) && !words.contains("turned") && !words.startsWith("NOT LEGAL");
    }

    /** The row (audience or rear wall) or column (red or blue wall) of tiles along {@code wall}, 0-based. */
    private static int besideWall(Wall wall) {
        return wall == Wall.RED || wall == Wall.AUDIENCE ? 0 : TileGrid.count() - 1;
    }

    /** The tile {@code k} steps along {@code wall}, in the row or column {@code across} beside it. */
    private static String tileName(Wall wall, int k, int across) {
        return wall.runsAlongX() ? TileGrid.name(k, across) : TileGrid.name(across, k);
    }

    /** The corner tile where two touched walls meet, e.g. "A6" for the red and rear walls. */
    private static String cornerTile(List<Wall> touched) {
        int col = 0;
        int row = 0;
        for (Wall w : touched) {
            if (w.runsAlongX()) {
                row = besideWall(w);
            } else {
                col = besideWall(w);
            }
        }
        return TileGrid.name(col, row);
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

    private static String upper(String text) {
        return text.substring(0, 1).toUpperCase(Locale.ROOT) + text.substring(1);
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
