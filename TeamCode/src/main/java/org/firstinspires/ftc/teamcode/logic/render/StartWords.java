package org.firstinspires.ftc.teamcode.logic.render;

import java.util.Locale;
import java.util.regex.Matcher;

import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.StartPlacement;

/** Where to put the robot at the start, in words. */
final class StartWords {
    private StartWords() {
    }
    /**
     * Step 1 in a few words: "Start C1 (BLUE: D6), front on wall" on the list for both pictures ({@code both}), "Start C1, front on
     * wall" on one alliance's list. The M^2 start says where its edge is (on the center line).
     */
    static String shortStart(AutoRoute route, boolean both) {
        AutoRoute red = route.forAlliance(Alliance.RED);
        String blueTile = both ? " (BLUE: " + tile(route.forAlliance(Alliance.BLUE)) + ")" : "";
        String tile = tile(both ? red : route);
        String head = "Start " + tile + blueTile;
        if (route.id().equals(PartnerTeamRoutes.M2)) {
            return head + ", " + m2EdgeWords(red).replace("right edge", "edge");
        }
        String where = StartPlacement.shortText(red).toLowerCase(Locale.ROOT);
        if (where.startsWith("in the ")) {
            head = "Start in corner " + tile + blueTile;
        }
        String main = where.contains("front on") ? "front on wall" : where.contains("back on") ? "back on wall"
                : where.contains("side on") ? "side on wall" : "";
        return main.isEmpty() ? head : head + ", " + main;
    }

    private static String tile(AutoRoute r) {
        return TileGrid.nameAt(r.startPose().x, r.startPose().y);
    }

    /** The M^2 start: "right edge on center line", or "... 1.4 in. from center line" (RED frame: the edge nearer x = 72). */
    private static String m2EdgeWords(AutoRoute red) {
        double gap = FieldGeometry.CENTER_IN - Footprint.of(red.startPose()).bounds().maxX;
        return Math.abs(gap) < 0.05 ? "right edge on center line" : "right edge " + RouteStepList.sec1(gap) + " in. from center line";
    }

    /** "RED tile C1, BLUE tile D6; front on the audience wall (BLUE: rear wall), centered in the tile". */
    static String placeText(AutoRoute route) {
        AutoRoute red = route.forAlliance(Alliance.RED);
        String text = bothStartText(red, route.forAlliance(Alliance.BLUE));
        if (route.id().equals(PartnerTeamRoutes.M2) && !text.contains("center line")) {
            String edge = "robot's " + m2EdgeWords(red).replace("center line", "the center line") + ", never over it";
            // say the right edge once: "robot's right edge on the line between D6 and C6 (BLUE: ...)" becomes the center line words
            String once = text.replaceFirst("robot's right edge on the line between [^;]*?\\)", Matcher.quoteReplacement(edge));
            text = once.equals(text) ? text + "; " + edge : once;
        }
        return text.startsWith("Start: ") ? text.substring("Start: ".length()) : text;
    }

    /** Wall and edge words that read the same on both pictures (the BLUE robot's left edge is on the right of the page). */
    private static String plainWalls(String where) {
        return where.replace("left side on red wall", "side on the RED alliance wall").replace("left side on blue wall", "side on the BLUE alliance wall")
                .replace("right side on red wall", "side on the RED alliance wall").replace("right side on blue wall", "side on the BLUE alliance wall")
                .replace("left edge on", "robot's left edge on").replace("right edge on", "robot's right edge on")
                .replace("on red wall", "on the RED alliance wall").replace("on blue wall", "on the BLUE alliance wall")
                .replace("facing red wall", "facing the RED alliance wall").replace("facing blue wall", "facing the BLUE alliance wall")
                .replace("on audience wall", "on the audience wall").replace("on rear wall", "on the rear wall")
                .replace("facing audience wall", "facing the audience wall").replace("facing rear wall", "facing the rear wall");
    }

    /** "on A6/B6 seam" becomes "on the line between A6 and B6". */
    private static String seams(String where) {
        return where.replaceAll("on ([A-F][1-6])/([A-F][1-6]) seam", "on the line between $1 and $2");
    }

    /** Each tile once and each wall word with its BLUE word: "Start: RED tile C1, BLUE tile D6; front on ...". */
    private static String bothStartText(AutoRoute red, AutoRoute blue) {
        String r = ownWall(seams(plainWalls(StartPlacement.shortText(red))), Alliance.RED);
        String b = ownWall(seams(plainWalls(StartPlacement.shortText(blue))), Alliance.BLUE);
        String redTile = TileGrid.nameAt(red.startPose().x, red.startPose().y);
        String blueTile = TileGrid.nameAt(blue.startPose().x, blue.startPose().y);
        r = r.replace("centered on " + redTile, "centered in the tile");
        b = b.replace("centered on " + blueTile, "centered in the tile");
        String head;
        if (r.startsWith("In the ") && b.startsWith("In the ") && r.contains(": ") && b.contains(": ")) {
            // "In the A6 corner: ..." names the tile already
            head = "Start: RED " + RouteStepList.lowerFirst(r.substring(0, r.indexOf(": "))) + ", BLUE " + RouteStepList.lowerFirst(b.substring(0, b.indexOf(": ")));
            r = r.substring(r.indexOf(": ") + 2);
            b = b.substring(b.indexOf(": ") + 2);
        } else {
            head = "Start: RED tile " + redTile + ", BLUE tile " + blueTile;
        }
        r = RouteStepList.lowerFirst(r);
        b = RouteStepList.lowerFirst(b);
        String[] rc = r.split(", ");
        String[] bc = b.split(", ");
        if (rc.length != bc.length) {
            return head + "; RED " + r + "; BLUE " + b;
        }
        StringBuilder sb = new StringBuilder(head).append("; ");
        for (int i = 0; i < rc.length; i++) {
            sb.append(i == 0 ? "" : ", ").append(merged(rc[i], bc[i]));
        }
        return sb.toString();
    }

    /** The start's own alliance wall as "our alliance wall": the same words for RED and BLUE. */
    private static String ownWall(String where, Alliance a) {
        return where.replace("the " + a + " alliance wall", "our alliance wall")
                .replace("from " + a.name().toLowerCase(Locale.ROOT) + " wall", "from our alliance wall");
    }

    /** "front on the audience wall" + "front on the rear wall" -> "front on the audience wall (BLUE: rear wall)". */
    private static String merged(String red, String blue) {
        if (red.equals(blue)) {
            return red;
        }
        String[] r = red.split(" ");
        String[] b = blue.split(" ");
        int same = 0;
        while (same < r.length - 1 && same < b.length - 1 && r[same].equals(b[same])) {
            same++;
        }
        StringBuilder rest = new StringBuilder();
        for (int i = same; i < b.length; i++) {
            rest.append(i == same ? "" : " ").append(b[i]);
        }
        return red + " (BLUE: " + rest + ")";
    }
}
