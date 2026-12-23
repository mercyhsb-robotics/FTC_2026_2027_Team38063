package org.firstinspires.ftc.teamcode.logic.booklet;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.Page;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.ParkPoses;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteSet;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.analysis;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.badge;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.esc;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.oneDecimal;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.sec;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.startTile;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.stepHtml;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.tick;

/** The pages for our alliance partner and for each partner team. */
final class PartnerPages {
    private PartnerPages() {
    }

    static Page partner(List<AutoRoute> routes, TimingModel timing, String teamPages) {
        List<Integer> tip1 = AutoPages.group(routes, RouteSet.SELF_TIP.title);
        List<Integer> tip2 = AutoPages.group(routes, RouteSet.PARTNER_TIP.title);
        List<Integer> noShot = AutoPages.group(routes, RouteSet.NO_TIP.title);
        List<Integer> teams = AutoPages.group(routes, RouteSet.TEAM_ROUTES.title);
        double zoneFree = FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - Footprint.of(ParkPoses.LOW_FACING_FIELD).bounds().maxY;
        double parkLength = Footprint.of(ParkPoses.LOW_FACING_FIELD).bounds().maxY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
        AutoRoute basic = RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK);
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n");
        b.append("<div class=\"stats\">\n");
        stat(b, oneDecimal(BioBuzzConstants.Robot.LENGTH_IN) + " \u00d7 " + oneDecimal(BioBuzzConstants.Robot.WIDTH_IN) + " in", "mecanum, intake at the front");
        stat(b, GameRules.PRELOAD_POLLEN + " POLLEN", "pre-loads, " + GameRules.POLLEN_CAPACITY + " POLLEN at most");
        // the range auto-aim prefers (in), the same number as the Driver Station messages page
        stat(b, "About " + Math.round(AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN) + " in", "our shooting distance from the HIVE");
        b.append("</div>\n");
        b.append("<h2>What We Can Do in AUTO</h2>\n<table class=\"md autos\">\n<tr><th>Set</th><th>Our Robot</th><th>From You</th></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.SELF_TIP.title)).append("</b> ").append(AutoPages.shortRange(tip1)).append("</td><td>Tips our HIVE with its ")
                .append(GameRules.PRELOAD_POLLEN).append(" pre-loads from tile ").append(startTile(basic)).append(" (BLUE: ")
                .append(RouteStepList.of(basic, Alliance.BLUE).startTile(Alliance.BLUE)).append(")</td><td>Do not shoot our HIVE first</td></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.PARTNER_TIP.title)).append("</b> ").append(AutoPages.shortRange(tip2))
                .append("</td><td>Waits for its camera to see YOUR tip, then shoots</td><td>Tip, COMPLETE by the time on the right</td></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.NO_TIP.title)).append("</b> ").append(AutoPages.shortRange(noShot))
                .append("</td><td>Leaves the wall and parks</td><td>Nothing</td></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.TEAM_ROUTES.title)).append("</b> ").append(AutoPages.shortRange(teams))
                .append("</td><td>For COASTSIDE CIRCUITS, MERCY MECHS and TEAM M</td><td>").append(esc(teamPages))
                .append("</td></tr>\n</table>\n");
        b.append("<h2>Tell Us Before the Match</h2>\n<ul class=\"ticks\">\n");
        for (String q : new String[] {"Do you tip our HIVE? When?", "Where do you start and drive?", "Where do you park? Whole LOADING ZONE?"}) {
            tick(b, q);
        }
        b.append("</ul>\n");
        b.append("</div>\n<div>\n<h2>PARTNER TIP: Your Tip Complete By</h2>\n");
        b.append("<table class=\"md tight\">\n<tr><th class=\"n\">#</th><th>Auto</th><th>Start (RED / BLUE)</th><th class=\"n\">We Wait From</th><th class=\"n\">Complete By</th></tr>\n");
        for (int i : tip2) {
            AutoRoute r = routes.get(i - 1);
            RouteAnalysis a = analysis(r, timing);
            b.append("<tr><td class=\"n\">").append(i).append("</td><td>").append(esc(RouteMenuNames.of(r)))
                    .append("</td><td>").append(esc(startTile(r))).append(" / ").append(esc(RouteStepList.of(r, Alliance.BLUE).startTile(Alliance.BLUE)))
                    .append("</td><td class=\"n\">").append(sec(PartnerTeamRoutes.waitStart(a)))
                    .append(" s</td><td class=\"n\"><b>").append(esc(AutoPages.tipBy(a))).append("</b></td></tr>\n");
        }
        b.append("</table>\n<p class=\"caption\">Seconds of AUTO. No tip seen: we skip the shot and still park. Only then, route ")
                .append(RouteCatalog.menuNumber(PartnerTipRoutes.B6_GARDEN_TIP_PARK))
                .append(" shoots its 4 into our start UP cell first, if its camera sees that cell still UP.</p>\n");
        // parkLength and zoneFree run along the alliance wall: the zone is only about 11.6 in deep
        b.append("<h2>Where We End</h2>\n<ul class=\"plain\">\n");
        List<Integer> general = new ArrayList<Integer>(tip1);
        general.addAll(tip2);
        general.addAll(noShot);
        Collections.sort(general);
        b.append("<li><b>PARK, routes ").append(AutoPages.shortRange(general)).append("</b>: we fill the HIVE end of our LOADING ZONE, ")
                .append(oneDecimal(parkLength)).append(" in along the wall (the rest of our robot sits outside the zone). The other ").append(oneDecimal(zoneFree)).append(" in (corner end) stay free for you.</li>\n");
        b.append("<li><b>Need the HIVE end?</b> Tell us: we park at the corner end instead.</li>\n");
        b.append("<li><b>").append(esc(RouteSet.TEAM_ROUTES.title)).append(" ").append(AutoPages.shortRange(teams)).append("</b>: the park is on your page.</li>\n</ul>\n");
        b.append("</div>\n</div>\n");
        return new Page("partner", "For Our Alliance Partner", "Alliance partner", b.toString());
    }

    private static void stat(StringBuilder b, String big, String small) {
        b.append("<div class=\"stat\"><b>").append(esc(big)).append("</b><span>").append(esc(small)).append("</span></div>\n");
    }

    /** A partner timeline with more rows than this gets the smaller words (class "dense"). */
    static final int DENSE_TIMELINE_ROWS = 18;

    static Page partnerTeam(String id, String partner, TimingModel timing, int firstRoute) {
        AutoRoute route = RouteCatalog.byId(id);
        int n = RouteCatalog.menuNumber(id);
        PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(id);
        RouteStepList steps = RouteStepList.forBoth(route, timing);
        boolean m2 = id.equals(PartnerTeamRoutes.M2);
        boolean mm = id.equals(PartnerTeamRoutes.M_AND_MS);
        StringBuilder b = new StringBuilder();
        String fullName = RouteStepList.printName(RouteMenuNames.of(route));
        String actions = fullName.substring(fullName.indexOf(':') + 1).trim();
        b.append("<p class=\"meta\"><b>").append(esc(actions)).append("</b>&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Start RED <b>").append(esc(steps.startTile(Alliance.RED))).append("</b> / BLUE <b>")
                .append(esc(steps.startTile(Alliance.BLUE))).append("</b>&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Ends ").append(esc(steps.ending())).append(", ")
                .append(esc(steps.timeText())).append("&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Pictures: page ").append(firstRoute + n - 1)
                .append("&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Named for RED: for BLUE swap rear and audience.</p>\n");
        List<String> must = new ArrayList<String>();
        List<String> mustNot = new ArrayList<String>();
        boolean lateTipSafe = m2 && Double.isNaN(f.noLateTipUntilSec);
        must.add("Tip our HIVE, COMPLETE by <b>" + sec(f.latestTipToTellSec) + " s</b> (usually " + sec(f.tipSec) + " s). We wait until " + sec(f.giveUpSec) + " s."
                + (lateTipSafe ? " A later tip is safe for our robot: we only skip the shot." : "") + (mm ? " Shoot from the audience end." : ""));
        if (mm) {
            double edge = PartnerTeamRoutes.T18233_PARKED.minY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
            must.add("Come in along our alliance wall (at most " + Math.round(PartnerTeamRoutes.T18233_ROBOT_IN) + " in out) and be <b>parked by "
                    + sec(f.partnerParkedBySec) + " s</b>: CORNER end of the zone, on our alliance wall, your HIVE-side edge at least "
                    + oneDecimal(edge) + " in past the zone's HIVE-end line.");
            must.add("The GARDEN and the SIDE FLOWER are yours.");
            mustNot.add("Use the rear cell or the rear FLOWER.");
            mustNot.add("Go above the HIVE more than " + Math.round(PartnerTeamRoutes.T18233_WAY.maxX) + " in out from our alliance wall: our robot is there until it parks.");
            mustNot.add("Still be driving in after " + sec(f.partnerParkedBySec) + " s: our robot crosses your way in soon after (on plan at "
                    + sec(f.intoZoneSec) + " s).");
        } else if (m2) {
            must.add("Be <b>fully in your spot</b> at the rear FLOWER by <b>" + sec(f.partnerInSpotBySec) + " s</b>, coming in from our alliance wall's side "
                    + "(we leave it at " + sec(f.spotClearBySec) + " s: a short window, be ready next to it).");
            must.add("Shoot your next 4 into the rear cell: it then holds " + (f.shots + 4) + ", no tip.");
            // TEAM M's own park time (25 s) is only on the timeline: our route does not need it
            must.add("Park at the corner end of the LOADING ZONE (" + oneDecimal(f.zoneFreeIn) + " in free).");
            mustNot.add("Shoot your 8th POLLEN into the rear cell before <b>" + sec(f.outOfRearSpillSec) + " s</b>.");
            mustNot.add("Enter your spot before <b>" + sec(f.spotClearBySec) + " s</b>.");
            mustNot.add("Come straight up past the HIVE's corner from <b>" + sec(f.approachFromSec) + " s</b> (" + sec(f.approachFromAfterGiveUpSec)
                    + " s if we gave up) to <b>" + sec(f.approachUntilSec) + " s</b>. We wait just below your spot (between it and the HIVE) until <b>"
                    + sec(f.holdUntilSec) + " s</b>.");
            if (!lateTipSafe) {
                mustNot.add("Tip late: after " + sec(f.latestTipToTellSec) + " s, wait until <b>" + sec(f.noLateTipUntilSec) + " s</b>.");
            }
        } else {
            must.add("Be <b>parked by " + sec(f.partnerParkedBySec) + " s</b>: HIVE end of the zone, on our alliance wall, at most <b>"
                    + oneDecimal(f.partnerZoneDepthIn) + " in</b> along the wall from the zone's HIVE end.");
            // after an early tip our robot only holds until the parked-by time, so it may drive through from then
            mustNot.add("Still be crossing at " + sec(f.partnerParkedBySec) + " s: our robot may drive through from then (on plan "
                    + sec(f.inPartnerCrossingSec) + " s).");
            mustNot.add("Reach more than " + oneDecimal(f.partnerZoneDepthIn) + " in along the wall from the zone's HIVE end: we park " + oneDecimal(f.parkGapIn) + " in from you.");
        }
        b.append("<div class=\"cols2 boxes\">\n<div class=\"box-must\"><h3>").append(esc(partner)).append(" Must</h3>\n<ul>\n");
        for (String s : must) {
            b.append("<li>").append(s).append("</li>\n");
        }
        b.append("</ul>\n</div>\n<div class=\"box-must never\"><h3>").append(esc(partner)).append(" Must Not</h3>\n<ul>\n");
        for (String s : mustNot) {
            b.append("<li>").append(s).append("</li>\n");
        }
        b.append("</ul>\n</div>\n</div>\n");
        List<Row> rows = new ArrayList<Row>();
        for (RouteStepList.Line l : steps.lines()) {
            // drive-team notes stay on the route page
            String text = RouteStepList.withoutDriveTeamNotes(l.text);
            if (l.number == 1) {
                text = "Start in tile " + steps.startTile(Alliance.RED) + " (BLUE: " + steps.startTile(Alliance.BLUE) + ")";
            }
            // a hold already over on plan also gets a row at the hold time (s): that is what matters to the partner
            double at = RouteStepList.ifEarlyHoldSec(l.text);
            Row row = new Row(l.startSec, l.endSec, "", step(l, text));
            row.ifEarly = !Double.isNaN(at);
            rows.add(row);
            if (!Double.isNaN(at)) {
                rows.add(new Row(at, at, "", event("Earliest our robot may drive into your way (only if early)")));
            }
        }
        if (m2) {
            rows.add(new Row(0.0, PartnerTeamRoutes.TEAM_M_FIRST_VOLLEY_END_SEC, "First volley into the audience cell", ""));
            rows.add(new Row(f.tipSec, f.tipSec, "HIVE tipped: the rear cell is UP", ""));
            rows.add(new Row(PartnerTeamRoutes.TEAM_M_CORRIDOR_FROM_SEC, PartnerTeamRoutes.TEAM_M_CORRIDOR_TO_SEC,
                    "Drives up our side corridor (between the HIVE and our alliance wall)", ""));
            rows.add(new Row(f.partnerInSpotBySec, f.partnerInSpotBySec,
                    "<b>Fully in its spot</b> in front of the rear FLOWER", ""));
            rows.add(new Row(f.spotClearSec, f.spotClearSec, "", event("Out of TEAM M's spot")));
            rows.add(new Row(f.approachFromSec, f.approachFromSec, "", event("In TEAM M's way into its spot until "
                    + sec(f.approachUntilSec) + " s")));
            rows.add(new Row(f.outOfRearSpillSec, f.outOfRearSpillSec, "", event("Out of where the rear cell's POLLEN land")));
            rows.add(new Row(PartnerTeamRoutes.TEAM_M_FOURTH_REAR_SHOT_SEC, PartnerTeamRoutes.TEAM_M_FOURTH_REAR_SHOT_SEC,
                    "4th shot into the rear cell at the earliest (" + (f.shots + 4) + " POLLEN: no tip)", ""));
            rows.add(new Row(PartnerTeamRoutes.TEAM_M_REAR_TIP_SEC, PartnerTeamRoutes.TEAM_M_REAR_TIP_SEC,
                    "Their next " + (GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD - f.shots - 4) + " POLLEN tip the rear cell ("
                            + GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD + " in it; our robot is far away)", ""));
            rows.add(new Row(PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC, PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC,
                    "<b>Parked</b> at the corner end of the LOADING ZONE", "").deadline());
        }
        // hard deadlines (bold, tinted): the latest tip, and when our robot stops waiting for it
        rows.add(new Row(f.latestTipToTellSec, f.latestTipToTellSec, "<b>Tip COMPLETE by now</b> (the latest)", "").deadline());
        rows.add(new Row(f.giveUpSec, f.giveUpSec, "", event("No tip seen by now: we skip the shot and park")).deadline());
        if (mm) {
            rows.add(new Row(f.tipSec, f.tipSec, "HIVE tipped: the rear cell is UP", ""));
            rows.add(new Row(f.partnerParkedBySec, f.partnerParkedBySec, "<b>Parked</b> at the zone's corner end", "").deadline());
            rows.add(new Row(f.besidePartnerParkSec, f.besidePartnerParkSec, "", event("Beside MERCY MECHS' park")));
        } else if (!m2) {
            rows.add(new Row(f.tipSec, f.tipSec, "HIVE tipped: the rear cell is UP", ""));
            rows.add(new Row(PartnerTeamRoutes.COASTSIDE_CROSSING_FROM_SEC, f.partnerParkedBySec,
                    "Crossing: drives past the rear-wall end of the HIVE into our LOADING ZONE", ""));
            rows.add(new Row(f.partnerParkedBySec, f.partnerParkedBySec, "<b>Parked</b> at the zone's HIVE end", "").deadline());
            rows.add(new Row(f.inPartnerCrossingSec, f.inPartnerCrossingSec, "", event("Enters the crossing of COASTSIDE CIRCUITS")));
        }
        Collections.sort(rows, PartnerPages::compareRows);
        // the partner and our robot at the same times share one row
        for (int i = rows.size() - 1; i > 0; i--) {
            Row a = rows.get(i - 1);
            Row c = rows.get(i);
            boolean sameTime = Math.abs(a.t0 - c.t0) < 0.05 && Math.abs(a.t1 - c.t1) < 0.05;
            if (sameTime && a.ours.isEmpty() && c.partner.isEmpty()) {
                Row both = new Row(a.t0, a.t1, a.partner, c.ours);
                both.deadline = a.deadline || c.deadline;
                rows.set(i - 1, both);
                rows.remove(i);
            }
        }
        // a long timeline: a little smaller words, so the page still fits
        b.append("<h2>Timeline</h2>\n<table class=\"md timeline").append(rows.size() > DENSE_TIMELINE_ROWS ? " dense" : "")
                .append("\">\n<tr><th>Match Clock</th><th>AUTO Seconds</th><th>").append(esc(partner))
                .append("</th><th>Our Robot</th></tr>\n");
        for (Row r : rows) {
            boolean span = r.isSpan();
            b.append(r.deadline ? "<tr class=\"deadline\"><td>" : "<tr><td>")
                    .append(r.ifEarly ? "\u2013" : span ? clock(r.t0) + "\u2013" + clock(r.t1) : clock(r.t0)).append("</td><td>")
                    .append(r.ifEarly ? "only if early" : span ? sec(r.t0) + "\u2013" + sec(r.t1) : sec(r.t0)).append("</td><td>")
                    .append(r.partner).append("</td><td>").append(r.ours).append("</td></tr>\n");
        }
        b.append("</table>\n");
        String title = "Route " + n + " " + RouteStepList.printName(RouteMenuNames.of(route).split(":")[0]) + " with " + partner;
        return new Page("partner-" + (m2 ? "m2" : mm ? "m-and-ms" : "water-bears"), title, "Alliance partner", b.toString());
    }

    /** A numbered step: its number badge and its words, the words lined up after the badge when they wrap. */
    private static String step(RouteStepList.Line line, String text) {
        return "<div class=\"st\">" + badge(line) + "<span class=\"stx\">" + stepHtml(text) + "</span></div>";
    }

    /** Something that happens with no step of its own (bold, the same on both partner pages). */
    private static String event(String text) {
        return "<span class=\"ev\">" + esc(text) + "</span>";
    }

    /** One timeline row: AUTO seconds from t0 to t1, what the partner does and what our robot does (HTML). */
    private static final class Row {
        final double t0;
        final double t1;
        final String partner;
        final String ours;
        /** A hard deadline: bold and tinted. */
        boolean deadline;
        /** Our hold that is already over on plan: the times read "only if early". */
        boolean ifEarly;

        Row(double t0, double t1, String partner, String ours) {
            this.t0 = t0;
            this.t1 = t1;
            this.partner = partner;
            this.ours = ours;
        }

        Row deadline() {
            deadline = true;
            return this;
        }

        boolean isSpan() {
            return t1 - t0 >= 0.05;
        }
    }

    /** By start time; at the same start a single moment before a span, then the partner before our robot. */
    private static int compareRows(Row x, Row y) {
        int c = Double.compare(x.t0, y.t0);
        if (c != 0) {
            return c;
        }
        if (x.isSpan() != y.isSpan()) {
            return x.isSpan() ? 1 : -1;
        }
        return x.partner.isEmpty() == y.partner.isEmpty() ? 0 : x.partner.isEmpty() ? 1 : -1;
    }

    /** AUTO seconds as the match clock: 8.5 -> "2:21.5" (AUTO starts at 2:30). */
    private static String clock(double autoSec) {
        // round the AUTO time first, so clock + AUTO time is always 2:30
        double left = 150.0 - Math.round(autoSec * 10.0) / 10.0;
        int min = (int) Math.floor(left / 60.0 + 1e-9);
        double s = left - 60.0 * min;
        String ss = sec(s);
        if (s < 10.0 - 1e-9) {
            ss = "0" + ss;
        }
        return min + ":" + ss;
    }
}
