package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

import static org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.*;

/** The M^2 route for TEAM M (PartnerTeamRoutes.M2). */
final class TeamMRoute {
    private TeamMRoute() {
    }

    /** M^2 start: front on the rear wall, right edge on the center line, never over it (G304.A). */
    static final Pose2 M2_START = Pose2.ofDegrees(SEAM_3 - SIDE, SIZE - FRONT, 90.0);
    /** M^2 shot: gap (in) from the front corners to the rear wall. */
    static final double M2_SHOT_WALL_GAP_IN = AutoAimSettings.AutoShoot.WALL_CLEARANCE_IN;
    /** M^2 shooting spot: the smallest settle from the start that turns the back onto the rear cell. */
    static final Pose2 M2_SHOT = m2ShotPose();
    /** M^2 hold above the HIVE (in): 3 in or more clear of Team M's spot. */
    static final Pose2 M2_HOLD = Pose2.ofDegrees(61.0, 102.4, 90.0);
    /** M^2: the two Bezier control points (in) of the curve from the hold to the park. */
    static final double M2_BEND1_X = 24.0;
    static final double M2_BEND1_Y = 103.4;
    static final double M2_BEND2_X = 16.0;
    static final double M2_BEND2_Y = 103.4;
    /** M^2 keeps facing the rear wall until this share (0-1) of that curve, clear of the HIVE. */
    static final double M2_SQUARE_UNTIL = 0.6;
    /** M^2: the curve from this share (0-1) to the end is driven slowly. */
    static final double M2_SLIDE_FROM_SHARE = 0.8;

    /** M2_SHOT: turn the back onto the rear cell, then move only as far as the turned outline needs. */
    static Pose2 m2ShotPose() {
        AllianceField f = redField();
        CellSpec rear = f.cell(f.initialUpSide().opposite());
        Point2 aim = RouteShotGeometry.aimPoint(rear);
        Pose2 p = M2_START;
        for (int i = 0; i < 30; i++) {
            Point2 l = RouteShotGeometry.launchPoint(p);
            Pose2 aimed = new Pose2(p.x, p.y, Math.atan2(l.y - aim.y, l.x - aim.x));    // back toward the aim point
            double maxX = Double.NEGATIVE_INFINITY;
            double maxY = Double.NEGATIVE_INFINITY;
            for (int k = -4; k <= 4; k++) {    // the band in 0.5 deg steps
                Rect b = Footprint.of(new Pose2(p.x, p.y, aimed.heading + Math.toRadians(M2_AIM_BAND_DEG * k / 4.0))).bounds();
                maxX = Math.max(maxX, b.maxX);
                maxY = Math.max(maxY, b.maxY);
            }
            p = new Pose2(p.x + (SEAM_3 - AutoPlanning.Checker.SIDE_LINE_MARGIN_IN - maxX),
                    p.y + (SIZE - M2_SHOT_WALL_GAP_IN - maxY), aimed.heading);
        }
        return p;
    }

    /** A draft finds the give-up time and the volley's end-by time, then the text quotes the real numbers. */
    static AutoRoute m2() {
        RouteAnalysis draft = m2(GameRules.AUTO_DURATION_SEC, "", M2_VOLLEY, Double.NaN).analyze();
        double giveUp = m2GiveUp(draft);
        RouteAnalysis plain = m2(giveUp, "", M2_VOLLEY, Double.NaN).analyze();
        double endBy = m2VolleyEndBy(plain);
        RouteAnalysis a = m2(giveUp, "", M2_VOLLEY, endBy).analyze();
        RouteAnalysis g = a.giveUpPlan();
        RouteAnalysis.StepInfo shot = shootStep(a);
        double rearOut = m2OutBy(a);
        RouteAnalysis more = m2WithVolley(M2_VOLLEY + 1).analyze();
        double[] approach = m2ApproachQuoted(a);
        TeamMGap onPlan = teamMGap(a);
        String text = String.format(Locale.ROOT, "MADE FOR TEAM M, who tips our HIVE first (match video: fully flipped up by 2:22 on the match clock, "
                        + "8 s into AUTO). It needs Team M's tip COMPLETE by %.1f s; the latest tip that still works is %.1f s (tell Team M %.1f s at the latest: "
                        + "a little sooner, for the camera's frame timing); the robot gives up waiting at %.1f s, the latest that still has it %.0f in "
                        + "clear of Team M's spot in front of the rear FLOWER by %.1f s. "
                        + "The robot starts on the end-wall FLOWER's inside (rear wall for RED, audience wall for BLUE): front on that wall, between the FLOWER "
                        + "and the center line, its right edge on the center line (C6/D6 seam), never over it (G304.A). From its first move on it stays "
                        + "fully on our half (columns A-C for RED), %.1f in or more from the line: in "
                        + "AUTO the other half belongs to the other alliance (MAJOR FOUL). It shoots by the rear wall where it starts: one tiny settle move "
                        + "(%.1f in) takes it just off the wall and off the line, the least that lets its back turn onto the cell behind the HIVE "
                        + "(%s in from the aim point): even if the camera stops its turn %.0f deg off the aim, no corner comes closer than %.2f in to "
                        + "the wall or %.1f in to the line. The flywheel spins up while it waits for the camera to SEE "
                        + "that cell come up and stay steady. "
                        + "Then it fires %d of its 4 pre-loads into it (%.1f s to %.1f s); it stops at %.1f s at the latest, even with POLLEN left (a slow "
                        + "flywheel), so it is %.0f in clear of Team M's spot by %.1f s. WHY %d: the shooting spot is inside the spot Team M takes at 14 s; %s "
                        + "Our POLLEN and Team M's 4 go into the same empty cell, and 8 tip it: with %d, Team M's 4 make %d (no tip) and their next %d "
                        + "tip it (about 20 s) when our robot is far away. The other %d pre-loads stay in the robot for TELEOP. "
                        + "It creeps slowly (%s of full speed) down to a hold above the HIVE (between the HIVE and Team M's spot), stops gently and waits "
                        + "there until %.1f s on the route clock: "
                        + "Team M is in its spot by %.1f s, plus %.1f s to spare. It passes Team M (an 18 in robot facing the rear FLOWER, its front at the "
                        + "FLOWER plate) with %.1f in or more to spare on plan, never less than %.0f in (also with the latest tip), also while Team M "
                        + "drives in. It does NOT drive under "
                        + "the HIVE: on our half the lane between the HIVE's legs is only %.1f in wide where the legs lean in (leg to center line), "
                        + "too narrow for our %.1f in robot plus %.1f in from the leg and %.1f in from the line. Then, in one curve with no stop straight to the park, it crosses above the HIVE, right below Team M's spot, "
                        + "still square to the rear wall, and rounds the corner down the side corridor. It does not use the "
                        + "side-wall FLOWER: it still holds 2 POLLEN, and a FLOWER collect needs an empty robot. "
                        + "The end of that curve is slow (%s of full speed): it slides sideways along the side wall into the LOADING ZONE and parks only %.1f in into the zone's HIVE end (the end nearer the "
                        + "HIVE), so %.1f in of the zone stay free for Team M, who slides in at the corner end. The route ends at %.1f s. POINTS: LEAVE 3 + "
                        + "PARK 5 = %d (the partner's tip is 20 more for the alliance, not counted; the second tip with Team M's next volley, about 20 s, too). "
                        + "If the tip is not seen by %.1f s the robot skips the volley (it still holds 4), drives to the hold and goes on the same way at "
                        + "%.1f s; it ends at %.1f s. A late tip is no danger to it: it never enters the spill zone of the cell Team M tips. "
                        + "TELL TEAM M: tip, COMPLETE by %.1f s (%.1f s at the latest). Your first rear volley of 4 is fine (with our %d it makes %d), but put no 8th "
                        + "POLLEN into that cell before about %.1f s: our robot is in its spill zone until then (on plan). Our robot is between the top of "
                        + "your corridor and your spot (x up to %.0f in, y %.0f to %.0f in, RED frame) from about %.1f s (from %.1f s if it gave up waiting "
                        + "for the tip) until %.1f s: it holds between the HIVE and your spot until %.1f s, then crosses right below your spot toward "
                        + "our alliance wall and goes down the side corridor (between the HIVE and our alliance wall). Our robot starts and shoots "
                        + "from the right edge of your spot (the edge nearer the center line) and is %.0f in clear of it by %.1f s: do not come into your spot "
                        + "before %.1f s. Be fully in your spot by %.1f s, and come into it from our alliance wall's side, not straight up past the "
                        + "HIVE's corner. "
                        + "WHAT TO WATCH: set the robot's right edge ON the center line, never over it (G304.A); its left edge is then %.1f in from the "
                        + "FLOWER bracket, and the first move takes it %.1f in or more off the line; the hold and the crossing next to Team M's way "
                        + "into its spot.",
                a.partnerTipSec(), a.latestPartnerTipSec(), quotedLatestTip(a), giveUp, TEAM_M_CLEARANCE_IN, M2_SPOT_CLEAR_BY_SEC,
                AutoPlanning.Checker.SIDE_LINE_MARGIN_IN,
                M2_START.distanceTo(M2_SHOT), PartnerTipRoutes.standoffText(M2_SHOT.x, M2_SHOT.y, M2_SHOT.headingDegrees()),
                M2_AIM_BAND_DEG, M2_SHOT_WALL_GAP_IN, AutoPlanning.Checker.SIDE_LINE_MARGIN_IN,
                M2_VOLLEY, shot.startSec, shot.endSec(), endBy, TEAM_M_CLEARANCE_IN, M2_SPOT_CLEAR_BY_SEC, M2_VOLLEY, m2MoreText(more),
                M2_VOLLEY, M2_VOLLEY + 4, GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD - M2_VOLLEY - 4,
                GameRules.PRELOAD_POLLEN - M2_VOLLEY, percent(BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION),
                M2_HOLD_UNTIL_SEC, TEAM_M_AT_REAR_FLOWER_SEC, M2_SAFETY_MARGIN_SEC, floorTenth(onPlan.gapIn), TEAM_M_CLEARANCE_IN,
                ownLaneWidth(a), robotWidth(),
                AutoPlanning.Checker.HIVE_LANE_MARGIN_IN,
                AutoPlanning.Checker.SIDE_LINE_MARGIN_IN, percent(BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION), parkOverlap(M2_PARK),
                zoneFreeAbove(M2_PARK), a.totalSeconds(), a.points(),
                giveUp, M2_HOLD_UNTIL_SEC, g.totalSeconds(),
                a.partnerTipSec(), quotedLatestTip(a), M2_VOLLEY, M2_VOLLEY + 4, ceilTenth(rearOut),
                TEAM_M_APPROACH.maxX, TEAM_M_APPROACH.minY, TEAM_M_APPROACH.maxY, approach[0], approach[1],
                approach[2], M2_HOLD_UNTIL_SEC, TEAM_M_CLEARANCE_IN, ceilTenth(m2SpotClearSec(a)), M2_SPOT_CLEAR_BY_SEC, TEAM_M_AT_REAR_FLOWER_SEC,
                m2StartRoom(), AutoPlanning.Checker.SIDE_LINE_MARGIN_IN);
        return m2(giveUp, text, M2_VOLLEY, endBy);
    }

    /** What one more shot would do, for the route text. */
    static String m2MoreText(RouteAnalysis more) {
        double clear = m2SpotClearSec(more);
        if (clear > M2_SPOT_CLEAR_BY_SEC) {
            return String.format(Locale.ROOT, "with %d the volley would end at %.1f s and the robot would be %.0f in clear of Team M's spot only at "
                    + "%.1f s, after the %.1f s it must be.", M2_VOLLEY + 1, shootStep(more).endSec(), TEAM_M_CLEARANCE_IN, clear, M2_SPOT_CLEAR_BY_SEC);
        }
        return String.format(Locale.ROOT, "with %d the volley would end at %.1f s and the robot would be %.0f in clear of Team M's spot at "
                + "%.1f s, only %.1f s before the %.1f s it must be; 2 keeps more room (3 is not tried yet).", M2_VOLLEY + 1,
                shootStep(more).endSec(), TEAM_M_CLEARANCE_IN, clear, floorTenth(M2_SPOT_CLEAR_BY_SEC - clear), M2_SPOT_CLEAR_BY_SEC);
    }

    /** Latest end (s) of the volley that still clears Team M's spot in time; the runner stops it then. */
    static double m2VolleyEndBy(RouteAnalysis plan) {
        return floorTenth(shootStep(plan).endSec() + (M2_SPOT_CLEAR_BY_SEC - m2SpotClearSec(plan)));
    }

    /** Spare time (s) in M^2's give-up: the simulated volley and creep ran up to 0.2 s slow. */
    static final double M2_VOLLEY_CUSHION_SEC = 0.3;

    static double m2GiveUp(RouteAnalysis draft) {
        double confirmed = waitStep(draft).endSec();
        double safe = confirmed + (M2_SPOT_CLEAR_BY_SEC - m2SpotClearSec(draft)) - M2_VOLLEY_CUSHION_SEC;
        double giveUp = floorTenth(Math.min(safe, PartnerTipRoutes.latestGiveUp(draft)));
        return Math.max(giveUp, ceilTenth(draft.partnerTipConfirmedSec() + TIP_TEXT_MARGIN_SEC));
    }

    /** First and last route time (s) M^2 is in TEAM_M_APPROACH after the volley. */
    static double[] m2ApproachWindow(RouteAnalysis a) {
        return timesIn(a, inFrame(a, TEAM_M_APPROACH), shootStep(a).endSec() + 1e-6, timesInOwnLoadingZone(a)[0]);
    }

    /** What Team M is told (s): {from on plan, from after a give-up, until}. */
    static double[] m2ApproachQuoted(RouteAnalysis a) {
        double[] plan = m2ApproachWindow(a);
        double[] giveUp = m2ApproachWindow(a.giveUpPlan());
        return new double[] {floorTenth(plan[0]), floorTenth(giveUp[0]), ceilTenth(Math.max(plan[1], giveUp[1]))};
    }

    /** Route time (s) when the robot is last within the clearance of Team M's spot. */
    static double m2SpotClearSec(RouteAnalysis a) {
        return leaveTime(a, inFrame(a, TEAM_M_SPOT.inflate(TEAM_M_CLEARANCE_IN)));
    }

    /** Route time (s) when the robot leaves the rectangle for good (checked every 0.001 s); NaN if never in it. */
    static double leaveTime(RouteAnalysis a, Rect zone) {
        double last = timesIn(a, zone)[1];
        if (Double.isNaN(last)) {
            return last;
        }
        double inside = last;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (double t = Math.max(info.startSec, last); t <= Math.min(info.endSec(), last + 0.05) + 1e-9; t += 0.001) {
                for (Pose2 p : a.posesDuring(info, t, t)) {
                    if (Footprint.of(p).overlaps(zone)) {
                        inside = Math.max(inside, t);
                    }
                }
            }
        }
        return Math.min(inside + 0.001, last + 0.05);
    }

    /** Route time (s) when the robot is last in the rear cell's spill zone. */
    static double m2OutBy(RouteAnalysis a) {
        Rect rearSpill = a.field().spillZone(a.field().alliance(), a.field().initialUpSide().opposite());
        return timesIn(a, rearSpill)[1];
    }

    /** M^2 with another volley size and no give-up limit, to compare. */
    static AutoRoute m2WithVolley(int volley) {
        return m2(GameRules.AUTO_DURATION_SEC, "", volley, Double.NaN);
    }

    /** endBy: route time (s) the volley must end by; NaN = none. */
    private static AutoRoute m2(double giveUpSec, String description, int volley, double endBy) {
        Pose2 s = M2_START;
        Pose2 shot = M2_SHOT;
        Pose2 hold = M2_HOLD;
        AutoRoute.Builder b = AutoRoute.builder(M2)
                .partnerTipsFirst(M2_TIP_SEC)
                .title("M^2: Team M tip complete by " + PartnerTipRoutes.seconds(M2_TIP_SEC) + ", shoot " + volley + " by the end wall, "
                        + "round the HIVE on our half, park at the HIVE end of the LOADING ZONE")
                .description(description)
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees())
                    .note("Front edge ON the rear wall (the end wall: rear for RED, audience for BLUE), facing it, right edge on the center "
                            + "line (C6/D6 seam), never over it. The left edge is then " + PartnerTipRoutes.oneDecimal(m2StartRoom())
                            + " in right of the rear-wall FLOWER's bracket. The other half is the other alliance's in AUTO.")
                .driveLinear(shot.x, shot.y, shot.headingDegrees()).label("to the shot")
                    .note("A tiny settle move (" + PartnerTipRoutes.oneDecimal(s.distanceTo(shot)) + " in), turning "
                            + PartnerTipRoutes.oneDecimal(s.headingDegrees() - shot.headingDegrees()) + " deg clockwise so the back points at the "
                            + "rear cell: just enough that the robot keeps its front corners " + twoDecimals(M2_SHOT_WALL_GAP_IN)
                            + " in or more off the wall and stays " + PartnerTipRoutes.oneDecimal(AutoPlanning.Checker.SIDE_LINE_MARGIN_IN)
                            + " in or more on our half, even if the camera stops its turn " + PartnerTipRoutes.oneDecimal(M2_AIM_BAND_DEG)
                            + " deg off the aim. It shoots here, by the rear wall where it starts.")
                .waitForTip(giveUpSec).note(m2WaitNote(giveUpSec))
                .shootUp(shot.x, shot.y, shot.headingDegrees(), volley)
                    .note(volley + " POLLEN into the empty cell that came up, at once. The ball leaves "
                            + PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()) + " in from the aim point. With Team M's 4 they "
                            + "make " + (volley + 4) + " (8 tip it)." + (Double.isNaN(endBy) ? "" : " It stops at " + PartnerTipRoutes.seconds(endBy)
                            + " at the latest, even with POLLEN left (a slow flywheel), so the robot is " + PartnerTipRoutes.oneDecimal(TEAM_M_CLEARANCE_IN)
                            + " in clear of Team M's spot by " + PartnerTipRoutes.seconds(M2_SPOT_CLEAR_BY_SEC) + "."));
        if (!Double.isNaN(endBy)) {
            b.endBy(endBy);
        }
        return b.driveLinear(hold.x, hold.y, hold.headingDegrees()).speed(BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION).gentleStop()
                    .label("above the HIVE")
                    .note("Creeps slowly (" + percent(BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION) + " of full speed) straight down toward "
                            + "the HIVE, square to the rear wall again, and stops gently (it keeps " + (GameRules.PRELOAD_POLLEN - volley)
                            + " POLLEN for TELEOP) at a hold between the HIVE and Team M's spot (1 in above the HIVE keep-out, 7 in below Team "
                            + "M's robot in its spot). It is still " + PartnerTipRoutes.oneDecimal(TEAM_M_CLEARANCE_IN) + " in clear of Team M's "
                            + "spot by " + PartnerTipRoutes.seconds(M2_SPOT_CLEAR_BY_SEC) + ", also after the latest tip.")
                .waitUntil(M2_HOLD_UNTIL_SEC)
                    .note("Holds until " + PartnerTipRoutes.seconds(M2_HOLD_UNTIL_SEC) + " on the route clock (a clock time: an early robot "
                            + "still waits): Team M stands in its spot in front of the rear FLOWER by " + PartnerTipRoutes.seconds(TEAM_M_AT_REAR_FLOWER_SEC)
                            + ", plus " + PartnerTipRoutes.seconds(M2_SAFETY_MARGIN_SEC) + " to spare. Until then Team M drives up our side "
                            + "corridor and into its spot.")
                .driveLinear(M2_PARK.x, M2_PARK.y, M2_PARK.headingDegrees()).via(M2_BEND1_X, M2_BEND1_Y).via(M2_BEND2_X, M2_BEND2_Y)
                    .rotationTarget(M2_SQUARE_UNTIL, hold.headingDegrees())
                    .speedZone(M2_SLIDE_FROM_SHARE, 1.0, BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION).label("across, down the side and into the zone")
                    .note("One curve with no stop, straight to the park: sideways toward the side wall above the HIVE, still facing the rear wall, "
                            + "right below Team M's robot in its spot (Team M must be fully in it by then), then a round corner down the side corridor "
                            + "(between the HIVE and the side wall) and up along the red wall into the HIVE end of the LOADING ZONE (the end nearer the "
                            + "HIVE). It only starts its quarter turn once it is past the HIVE (rotation target), so it ends facing the red wall without a "
                            + "corner swinging into the HIVE. The last " + percent(1.0 - M2_SLIDE_FROM_SHARE) + " of the curve is slow ("
                            + percent(BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION) + " of full speed): it slides slowly into the zone. Team M slides "
                            + "in at the other end. No FLOWER: the robot still holds " + (GameRules.PRELOAD_POLLEN - volley) + " POLLEN, and a collect "
                            + "needs an empty robot.")
                .park(M2_PARK.x, M2_PARK.y, M2_PARK.headingDegrees())
                    .note(PartnerTipRoutes.parkNote(M2_PARK))
                .build();
    }

    private static String m2WaitNote(double giveUp) {
        return "Waits for the CAMERA to see the rear cell up and steady (0.5 s), never for a time; the flywheel spins up meanwhile. "
                + PartnerTipRoutes.seconds(giveUp) + " on the route clock is the give-up time: the latest tip confirm that still has the robot "
                + PartnerTipRoutes.oneDecimal(TEAM_M_CLEARANCE_IN) + " in clear of Team M's spot by " + PartnerTipRoutes.seconds(M2_SPOT_CLEAR_BY_SEC)
                + " (rounded down to a tenth). A later tip gets no volley "
                + "from us: the robot skips it and goes on to the hold and PARK.";
    }

    static String twoDecimals(double in) {
        return String.format(Locale.ROOT, "%.2f", in);
    }

    /** Room (in) at the M^2 start between the robot and the rear FLOWER's bracket. */
    static double m2StartRoom() {
        Rect bracket = redField().flowerBracket(REAR_WALL_FLOWER);
        return Footprint.of(M2_START).bounds().minX - bracket.maxX;
    }
}
