package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

import static org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.*;

/** The WATER BEARS route for COASTSIDE CIRCUITS (PartnerTeamRoutes.WATER_BEARS). */
final class WaterBearsRoute {
    private WaterBearsRoute() {
    }

    /** WATER BEARS start: front on the red wall, right edge on the A3/A4 seam. */
    static final Pose2 WATER_BEARS_START = Pose2.ofDegrees(FRONT, SEAM_3 - SIDE, 180.0);
    /** WATER BEARS: up the side corridor, then east below the rear FLOWER (in). */
    static final double WB_SIDE_X = 28.0;
    static final double WB_SIDE_Y = 100.0;
    static final double WB_ACROSS_Y = 123.0;
    /** WATER BEARS first shot (in): right of the rear FLOWER, front 1.5 in off the wall, above Coastside's crossing. */
    static final Pose2 WB_SHOT = Pose2.ofDegrees(60.5, FieldGeometry.SIZE_IN - FRONT - 1.5, 90.0);
    /** WATER BEARS: y (in) of the bend from WB_SHOT down to the rear FLOWER. */
    static final double WB_FLOWER_BEND_Y = 118.5;
    /** PATH A (under the HIVE, not in the menu): x (in) up the lane, as far as our half allows. */
    static final double PATH_A_LANE_X = SEAM_3 - SIDE - AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
    private static final double PATH_A_BELOW_Y = 36.0;
    /** PATH A: y (in) above the HIVE where the lane drive ends. */
    private static final double PATH_A_ABOVE_Y = 104.0;

    /** A draft finds the give-up time, then the text quotes the real numbers. */
    static AutoRoute waterBears() {
        AutoRoute draft = waterBears(GameRules.AUTO_DURATION_SEC, "");
        // at least 0.1 s: with very slow timing values the wait gives up at once
        double giveUp = Math.max(0.1, floorTenth(PartnerTipRoutes.latestGiveUp(draft.analyze())));
        RouteAnalysis a = waterBears(giveUp, "").analyze();
        RouteAnalysis g = a.giveUpPlan();
        RouteAnalysis.StepInfo first = shootStep(a);
        RouteAnalysis.StepInfo tip = lastShootStep(a);
        RouteAnalysis pathA = waterBearsUnderHive().analyze();
        double fallEnd = a.partnerTipSec() + GameRules.TIP_FALL_WINDOW_SEC;
        double[] early = timesIn(a, inFrame(a, COASTSIDE_CROSSING), 0.0, COASTSIDE_CROSSING_FROM_SEC);
        double backIn = coastsideCrossingAfterParkedSec(a);
        String text = String.format(Locale.ROOT, "MADE FOR COASTSIDE CIRCUITS, who shoot their pre-loads into our HIVE (by 2:25 on the match clock), tip it "
                        + "by 2:22 (8 s into AUTO), drive straight up the HIVE's middle lane, turn left and park in the LOADING ZONE across from the lane exit "
                        + "by 2:19 (11 s). It needs the partner to be done tipping by %.1f s and PARKED by %.1f s; the robot gives up waiting at %.1f s "
                        + "(for the tip). It shoots 8: its 4 pre-loads and the rear FLOWER's 4, our own tip. "
                        + "The robot starts on the side wall just inside its FLOWER (front on the wall, above the FLOWER). It goes OUTSIDE the HIVE, up the "
                        + "side corridor (between the HIVE and the side wall) and east below the end-wall FLOWER (rear wall for RED, audience wall for BLUE) "
                        + "EARLY: it crosses the strip above the HIVE where Coastside will cross from %.1f to %.1f s, long before Coastside comes (%.0f s), and "
                        + "stops right of that FLOWER with its front 1.5 in off the wall, its back edge above Coastside's crossing. It is ready at %.1f s, "
                        + "waits until the camera has SEEN the cell behind the HIVE up and steady and fires its 4 pre-loads into it (%.1f s to %.1f s; the "
                        + "cell holds no NECTAR, so 4 do not tip it). The give-up time counts to the end of AUTO, not to the %.0f s budget: a robot that "
                        + "reaches the shooting pose late, or a camera that needs longer, still gets the volley, and then it skips the FLOWER collect if that "
                        + "no longer fits, so the robot still parks. It leaves the wall no sooner than %.1f s on the route clock (Coastside must be parked by then), "
                        + "drives down and over in front of that FLOWER and " + FlowerRoutes.collectText() + " (empty, G407), goes back to the shooting pose "
                        + "beside it and fires those 4 too (%.1f s to %.1f s): the cell holds 8 and TIPS (our tip, +20). Then one curve west above the spill "
                        + "of that cell (G409) and on sideways into the zone's corner end: it parks %.1f in into the zone, %.1f in above the parked Coastside. "
                        + "It is back in Coastside's crossing only from %.1f s, after Coastside is parked. The route ends at %.1f s. POINTS: LEAVE 3 + PARK 5 "
                        + "+ our tip 20 = %d (the partner's tip is 20 more for the alliance, not counted). If the tip is not seen by %.1f s the robot skips "
                        + "the volley (it still holds 4), so it skips the FLOWER collect and the second volley too and parks (%d points, ending at %.1f s). "
                        + "If the FLOWER gives fewer than 4, the cell does not tip: 8 points. "
                        + "WHY OUTSIDE THE HIVE (user, 2026-12-05; checked again with the falling-POLLEN rule): the other way, under the HIVE on our "
                        + "half (up the lane in column C) with the same 8 shots, would end at %.1f s, %.1f s %s than this way, and it does not fit: on our half the lane between the HIVE's legs is only "
                        + "%.1f in wide where the legs lean in (leg to center line), and our %.1f in robot needs %.1f in from the leg and %.1f in from the "
                        + "line. This way has no drive under the HIVE at all. The POLLEN of the cell Coastside tips fall beside the HIVE until about "
                        + "%.1f s (G409): our robot is far from there. "
                        + "TELL COASTSIDE: tip, COMPLETE by %.1f s, and be PARKED by %.1f s (2:19), as in your video. That time is firm: our robot drives past "
                        + "your parking spot after it. Park at the zone's HIVE end, against our alliance wall, with your robot's HIVE-side edge on the "
                        + "zone's HIVE-end line, reaching no more than %.1f in into the zone: our robot parks just above you. The latest tip that still "
                        + "gets our volleys is %.1f s (tell them %.1f s), but only if Coastside is still parked by %.1f s: it only says how long our camera "
                        + "may take. WHAT TO WATCH: the early drive above the HIVE, the gap to the parked Coastside at "
                        + "the corner end, how many of the 8 land.",
                a.partnerTipSec(), COASTSIDE_PARKED_SEC, giveUp, early[0], early[1], COASTSIDE_CROSSING_FROM_SEC, waitStart(a),
                first.startSec, first.endSec(), RouteAnalysis.timeBudgetSec(), COASTSIDE_PARKED_SEC, tip.startSec, tip.endSec(),
                parkOverlap(WATER_BEARS_PARK), parkGapToCoastside(), backIn, a.totalSeconds(), a.points(), giveUp, g.points(), g.totalSeconds(),
                pathA.totalSeconds(), Math.abs(a.totalSeconds() - pathA.totalSeconds()), pathA.totalSeconds() < a.totalSeconds() ? "faster" : "slower",
                ownLaneWidth(a), robotWidth(), AutoPlanning.Checker.HIVE_LANE_MARGIN_IN, AutoPlanning.Checker.SIDE_LINE_MARGIN_IN,
                fallEnd, a.partnerTipSec(), COASTSIDE_PARKED_SEC, coastsideZoneDepth(), a.latestPartnerTipSec(), quotedLatestTip(a),
                COASTSIDE_PARKED_SEC);
        return waterBears(giveUp, text);
    }

    private static String waterBearsWaitNote(double giveUp) {
        return "Waits for the CAMERA to see the rear cell up and steady (0.5 s), never for a time; the flywheel spins up meanwhile. "
                + PartnerTipRoutes.seconds(giveUp) + " on the route clock is the give-up time: the latest that still finishes by the end of AUTO "
                + "(after a late tip the FLOWER collect is skipped if it no longer fits, so the robot still parks). A later tip gets no volley: the robot skips it, "
                + "and the FLOWER collect (it still holds 4), and goes on to PARK.";
    }

    private static AutoRoute waterBears(double giveUpSec, String description) {
        double[] rear = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 s = WATER_BEARS_START;
        Pose2 first = WB_SHOT;
        Pose2 shot = FlowerRoutes.REAR_FLOWER_SHOT;
        double bendY = FlowerRoutes.REAR_SHOT_BEND_Y;
        return AutoRoute.builder(WATER_BEARS)
                .partnerTipsFirst(WATER_BEARS_TIP_SEC)
                .title("WATER BEARS: up the side outside the HIVE early, Coastside tip complete by "
                        + PartnerTipRoutes.seconds(WATER_BEARS_TIP_SEC) + ", shoot 4, collect the end-wall FLOWER, shoot its 4 (our tip), park at the corner end")
                .description(description)
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees())
                    .note("Front edge ON the red wall, facing it, right edge ON the A3/A4 seam, just above the red-wall FLOWER (clear of its plate). "
                            + "That FLOWER is not used: the robot holds its 4 pre-loads, and a collect needs an empty robot.")
                .driveLinear(WB_SIDE_X, WB_SIDE_Y, 90.0).label("up the side")
                    .note("Off the wall and up the side corridor, outside the HIVE, turning a quarter turn while it drives so it ends facing the rear wall.")
                .driveConstant(first.x, WB_ACROSS_Y, 90.0).label("below the FLOWER")
                    .note("East below the rear FLOWER plate, long before Coastside crosses (from " + PartnerTipRoutes.seconds(COASTSIDE_CROSSING_FROM_SEC) + ").")
                .driveConstant(first.x, first.y, first.headingDegrees()).label("up to the wall")
                    .note("Straight up to the shooting spot right of the FLOWER, the front 1.5 in off the rear wall, so the back edge is above "
                            + "Coastside's crossing. The ball leaves " + PartnerTipRoutes.standoffText(first.x, first.y, first.headingDegrees())
                            + " in from the rear cell's aim point.")
                .waitForTip(giveUpSec).giveUpByAutoEnd().note(waterBearsWaitNote(giveUpSec))
                .shootUp(first.x, first.y, first.headingDegrees(), WATER_BEARS_VOLLEY)
                    .note("All 4 POLLEN into the empty cell that came up: they do not tip it (it needs 8). The FLOWER's 4 come next.")
                .waitUntil(COASTSIDE_PARKED_SEC)
                    .note("Holds until " + PartnerTipRoutes.seconds(COASTSIDE_PARKED_SEC) + " on the route clock (a clock time: on plan the robot is later "
                            + "and does not stop; after an early tip it waits): the next leg dips into Coastside's crossing, so Coastside must be parked first.")
                .driveConstant(FlowerRoutes.REAR_FLOWER_LINE_UP.x, FlowerRoutes.REAR_FLOWER_LINE_UP.y, 90.0).via(first.x, WB_FLOWER_BEND_Y)
                    .label("to the FLOWER").skippedOnGiveUp()
                    .note("Down off the wall and left to the collect spot centered in front of the rear-wall FLOWER, squaring up to the rear wall; the "
                            + "leg bends low, so the front stays below the plate until the robot is in front of the FLOWER.")
                .intakeFlower(rear[0], rear[1], GameRules.FLOWER_POLLEN).skippedOnGiveUp()
                    .note("The rear-wall FLOWER, straight ahead: the robot " + FlowerRoutes.collectText() + ".")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, FlowerRoutes.BACK_TO_SHOT_BEND_Y).via(shot.x, FlowerRoutes.BACK_TO_SHOT_BEND_Y).label("back to the shot").skippedOnGiveUp()
                    .note("Back to the shooting pose right of the FLOWER, bending low below the plate, aimed at the cell. The flywheel spins up on the way.")
                .shootUp(shot.x, shot.y, shot.headingDegrees(), GameRules.FLOWER_POLLEN)
                    .note("The FLOWER's 4 POLLEN into the same cell: with the first 4 it holds 8, so it TIPS (our tip, +20). Skipped, like the first "
                            + "volley, if the tip was never seen.")
                .driveConstant(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees()).via(shot.x, PartnerTipRoutes.EXIT_Y).via(shot.x, PartnerTipRoutes.EXIT_Y)
                    .via(SelfTipRoutes.CORRIDOR_X, PartnerTipRoutes.EXIT_Y).label("into the zone")
                    .note("One curved leg, facing the rear wall: down off the wall, west above the spill zone of the cell that just tipped (G409), "
                            + "then sideways toward the red wall, below the rear FLOWER and above the parked Coastside, into the corner end of the "
                            + "LOADING ZONE.")
                .park(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees())
                    .note(String.format(Locale.ROOT, "Parks at the corner (rear) end of the LOADING ZONE, %.1f in into it (PARK needs %.0f), "
                                    + "%.1f in off the red wall so the LEAVE is kept (QA21), %.1f in above the parked Coastside (assumed 18 in, "
                                    + "at the zone's HIVE end, reaching %.1f in into the zone).",
                            parkOverlap(WATER_BEARS_PARK), AutoPlanning.Checker.PARK_MIN_OVERLAP_IN, Footprint.of(WATER_BEARS_PARK).bounds().minX,
                            parkGapToCoastside(), coastsideZoneDepth()))
                .build();
    }

    /** PATH A, under the HIVE: timed for the route text only, not in the menu (our half's lane is too narrow). */
    static AutoRoute waterBearsUnderHive() {
        double toTheLane = waterBearsUnderHive(0.0).analyze().step(1).endSec();
        return waterBearsUnderHive(Math.max(0.0, COASTSIDE_PARKED_SEC - toTheLane));
    }

    /** PATH A leaving the start at leaveSec (0 = at once). */
    private static AutoRoute waterBearsUnderHive(double leaveSec) {
        double[] rear = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 s = WATER_BEARS_START;
        Pose2 shot = FlowerRoutes.REAR_FLOWER_SHOT;
        AutoRoute.Builder b = AutoRoute.builder(WATER_BEARS + "_under_hive")
                .partnerTipsFirst(WATER_BEARS_TIP_SEC)
                .title("PATH A (not in the menu)")
                .description("")
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees());
        if (leaveSec > 0.0) {
            b.waitUntil(leaveSec);
        }
        return b.driveLinear(PATH_A_LANE_X, PATH_A_BELOW_Y, 90.0)
                .driveConstant(PATH_A_LANE_X, PATH_A_ABOVE_Y, 90.0).allowUnderHive()
                .driveLinear(shot.x, shot.y, shot.headingDegrees())
                .waitForTip(GameRules.AUTO_DURATION_SEC)
                .shootUp(shot.x, shot.y, shot.headingDegrees(), WATER_BEARS_VOLLEY)
                .driveConstant(FlowerRoutes.REAR_FLOWER_LINE_UP.x, FlowerRoutes.REAR_FLOWER_LINE_UP.y, 90.0).via(shot.x, FlowerRoutes.REAR_SHOT_BEND_Y)
                .intakeFlower(rear[0], rear[1], GameRules.FLOWER_POLLEN)
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, FlowerRoutes.REAR_SHOT_BEND_Y)
                .shootUp(shot.x, shot.y, shot.headingDegrees(), GameRules.FLOWER_POLLEN)
                .driveConstant(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees()).via(shot.x, PartnerTipRoutes.EXIT_Y).via(shot.x, PartnerTipRoutes.EXIT_Y)
                    .via(SelfTipRoutes.CORRIDOR_X, PartnerTipRoutes.EXIT_Y)
                .park(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees())
                .build();
    }
}
