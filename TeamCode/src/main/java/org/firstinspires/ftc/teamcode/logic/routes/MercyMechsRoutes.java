package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

import static org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.*;

/** The two routes for TEAM 18233, MERCY MECHS: M&Ms (they tip first) and M&Ms FIRST (we tip first). */
final class MercyMechsRoutes {
    private MercyMechsRoutes() {
    }

    /** M&Ms start: the B6 rear-wall start of the partner FLOWER route. */
    static final Pose2 MM_START = FlowerRoutes.B6_START;
    /** M&Ms shooting spot for both volleys. */
    static final Pose2 MM_SHOT = FlowerRoutes.REAR_FLOWER_SHOT;
    /** M&Ms: x (in) down the side corridor, 4 in from 18233's parked robot. */
    static final double MM_CORRIDOR_X = 31.0;
    /** M&Ms FIRST park: the zone's HIVE end, facing the wall. */
    static final Pose2 MMF_PARK = ParkPoses.LOW_FACING_WALL;
    /** M&Ms FIRST: the curve up the wall reaches the park's x by about this y (in). */
    static final double MMF_WALL_BY_Y = 70.0;

    /** Drafts find the switch and give-up times, then the text quotes the real numbers. */
    static AutoRoute mAndMs() {
        // the steps after the wait do not depend on the tip time
        RouteAnalysis draft = mAndMs(GameRules.AUTO_DURATION_SEC, Double.NaN, FlowerRoutes.anchorTipDoneSec(), "").analyze();
        double switchSec = PartnerTipRoutes.switchSec(draft);
        double tipSec = PartnerTipRoutes.plannedPartnerTipSec(switchSec - draft.tipSettleSec(), draft);
        RouteAnalysis late = mAndMs(GameRules.AUTO_DURATION_SEC, switchSec, tipSec, "").analyze().latePlan();
        double giveUp = Math.max(floorTenth(PartnerTipRoutes.latestGiveUp(late)), switchSec + 0.1);
        RouteAnalysis a = mAndMs(giveUp, switchSec, tipSec, "").analyze();
        RouteAnalysis l = a.latePlan();
        RouteAnalysis g = a.giveUpPlan();
        RouteAnalysis.StepInfo first = shootStep(a);
        RouteAnalysis.StepInfo tip = lastShootStep(a);
        RouteAnalysis.StepInfo collect = firstStep(a, Step.Intake.class);
        String text = String.format(Locale.ROOT, "MADE FOR MERCY MECHS, who now tips our HIVE FIRST (2026-12-14). Their robot runs on timers only "
                        + "(no camera, no failsafes); ours shoots SECOND and waits for its camera, so it adapts to their timing. MERCY MECHS' autos are like ours, "
                        + "so it assumes MERCY MECHS' tip is COMPLETE at %.1f s (its tipping POLLEN out by about %.1f s; times for MERCY MECHS are when the tip is "
                        + "complete); the latest tip that still works is %.1f s (tell MERCY MECHS %.1f s at the latest); the robot gives up waiting at %.1f s. %s "
                        + "The robot starts on the rear wall, left of the rear-wall FLOWER (the same start as the partner FLOWER route), far from MERCY MECHS' "
                        + "shooting spot at the audience end. It drives below the FLOWER to the shooting spot beside it and waits until the camera has SEEN "
                        + "the rear cell come up and stay steady (MERCY MECHS' tip). Then it fires its 4 pre-loads into it (%.1f s to %.1f s; the cell holds no "
                        + "NECTAR, so 4 do not tip it), collects the rear-wall FLOWER with the shovel, now empty (%.1f s to %.1f s), drives "
                        + "back to the shooting spot and fires the 4 FLOWER POLLEN into the same cell (%.1f s to %.1f s): 8 tip it, OUR tip, the "
                        + "alliance's second. Then it drives off the rear wall, across above the HIVE (out of the spill zone of the cell that just tipped, "
                        + "G409) and down the side corridor, never closer than %.1f in to MERCY MECHS' parked robot, and slides into the zone's HIVE end. "
                        + "The route ends at %.1f s, holding nothing. POINTS (ours): LEAVE 3 + PARK 5 + our tip 20 if all 8 land = %d. %s A tip seen after "
                        + "%.1f s is decided at the FLOWER collect: the full plan if it still fits there, else the LATE branch: the first volley and the "
                        + "collect, then on to the park holding the FLOWER's 4 (%d points), ending "
                        + "%.1f s after the tip is seen. If the tip is not "
                        + "seen by %.1f s the robot skips both volleys and the FLOWER (it still holds 4, G407) and parks; it ends at %.1f s. "
                        + "TELL MERCY MECHS (NEEDS MERCY MECHS' OK, all new): tip our HIVE, complete by %.1f s (%.1f s at the latest), shooting from the audience end; keep out "
                        + "of the rear part of our half (above the HIVE) more than %.0f in out from our alliance wall: our robot is there from the start until it parks. Park at the zone's CORNER end "
                        + "(the rear end), against our alliance wall: your robot no more than %.0f in out from the wall, its audience-side edge %.1f in or "
                        + "more above the zone's HIVE-end line. Come in along our alliance wall (no more than %.0f in out) and be PARKED by %.1f s: our robot "
                        + "comes down the side corridor beside your park from about %.1f s and slides into the zone's HIVE end below your park, across your "
                        + "way in, never before %.1f s. The GARDEN and the side-wall FLOWER are yours. WHAT TO WATCH: the wait ends when MERCY MECHS' tip is seen "
                        + "(not by a timer), all 8 into the rear cell, the FLOWER collected empty, the gap to MERCY MECHS' parked robot.",
                a.partnerTipSec(), a.partnerTipSec() - BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC, a.latestPartnerTipSec(), quotedLatestTip(a), giveUp,
                PartnerTipRoutes.anchorPartnerText(a.latestPartnerTipSec(), "makes the robot give up and park holding 4 (8 points)"),
                first.startSec, first.endSec(), collect.startSec,
                collect.endSec(), tip.startSec, tip.endSec(), floorTenth(t18233Gap(a)), a.totalSeconds(), a.points(), FlowerRoutes.headRefText(a),
                switchSec, l.points(), l.totalSeconds() - firstStep(l, Step.WaitForTip.class).endSec(), giveUp, g.totalSeconds(), a.partnerTipSec(), quotedLatestTip(a), T18233_WAY.maxX, T18233_PARKED.maxX,
                T18233_PARKED.minY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN, T18233_ROBOT_IN, T18233_PARKED_BY_SEC,
                floorTenth(a.step(firstStep(a, Step.Wait.class).index - 1).startSec), MM_HOLD_UNTIL_SEC);
        return mAndMs(giveUp, switchSec, tipSec, text);
    }

    private static AutoRoute mAndMs(double giveUpSec, double switchSec, double tipSec, String description) {
        double[] rear = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 s = MM_START;
        Pose2 shot = MM_SHOT;
        Pose2 lineUp = FlowerRoutes.REAR_FLOWER_LINE_UP;
        double bendY = FlowerRoutes.REAR_SHOT_BEND_Y;
        // the title quotes the latest tip that still gets the full plan
        double byTip = (Double.isNaN(switchSec) ? giveUpSec : switchSec) - AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
        AutoRoute.Builder b = AutoRoute.builder(M_AND_MS)
                .partnerTipsFirst(tipSec)
                .title("M&Ms: MERCY MECHS tip complete by " + PartnerTipRoutes.seconds(byTip)
                        + ", shoot 4, collect the FLOWER behind the cell, "
                        + "shoot its 4 (our tip), park at the HIVE end of the zone")
                .description(description)
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees())
                    .note("Front edge ON the rear wall, facing it, the robot's left edge on the A6/B6 seam, left of the rear-wall FLOWER, far from MERCY MECHS "
                            + "at the audience end.")
                .driveConstant(s.x, lineUp.y, s.headingDegrees()).label("off the wall")
                    .note("Straight away from the wall, keeping the heading, so the front leaves the FLOWER's side before the robot goes east.")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, bendY).via(shot.x, bendY).label("below the FLOWER")
                    .note("East below the FLOWER plate to the shooting spot beside the FLOWER. The ball leaves "
                            + PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()) + " in from the rear cell's aim point, inside the "
                            + "range band, so both volleys shoot from here.")
                .waitForTip(giveUpSec).giveUpByAutoEnd()
                    .note("Waits for the CAMERA to see the rear cell up and steady (MERCY MECHS' tip), never for a time. " + PartnerTipRoutes.seconds(giveUpSec)
                            + " on the route clock is the give-up time, the latest the rest of the route allows (rounded down to a tenth): a later "
                            + "tip gets no volley from us, the robot skips both volleys and the FLOWER (it still holds 4, G407) and parks."
                            + (Double.isNaN(switchSec) ? "" : " A tip seen after " + PartnerTipRoutes.seconds(switchSec)
                            + " is decided at the FLOWER collect: the full plan if it still fits there, else the LATE branch: the first volley and the "
                            + "collect, then on to the park (the second volley would not finish in time)."));
        if (!Double.isNaN(switchSec)) {
            b.lateAfter(switchSec);
        }
        return b.shootUp(shot.x, shot.y, shot.headingDegrees(), GameRules.PRELOAD_POLLEN)
                    .note("The 4 pre-loads into the empty cell that came up: they do not tip it (it needs 8).")
                .driveConstant(lineUp.x, lineUp.y, 90.0).via(shot.x, bendY).via(shot.x, bendY).label("to the FLOWER")
                    .note("Down and left from the shooting spot to the collect spot centered in front of the rear-wall FLOWER; the leg bends low, "
                            + "so the front stays below the plate until the robot is in front of the FLOWER.")
                .intakeFlower(rear[0], rear[1], GameRules.FLOWER_POLLEN)
                    .note("The rear-wall FLOWER, now empty: the robot " + FlowerRoutes.collectText() + ".")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, FlowerRoutes.BACK_TO_SHOT_BEND_Y).via(shot.x, FlowerRoutes.BACK_TO_SHOT_BEND_Y).label("back to the shot").fullPlanOnly()
                    .note("FULL PLAN ONLY. Back to the shooting spot beside the FLOWER, bending low below the plate, holding the 4 FLOWER POLLEN.")
                .shootUp(shot.x, shot.y, shot.headingDegrees(), GameRules.FLOWER_POLLEN).fullPlanOnly()
                    .note("FULL PLAN ONLY. The 4 FLOWER POLLEN into the same cell: with the first 4 it holds 8 and tips (+20, OUR tip, the alliance's second). "
                            + "Skipped, like the first volley, if MERCY MECHS' tip was never seen.")
                // the stop above the HIVE stays: one curve reaches the spill zone before the tip's POLLEN are down (G409)
                .driveConstant(MM_CORRIDOR_X, PartnerTipRoutes.EXIT_Y, shot.headingDegrees()).via(shot.x, PartnerTipRoutes.EXIT_Y).via(shot.x, PartnerTipRoutes.EXIT_Y)
                    .label("above the HIVE")
                    .note("One curve, still facing the rear wall: first straight away from the rear wall, then west below the FLOWER plate and above the "
                            + "spill zone of the cell that just tipped (G409), to the side corridor.")
                .driveConstant(MM_CORRIDOR_X, MM_PARK.y, MM_PARK.headingDegrees()).label("down the side corridor")
                    .note("Straight down the side corridor, still facing the rear wall (no turn, so no corner swings toward MERCY MECHS), past MERCY MECHS' "
                            + "parked robot, to just below the zone's HIVE-end line, still clear of MERCY MECHS' way in along the red wall.")
                .waitUntil(MM_HOLD_UNTIL_SEC)
                    .note("Holds until " + PartnerTipRoutes.seconds(MM_HOLD_UNTIL_SEC) + " on the route clock (a clock time: on plan the robot "
                            + "is later and does not stop; after a give-up it waits): MERCY MECHS must be parked by " + PartnerTipRoutes.seconds(T18233_PARKED_BY_SEC)
                            + ", plus " + PartnerTipRoutes.seconds(T18233_SAFETY_MARGIN_SEC) + " to spare. The slide into the zone crosses its way in.")
                .driveConstant(MM_PARK.x, MM_PARK.y, MM_PARK.headingDegrees()).label("into the zone")
                    .note("Sideways toward the red wall into the zone's HIVE end, below MERCY MECHS' parked robot.")
                .park(MM_PARK.x, MM_PARK.y, MM_PARK.headingDegrees())
                    .note(String.format(Locale.ROOT, "Parks at the HIVE (audience) end of the LOADING ZONE, facing the rear wall, %.1f in into it (PARK "
                                    + "needs %.0f), %.1f in off the red wall so the LEAVE is kept (QA21), %.1f in below MERCY MECHS' parked robot at the corner end.",
                            parkOverlap(MM_PARK), AutoPlanning.Checker.PARK_MIN_OVERLAP_IN, Footprint.of(MM_PARK).bounds().minX,
                            T18233_PARKED.minY - Footprint.of(MM_PARK).bounds().maxY))
                .build();
    }

    /** Route 8 with the tips flipped. Their robot cannot react, so the brief gives a fixed earliest time to fire. */
    static AutoRoute mAndMsFirst() {
        RouteAnalysis a = mAndMsFirst("").analyze();
        RouteAnalysis.StepInfo volley = shootStep(a);
        RouteAnalysis.StepInfo collect = firstStep(a, Step.Intake.class);
        double tipDone = a.lastTipCompleteSec();
        double zoneY = FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
        String text = String.format(Locale.ROOT, "MADE FOR MERCY MECHS, ROUTE 8 WITH THE TIPS FLIPPED (2026-12-18): WE shoot the FIRST tip and MERCY MECHS "
                        + "shoot the SECOND. Our robot starts at the audience anchor (tile C1, front on the audience wall) and fires its 4 pre-loads at once "
                        + "into the UP cell (%.1f s to %.1f s): its 3 NECTAR make 3 or 4 POLLEN tip the HIVE (+20, the first tip); the tip is COMPLETE at "
                        + "%.1f s on the plan. Then it collects our side-wall FLOWER (%.1f s to %.1f s), drives up along our alliance wall and parks at the "
                        + "zone's HIVE end facing the wall at %.1f s (route 8's park end), holding the FLOWER's 4 for TELEOP. It does NOT bank them in the "
                        + "rear cell: with ours in it, MERCY MECHS' first 4 would tip it and their second 4 would hit a DOWN cell (G417). POINTS (ours): "
                        + "LEAVE 3 + PARK 5 + the first tip 20 = %d; with MERCY MECHS' second tip, LEAVE and PARK the alliance has two tips, two LEAVEs and "
                        + "two PARKs. Our robot never goes more than %.1f in into the zone, never enters the rear part of our half and never enters the rear "
                        + "cell's spill zone, so MERCY MECHS' second tip has NO latest time from our side (only the end of AUTO). BRIEF FOR MERCY MECHS "
                        + "(their robot runs on timers and cannot react; NEEDS MERCY MECHS' OK): start on the rear wall left of the rear FLOWER (route 8's "
                        + "start for our robot); do NOT fire into the rear cell before %.1f s on the AUTO clock (our tip is complete at %.1f s on the plan, "
                        + "plus %.1f s to spare: before that the rear cell is not yet up); then your 4 pre-loads into the rear cell, the rear FLOWER, its 4 "
                        + "into the same cell (8 tip it, the second tip). Stay in the rear part of our half (above the HIVE) all AUTO: the GARDEN, the "
                        + "side-wall FLOWER, tile C1 and our alliance wall up to the zone's HIVE end are ours. Park at the zone's CORNER end (route 8's "
                        + "park for MERCY MECHS), against our alliance wall, no more than %.0f in out from it, your audience-side edge %.1f in or more into "
                        + "the zone (%.1f in above our parked robot). If our first volley does not tip the HIVE, the rear cell stays DOWN and your timer "
                        + "would shoot a DOWN cell (G417): watch our volley, and if it misses, stop your auto. WHAT TO WATCH: our first volley tips the "
                        + "HIVE before MERCY MECHS fire, the FLOWER collect, the gap between the two parked robots.",
                volley.startSec, volley.endSec(), tipDone, collect.startSec, collect.endSec(), a.totalSeconds(), a.points(),
                mmfTopY(a) - zoneY, mmfRearVolleyFromSec(a), tipDone, T18233_SAFETY_MARGIN_SEC, T18233_ROBOT_IN, T18233_PARKED.minY - zoneY,
                floorTenth(t18233Gap(a)));
        return mAndMsFirst(text);
    }

    private static AutoRoute mAndMsFirst(String description) {
        Pose2 s = SelfTipRoutes.ANCHOR_START;
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[FlowerRoutes.RED_WALL_FLOWER];
        Pose2 lineUp = FlowerRoutes.RED_FLOWER_LINE_UP;
        Pose2 park = MMF_PARK;
        AutoRoute.Builder b = SelfTipRoutes.firstVolley(SelfTipRoutes.opening(M_AND_MS_FIRST, s,
                "M&Ms FIRST: we tip first (shoot 4), collect our side-wall FLOWER and park; MERCY MECHS shoot the second tip",
                description,
                "Front edge ON the audience wall, facing it, centered on tile C1: the anchor start, a shooting pose, so the first volley needs no drive."), s);
        return b.driveLinear(lineUp.x, lineUp.y, lineUp.headingDegrees()).via(FlowerRoutes.RED_FLOWER_BEND_X, FlowerRoutes.RED_FLOWER_BEND_Y)
                        .rotationTarget(FlowerRoutes.RED_FLOWER_TURN_AT, s.headingDegrees()).label("to the FLOWER")
                    .note("Off the audience wall and up beside the red wall to the collect spot centered in front of the red-wall FLOWER, turning a "
                            + "quarter turn on the way, so it arrives facing the red wall with no stop to turn (route 1's leg).")
                .intakeFlower(flower[0], flower[1], GameRules.FLOWER_POLLEN)
                    .note("Our side-wall FLOWER, straight ahead: the robot " + FlowerRoutes.collectText() + ". It keeps the 4 for TELEOP: no volley in "
                            + "this route after the first (the rear cell is MERCY MECHS' second tip).")
                .driveConstant(park.x, park.y, park.headingDegrees()).via(park.x, MMF_WALL_BY_Y).via(park.x, MMF_WALL_BY_Y).label("up the wall")
                    .note("Back off the FLOWER and up along our alliance wall, still facing it, to the zone's HIVE end; it stays below MERCY MECHS' "
                            + "park and out of the rear part of our half.")
                .park(park.x, park.y, park.headingDegrees())
                    .note(String.format(Locale.ROOT, "Parks at the HIVE (audience) end of the LOADING ZONE, facing our alliance wall, %.1f in into the zone "
                                    + "(PARK needs %.0f), the wedge tips %.1f in off the wall so the LEAVE is kept (QA21). MERCY MECHS park above, at the "
                                    + "corner end.",
                            parkOverlap(park), AutoPlanning.Checker.PARK_MIN_OVERLAP_IN, park.x - FRONT))
                .build();
    }}
