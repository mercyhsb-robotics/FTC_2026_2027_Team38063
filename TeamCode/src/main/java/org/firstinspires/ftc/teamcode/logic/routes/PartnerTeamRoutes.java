package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Routes made for one partner team each (menu group PARTNER TEAMS, at the end of the menu). The partner tips the HIVE first,
 * we shoot into the cell that comes up and release our FLOWERs (the robot takes no POLLEN). No HIDE twins: the user gave the exact
 * endings. Partner times come from the user's match videos (2026-12-05; match clock 2:30 counts down, AUTO time = 150 s - clock).
 * RED frame (BLUE is the half turn). Run {@code tools/render-autos.sh} after a change.
 */
public final class PartnerTeamRoutes {
    /** M^2 (for TEAM M): move to the top of the HIVE lane, wait for their tip, shoot 3, under the HIVE, red-wall FLOWER, park at the zone's HIVE end. */
    public static final String M2 = "team_m2";
    /** WATER BEARS (for COASTSIDE CIRCUITS): red-wall FLOWER, outside the HIVE, wait, shoot 4, rear FLOWER, park at the zone's corner end. */
    public static final String WATER_BEARS = "team_water_bears";

    // ---- partner timelines (s of AUTO, from the user's match videos) ----

    /** TEAM M: the HIVE is fully flipped up by 2:22 (8 s). */
    public static final double M2_TIP_SEC = 8.0;
    /** TEAM M's first-tip volley into the audience cell ends by about 2:25 (5 s). */
    public static final double TEAM_M_FIRST_VOLLEY_END_SEC = 5.0;
    /** TEAM M drives up our side corridor (between the HIVE and the red wall) from about 8.5 s ... */
    public static final double TEAM_M_CORRIDOR_FROM_SEC = 8.5;
    /** ... to about 12.5 s. */
    public static final double TEAM_M_CORRIDOR_TO_SEC = 12.5;
    /** TEAM M's 8th POLLEN tips the rear cell at about 2:10 (20 s), when our robot is far away. */
    public static final double TEAM_M_REAR_TIP_SEC = 20.0;
    /** TEAM M is parked at the corner end of the LOADING ZONE by 2:05 (25 s). */
    public static final double TEAM_M_PARKED_BY_SEC = 25.0;
    /** TEAM M stands in front of the rear-wall FLOWER, ready to shoot, by 2:16 (14 s). */
    public static final double TEAM_M_AT_REAR_FLOWER_SEC = 14.0;
    /** TEAM M's earliest 4th rear shot (s): arrive 14.0, first shot 14.5, one every 0.5 s. With our 4 it would be the 8th POLLEN. */
    public static final double TEAM_M_FOURTH_REAR_SHOT_SEC = 16.0;
    /** How much sooner (s) than that our robot must be out from under the HIVE and out of its spill zone. */
    public static final double M2_SAFETY_MARGIN_SEC = 0.5;
    /** The time (s) the M^2 robot must be out from under the HIVE and its spill zone by. */
    public static final double M2_SAFE_BY_SEC = TEAM_M_FOURTH_REAR_SHOT_SEC - M2_SAFETY_MARGIN_SEC;
    /**
     * M^2 volley: 3 of the 4 pre-loads. Our 3 + Team M's first 4 = 7 do not tip the rear cell; their next POLLEN (about 20 s) tips it
     * when our robot is far away. With 4, Team M's 4th rear shot would tip it about 0.5 s after our robot leaves the HIVE (see the text).
     */
    public static final int M2_VOLLEY = 3;

    /** COASTSIDE CIRCUITS: our HIVE has tipped by 2:22 (8 s). */
    public static final double WATER_BEARS_TIP_SEC = 8.0;
    /** COASTSIDE crosses from the top of the HIVE lane into the LOADING ZONE from about 9 s ... */
    public static final double COASTSIDE_CROSSING_FROM_SEC = 9.0;
    /** ... and is parked by 2:19 (11 s). */
    public static final double COASTSIDE_PARKED_SEC = 11.0;
    /** WATER BEARS volley: all 4 pre-loads (decision 27). */
    public static final int WATER_BEARS_VOLLEY = 4;

    /**
     * The latest partner tip the text promises is this much (s) before the real limit: the camera sees the first UP frame a little
     * after the tip, so a tip right at the limit can miss the give-up time.
     */
    public static final double TIP_TEXT_MARGIN_SEC = 0.3;

    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double SIDE = BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final double CENTER = FieldGeometry.CENTER_IN;
    /** Tile seam 3 (in): the center line in x, and the A3/A4 row seam in y. */
    private static final double SEAM_3 = TileGrid.seamIn(3);

    /** FLOWER indexes in {@code FieldGeometry.FLOWER_CENTERS_IN}: the red-wall one and the rear-wall one (both ours). */
    static final int RED_WALL_FLOWER = 0;
    static final int REAR_WALL_FLOWER = 1;

    // ---- partner places on the field (RED frame, in) ----

    /** TEAM M's shooting spot in front of the rear-wall FLOWER (x 38-56): the M^2 robot keeps out of x < 57 there. */
    public static final Rect TEAM_M_SPOT = new Rect(38.0, 57.0, 120.0, SIZE);
    /** TEAM M's way up our side: between the HIVE and the red wall, from the top of the GARDEN tiles to the zone's audience end. */
    public static final Rect TEAM_M_CORRIDOR = new Rect(0.0, CENTER - FieldGeometry.HIVE_FRAME_WIDTH_X_IN / 2.0, TileGrid.seamIn(1),
            FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN);
    /**
     * COASTSIDE's crossing from the top of the HIVE lane into the zone, about 9 to 11 s: our half, from the HIVE frame's top edge
     * (y 90.1: Coastside may turn as soon as it is clear of the frame) to y 120.
     */
    public static final Rect COASTSIDE_CROSSING = new Rect(0.0, CENTER, redField().hiveFrame().maxY, 120.0);
    /**
     * COASTSIDE parked (assumed): an 18 x 18 in robot against the red wall at the zone's HIVE end, its HIVE-side edge 0.4 in into
     * the zone, so it reaches 18.4 in into the zone (top edge y 113).
     */
    public static final Rect COASTSIDE_PARKED = new Rect(0.0, 18.0, 95.0, 113.0);

    /** M^2 start: front ON the rear wall, facing it, right edge ON the C6/D6 seam (the center line). */
    static final Pose2 M2_START = Pose2.ofDegrees(SEAM_3 - SIDE, SIZE - FRONT, 90.0);
    /** WATER BEARS start: front ON the red wall, facing it, right edge ON the A3/A4 seam, above the red-wall FLOWER. */
    static final Pose2 WATER_BEARS_START = Pose2.ofDegrees(FRONT, SEAM_3 - SIDE, 180.0);

    /** LEFT wheel at the red-wall FLOWER: the robot stands above it, so the wheel slides toward the audience wall (the GARDEN). */
    static final FlowerPress RED_PRESS = press(RED_WALL_FLOWER);
    /** LEFT wheel at the rear FLOWER: the robot stands right of it, so the wheel slides toward the red wall (the LOADING ZONE). */
    static final FlowerPress REAR_PRESS = press(REAR_WALL_FLOWER);

    /**
     * M^2 shooting spot at the top of the HIVE lane: center 3.2 in left of the center line, back pointed at the rear cell (76 deg),
     * 33 in from its aim point. The whole robot stays right of x 57 above y 120, out of Team M's spot.
     */
    static final Pose2 M2_SHOT = Pose2.ofDegrees(67.5, 125.0, 76.0);
    /** M^2: where the straight drive down the HIVE lane ends (in), below the HIVE. The center stays on our half. */
    static final double M2_LANE_END_X = 66.0;
    static final double M2_LANE_END_Y = 38.0;
    /** M^2: the bend point (in) of the curve from below the HIVE to the red-wall FLOWER (the path bends toward it). */
    private static final double M2_BEND_X = 35.0;
    private static final double M2_BEND_Y = 25.0;
    /** WATER BEARS: the bend point (in) of the short curve from the start to the red-wall FLOWER line-up. */
    private static final double WB_START_BEND_X = 16.0;
    private static final double WB_START_BEND_Y = 62.0;
    /**
     * WATER BEARS hold spot (in, facing the rear wall) in the side corridor: the front 3 in below the HIVE frame's top edge (y 90.1,
     * the lowest Coastside can cross), the right side clear of the spill zone of the cell Coastside tips (x 41.4) and the HIVE.
     */
    static final Pose2 WB_HOLD = Pose2.ofDegrees(32.0, 78.0, 90.0);
    /** WATER BEARS: the bend point (in) of the curve from the hold spot past the parked Coastside to the rear FLOWER. */
    private static final double WB_TO_SHOT_BEND_X = 30.0;
    private static final double WB_TO_SHOT_BEND_Y = 122.0;
    /** PATH A (under the HIVE, not used): the two bend points (in) of its one curve: down past the HIVE's corner, up the lane. */
    private static final double PATH_A_BEND_1_X = 58.0;
    private static final double PATH_A_BEND_1_Y = 0.0;
    private static final double PATH_A_BEND_2_X = 81.5;
    private static final double PATH_A_BEND_2_Y = 51.0;
    /** PATH A: the shortest hold (s, in 0.1 s steps) at the red-wall FLOWER that keeps its curve out of the spill zone (G409). */
    static final double PATH_A_LEGAL_HOLD_SEC = 1.7;

    /** M^2 park overlap (in): as little as PARK allows with a 0.5 in margin, so Team M keeps most of the zone. */
    static final double M2_PARK_OVERLAP_IN = AutoPlanning.Checker.PARK_MIN_OVERLAP_IN + 0.5;
    /** M^2 park: facing the red wall at the zone's HIVE end, the intake 3.4 in off the wall (LEAVE needs 1.5). */
    static final Pose2 M2_PARK = Pose2.ofDegrees(ParkPoses.LOW_FACING_WALL.x,
            FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN - SIDE + M2_PARK_OVERLAP_IN, 180.0);
    /** WATER BEARS park overlap (in): just over what PARK needs, so the robot stays as far above the parked Coastside as it can. */
    static final double WATER_BEARS_PARK_OVERLAP_IN = AutoPlanning.Checker.PARK_MIN_OVERLAP_IN + 0.1;
    /** WATER BEARS park: facing the rear wall at the zone's corner end, 3.9 in off the red wall (LEAVE needs 1.5). */
    static final Pose2 WATER_BEARS_PARK = Pose2.ofDegrees(ParkPoses.LOW_FACING_FIELD.x + 0.8,
            FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - WATER_BEARS_PARK_OVERLAP_IN + REAR, 90.0);

    private PartnerTeamRoutes() {
    }

    /** The release plan of the LEFT wheel at one of our FLOWERs (RED frame). */
    private static FlowerPress press(int flower) {
        return FlowerPress.plan(redField(), flower, IntakeWheel.LEFT, GameRules.FLOWER_POLLEN);
    }

    private static AllianceField redField() {
        return new AllianceField(new FieldModel(), Alliance.RED);
    }

    /** Both routes, written for RED (BLUE is the half turn), M^2 first. */
    public static List<AutoRoute> routes() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(m2());
        routes.add(waterBears());
        return routes;
    }

    // ---- M^2 (TEAM M) ----

    /**
     * Built in passes: a draft finds the give-up time (the latest tip confirm that still has the robot out from under the HIVE by
     * {@link #M2_SAFE_BY_SEC}, and inside the time budget), then the text quotes the real numbers.
     */
    private static AutoRoute m2() {
        RouteAnalysis draft = m2(GameRules.AUTO_DURATION_SEC, "", M2_VOLLEY).analyze();
        double giveUp = m2GiveUp(draft);
        RouteAnalysis plain = m2(giveUp, "", M2_VOLLEY).analyze();
        double holdUntil = m2HoldUntil(plain);
        double endBy = m2VolleyEndBy(plain);
        RouteAnalysis a = m2(giveUp, "", M2_VOLLEY, holdUntil, endBy).analyze();
        RouteAnalysis g = a.giveUpPlan();
        double[] underLate = underHiveWindow(g);
        RouteAnalysis four = m2WithVolley(4).analyze();
        RouteAnalysis.StepInfo shot = shootStep(a);
        double[] lane = laneDriveWindow(a);
        double outBy = m2OutBy(a);
        double outBy4 = m2OutBy(four);
        // a late first tip: the robot gave up and is already on its way under the HIVE
        double noLateTipUntil = ceilTenth(unsafeTipWindow(g, a.field().initialUpSide())[1]);
        String text = String.format(Locale.ROOT, "MADE FOR TEAM M, who tips our HIVE first (match video: fully flipped up by 2:22 on the match clock, "
                        + "8 s into AUTO). It needs Team M to tip by %.1f s; the latest tip that still works is %.1f s (tell Team M %.1f s at the latest: "
                        + "a little sooner, for the camera's frame timing); the robot gives up waiting at %.1f s, the latest that still has it out from "
                        + "under the HIVE by %.1f s. "
                        + "The robot starts on the end-wall FLOWER's inside (rear wall for RED, audience wall for BLUE): front on that wall, between the FLOWER "
                        + "and the center line. While Team M shoots, one short move takes it to a shooting spot at the top of the HIVE's middle lane, "
                        + "%s in from the aim point of the cell behind the HIVE, the whole robot clear of the spot in front of the FLOWER that Team M "
                        + "takes at about 14 s. The flywheel spins up while it waits for the camera to SEE that cell come up and stay steady. "
                        + "Then it fires %d of its 4 pre-loads into it (%.1f s to %.1f s); it stops at %.1f s at the latest, even with POLLEN left (a slow "
                        + "flywheel), so it is still out from under the HIVE by %.1f s. WHY %d: our POLLEN and Team M's 4 go into the same empty cell, and "
                        + "8 tip it. With all 4, Team M's 4th shot (earliest about %.1f s) would tip it only %.1f s after our robot is out from under the HIVE "
                        + "(%.1f s): less than the %.1f s margin, with nothing left for a late tip or the camera's frame timing. With %d, Team M's 4 make %d (no tip) and their next POLLEN "
                        + "tips it (about 20 s) when our robot is far away. The last pre-load stays in the robot for TELEOP. "
                        + "Then it drives straight back down through the middle of the HIVE (the open lane between its feet; that drive runs %.1f s to %.1f s) "
                        + "and is out from under the HIVE and its spill zone by %.1f s, %.1f s before Team M's 4th shot. It curves round to the side-wall "
                        + "FLOWER (it reaches the side corridor at %.1f s, after Team M has driven up it, by about 14 s) and releases its 4 POLLEN toward the "
                        + "GARDEN (the LEFT wheel slides along the wall toward the GARDEN; the robot takes none). "
                        + "Last it slides sideways along the side wall into the LOADING ZONE and parks only %.1f in into the zone's HIVE end (the end nearer the "
                        + "HIVE), so %.1f in of the zone stay free for Team M, who slides in at the corner end. The route ends at %.1f s. POINTS: LEAVE 3 + "
                        + "PARK 5 = %d (the partner's tip is 20 more for the alliance, not counted). "
                        + "If the tip is not seen by %.1f s the robot skips the volley (it still holds 4) and holds at the top of the lane until %.1f s: a "
                        + "tip that finished just before the give-up has then stopped spilling where the robot drives, and Team M has driven up the side "
                        + "corridor. Then it drives down under the HIVE (under it %.1f s to %.1f s), releases the FLOWER and parks; it reaches the side "
                        + "corridor at about %.1f s, after Team M. "
                        + "TELL TEAM M: tip by %.1f s (%.1f s at the latest). Your first rear volley of 4 is fine (with our %d it makes %d), but put no 8th POLLEN into that cell "
                        + "before about %.1f s: our robot is under the HIVE until then (on plan). If you have not tipped by %.1f s, do not tip until about "
                        + "%.1f s: our robot has given up and drives under the HIVE until then. "
                        + "WHAT TO WATCH: the robot fits between the FLOWER bracket and the center line with only %.1f in to spare, so keep the robot's right "
                        + "edge ON the seam and never past it (G304.A); the move to the top of the lane while Team M shoots.",
                a.partnerTipSec(), a.latestPartnerTipSec(), quotedLatestTip(a), giveUp, M2_SAFE_BY_SEC,
                PartnerTipRoutes.standoffText(M2_SHOT.x, M2_SHOT.y, M2_SHOT.headingDegrees()),
                M2_VOLLEY, shot.startSec, shot.endSec(), endBy, M2_SAFE_BY_SEC, M2_VOLLEY, TEAM_M_FOURTH_REAR_SHOT_SEC,
                TEAM_M_FOURTH_REAR_SHOT_SEC - outBy4, outBy4,
                M2_SAFETY_MARGIN_SEC, M2_VOLLEY, M2_VOLLEY + 4, lane[0], lane[1], outBy, TEAM_M_FOURTH_REAR_SHOT_SEC - outBy, firstTimeIn(a, TEAM_M_CORRIDOR),
                parkOverlap(M2_PARK), zoneFreeAbove(M2_PARK), a.totalSeconds(), a.points(),
                giveUp, holdUntil, underLate[0], underLate[1], firstTimeIn(g, TEAM_M_CORRIDOR),
                a.partnerTipSec(), quotedLatestTip(a), M2_VOLLEY, M2_VOLLEY + 4, ceilTenth(outBy), quotedLatestTip(a), noLateTipUntil, m2StartRoom());
        return m2(giveUp, text, M2_VOLLEY, holdUntil, endBy);
    }

    /**
     * M^2: the route time (s, rounded up to a tenth) the robot holds at the top of the lane after its volley. On plan the volley ends
     * later, so it changes nothing. After a give-up it keeps the robot out of the spill of a tip that finished just before the
     * give-up (G409) and out of the side corridor until Team M has driven up it.
     */
    static double m2HoldUntil(RouteAnalysis plan) {
        RouteAnalysis g = plan.giveUpPlan();
        double giveUp = waitStep(g).endSec();
        double laneStart = laneDriveWindow(g)[0];
        Rect tipSpill = g.field().spillZone(g.field().alliance(), g.field().initialUpSide());
        double spillClear = giveUp + g.tipSettleSec() + GameRules.TIP_SPILL_CLEAR_SEC;
        double toSpill = timesIn(g, tipSpill)[0] - laneStart;
        double toCorridor = firstTimeIn(g, TEAM_M_CORRIDOR) - laneStart;
        return ceilTenth(Math.max(spillClear - toSpill, TEAM_M_AT_REAR_FLOWER_SEC - toCorridor));
    }

    /**
     * M^2: the latest end (s, rounded down to a tenth) of the volley that still has the robot out from under the HIVE and its spill
     * zone by {@link #M2_SAFE_BY_SEC}. The runner stops the volley then, even with POLLEN left (a slow flywheel).
     */
    static double m2VolleyEndBy(RouteAnalysis plan) {
        return floorTenth(shootStep(plan).endSec() + (M2_SAFE_BY_SEC - m2OutBy(plan)));
    }

    /**
     * The M^2 give-up time (s, a tenth): the latest tip confirm that still has the robot out from under the HIVE and its spill zone by
     * {@link #M2_SAFE_BY_SEC} (everything after the wait moves later with it), and never later than the time budget allows.
     * Never before the assumed tip is confirmed plus {@link #TIP_TEXT_MARGIN_SEC} (the camera's frame timing): slow timing values
     * (Kinetic) would otherwise plan the volley at the cell that is up before Team M's tip, or give up just before an on-time tip is
     * seen. The volley's end-by time then keeps the robot out from under the HIVE by {@link #M2_SAFE_BY_SEC} (it may fire fewer).
     */
    static double m2GiveUp(RouteAnalysis draft) {
        double confirmed = waitStep(draft).endSec();
        double safe = confirmed + (M2_SAFE_BY_SEC - m2OutBy(draft));
        double giveUp = floorTenth(Math.min(safe, PartnerTipRoutes.latestGiveUp(draft)));
        return Math.max(giveUp, ceilTenth(draft.partnerTipConfirmedSec() + TIP_TEXT_MARGIN_SEC));
    }

    /** Route time (s) when the robot is last under the HIVE frame or in the spill zone of the rear cell (the cell Team M would tip). */
    static double m2OutBy(RouteAnalysis a) {
        Rect rearSpill = a.field().spillZone(a.field().alliance(), a.field().initialUpSide().opposite());
        return maxIgnoringNaN(underHiveWindow(a)[1], timesIn(a, rearSpill)[1]);
    }

    /** M^2 as a draft with another volley size and no give-up limit (for the 4-shot comparison). */
    static AutoRoute m2WithVolley(int volley) {
        return m2(GameRules.AUTO_DURATION_SEC, "", volley);
    }

    private static AutoRoute m2(double giveUpSec, String description, int volley) {
        return m2(giveUpSec, description, volley, Double.NaN, Double.NaN);
    }

    /** {@code holdUntil} and {@code endBy}: route times (s); NaN = no hold after the volley, no end-by time on it. */
    private static AutoRoute m2(double giveUpSec, String description, int volley, double holdUntil, double endBy) {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[RED_WALL_FLOWER];
        Pose2 s = M2_START;
        Pose2 shot = M2_SHOT;
        Pose2 lineUp = RED_PRESS.lineUp;
        AutoRoute.Builder b = AutoRoute.builder(M2)
                .partnerTipsFirst(M2_TIP_SEC)
                .title("M^2: Team M tips by " + PartnerTipRoutes.seconds(M2_TIP_SEC) + ", shoot " + volley + " from the top of the HIVE lane, "
                        + "through the middle of the HIVE, release the side-wall FLOWER toward the GARDEN, park at the HIVE end of the LOADING ZONE")
                .description(description)
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees())
                    .note("Front edge ON the rear wall (the end wall: rear for RED, audience for BLUE), facing it, right edge ON the C6/D6 seam (the center "
                            + "line), right of the rear-wall FLOWER. Never past the seam: that is over the center line (G304.A).")
                .driveLinear(shot.x, shot.y, shot.headingDegrees()).label("top of the lane")
                    .note("One short move off the wall to the top of the HIVE's middle lane, turning while it drives so the back points at the rear "
                            + "cell. The whole robot ends right of the spot in front of the rear FLOWER, where Team M will shoot from about 14 s.")
                .waitForTip(giveUpSec).note(m2WaitNote(giveUpSec))
                .shootUp(shot.x, shot.y, shot.headingDegrees(), volley)
                    .note(volley + " POLLEN into the empty cell that came up, at once. The ball leaves "
                            + PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()) + " in from the aim point. With Team M's 4 they "
                            + "make " + (volley + 4) + " (8 tip it)." + (Double.isNaN(endBy) ? "" : " It stops at " + PartnerTipRoutes.seconds(endBy)
                            + " at the latest, even with POLLEN left (a slow flywheel), so the robot is out from under the HIVE by "
                            + PartnerTipRoutes.seconds(M2_SAFE_BY_SEC) + "."));
        if (!Double.isNaN(endBy)) {
            b.endBy(endBy);
        }
        if (!Double.isNaN(holdUntil)) {
            b.waitUntil(holdUntil)
                    .note("Holds at the top of the lane until " + PartnerTipRoutes.seconds(holdUntil) + " on the route clock. On plan the volley "
                            + "ends later, so this changes nothing. After a give-up it waits until a tip that finished just before the give-up "
                            + "has stopped spilling where the robot drives (G409), and until Team M has driven up the side corridor.");
        }
        return b.driveConstant(M2_LANE_END_X, M2_LANE_END_Y, 90.0).allowUnderHive().label("under the HIVE")
                    .note("Turns square to the rear wall, then straight back down the field through the open lane under the HIVE (between its feet, at "
                            + "least " + PartnerTipRoutes.oneDecimal(AutoPlanning.Checker.HIVE_LANE_MARGIN_IN) + " in clear of them); the robot's "
                            + "center stays on our half.")
                .driveLinear(lineUp.x, lineUp.y, lineUp.headingDegrees()).via(M2_BEND_X, M2_BEND_Y).label("round to the FLOWER")
                    .note("One curve round below the HIVE's corner to the spot above the red-wall FLOWER, turning a quarter turn while it drives, so it "
                            + "ends facing the red wall.")
                .intakeFlower(flower[0], flower[1], IntakeWheel.LEFT, GameRules.FLOWER_POLLEN)
                    .note(redFlowerNote())
                .driveConstant(M2_PARK.x, M2_PARK.y, M2_PARK.headingDegrees()).label("slide into the zone")
                    .note("Slides sideways up along the red wall, still facing it, wide of the POLLEN it knocked out (they went the other way), to the "
                            + "HIVE end of the LOADING ZONE (the end nearer the HIVE). Team M slides in at the other end.")
                .park(M2_PARK.x, M2_PARK.y, M2_PARK.headingDegrees())
                    .note(PartnerTipRoutes.parkNote(M2_PARK))
                .build();
    }

    private static String m2WaitNote(double giveUp) {
        return "Waits for the CAMERA to see the rear cell up and steady (0.5 s), never for a time; the flywheel spins up meanwhile. "
                + PartnerTipRoutes.seconds(giveUp) + " on the route clock is the give-up time: the latest tip confirm that still has the robot out "
                + "from under the HIVE by " + PartnerTipRoutes.seconds(M2_SAFE_BY_SEC) + " (rounded down to a tenth). A later tip gets no volley from "
                + "us: the robot skips it and goes on to the FLOWER and PARK.";
    }

    // ---- WATER BEARS (COASTSIDE CIRCUITS) ----

    private static AutoRoute waterBears() {
        AutoRoute draft = waterBears(GameRules.AUTO_DURATION_SEC, "");
        double giveUp = floorTenth(PartnerTipRoutes.latestGiveUp(draft.analyze()));
        RouteAnalysis a = waterBears(giveUp, "").analyze();
        RouteAnalysis.StepInfo shotStep = shootStep(a);
        RouteAnalysis pathA = waterBearsUnderHive(0.0).analyze();
        RouteAnalysis pathALegal = waterBearsUnderHive(PATH_A_LEGAL_HOLD_SEC).analyze();
        double spillClear = a.partnerTipSec() + a.tipSettleSec() + GameRules.TIP_SPILL_CLEAR_SEC;
        double crossingIn = firstTimeIn(a, COASTSIDE_CROSSING);
        Pose2 shot = REAR_PRESS.lineUp;
        String text = String.format(Locale.ROOT, "MADE FOR COASTSIDE CIRCUITS, who shoot their pre-loads into our HIVE (by 2:25 on the match clock), tip it "
                        + "by 2:22 (8 s into AUTO), drive straight up the HIVE's middle lane, turn left and park in the LOADING ZONE across from the lane exit "
                        + "by 2:19 (11 s). It needs the partner to be done tipping by %.1f s and PARKED by %.1f s; the robot gives up waiting at %.1f s "
                        + "(for the tip). It shoots ALL 4 pre-loads. "
                        + "The robot starts on the side wall just inside its FLOWER (front on the wall, above the FLOWER) and first releases that FLOWER's "
                        + "4 POLLEN toward the GARDEN (the LEFT wheel slides along the wall toward the GARDEN; the robot takes none), until %.1f s: the delay "
                        + "that lets Coastside tip and drive away. Then it goes OUTSIDE the HIVE, up the side corridor (between the HIVE and the side wall), "
                        + "and holds with its front 3 in below the HIVE frame's top edge from %.1f s until %.1f s on the route clock (Coastside crosses above "
                        + "it about %.0f to %.0f s; the cell Coastside tipped spills beside the HIVE until %.1f s, G409). Then it drives up past Coastside's "
                        + "parking spot: it is in Coastside's crossing from %.1f s, only %.1f s after Coastside must be parked, so a Coastside that is late "
                        + "meets our robot there. It passes %.1f in clear of an 18 in robot parked against the side wall across from the lane exit, %.1f in "
                        + "clear of the HIVE frame, to the end-wall FLOWER (rear wall for RED, audience wall for BLUE), the flywheel spinning up on the way, "
                        + "ready at %.1f s. It waits until the camera has SEEN the cell behind the HIVE up and steady for %.1f s and fires all 4 POLLEN "
                        + "into it (%.1f s to %.1f s; TIP 2: 4 of the 8 that cell needs, half a second tip for TELEOP). The ball leaves %s in from the aim "
                        + "point there, less than %.1f in inside the shot table, so the volley will first step to a spot the planner picks (that move is "
                        + "not in the time estimate). The give-up time counts to the end of AUTO, not to the %.0f s budget: a robot that reaches the "
                        + "FLOWER late, or a camera that needs longer, still gets the volley, and then the second release is cut short so the robot still "
                        + "parks. "
                        + "Then, with no turn, it releases that FLOWER's 4 POLLEN toward the LOADING ZONE (the LEFT wheel slides toward the side wall) and "
                        + "parks %.1f in into the zone at its corner end, %.1f in above the parked Coastside. The route ends at %.1f s. POINTS: LEAVE 3 + "
                        + "PARK 5 = %d (the partner's tip is 20 more for the alliance, not counted). If the tip is not seen by %.1f s the robot skips the "
                        + "volley (it still holds 4), still releases the second FLOWER and parks. "
                        + "WHY OUTSIDE THE HIVE (user, 2026-12-05): the other way, under the HIVE, would end at %.1f s, but its curve below the HIVE enters "
                        + "the spill zone of the cell Coastside tips at %.1f s, before it is clear at %.1f s (G409); held at the FLOWER until it is legal, "
                        + "it ends at %.1f s, %.1f s over the %.0f s budget. This way has no drive under the HIVE at all. "
                        + "TELL COASTSIDE: tip by %.1f s and be PARKED by %.1f s (2:19), as in your video. That time is firm: our robot drives up past "
                        + "your parking spot right after it. Park at the zone's HIVE end, against the side wall, with your robot's HIVE-side edge on the "
                        + "zone's HIVE-end line, reaching no more than %.1f in into the zone: our robot parks just above you. The latest tip that still "
                        + "gets our volley is %.1f s (tell them %.1f s), but only if Coastside is still parked by %.1f s: it only says how long our camera "
                        + "may take. "
                        + "WHAT TO WATCH: the hold below Coastside's path, the gap to the parked Coastside at the corner end, and how many of the 4 land.",
                a.partnerTipSec(), COASTSIDE_PARKED_SEC, giveUp, flowerEnd(a), stepStart(a, Step.Wait.class), stepEnd(a, Step.Wait.class),
                COASTSIDE_CROSSING_FROM_SEC, COASTSIDE_PARKED_SEC, spillClear, crossingIn, crossingIn - COASTSIDE_PARKED_SEC,
                gapBetween(a, COASTSIDE_PARKED, stepEnd(a, Step.Wait.class), waitStart(a)), hiveFrameGap(a), waitStart(a),
                a.tipSettleSec(), shotStep.startSec, shotStep.endSec(),
                PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()), BioBuzzConstants.Shooter.RANGE_MARGIN_IN,
                RouteAnalysis.timeBudgetSec(),
                parkOverlap(WATER_BEARS_PARK), parkGapToCoastside(), a.totalSeconds(), a.points(), giveUp,
                pathA.totalSeconds(), firstTimeIn(pathA, pathA.field().spillZone(pathA.field().alliance(), pathA.field().initialUpSide())), spillClear,
                pathALegal.totalSeconds(), pathALegal.totalSeconds() - RouteAnalysis.timeBudgetSec(), RouteAnalysis.timeBudgetSec(),
                a.partnerTipSec(), COASTSIDE_PARKED_SEC, coastsideZoneDepth(), a.latestPartnerTipSec(), quotedLatestTip(a), COASTSIDE_PARKED_SEC);
        return waterBears(giveUp, text);
    }

    private static String waterBearsWaitNote(double giveUp) {
        return "Waits for the CAMERA to see the rear cell up and steady (0.5 s), never for a time; the flywheel spins up meanwhile. "
                + PartnerTipRoutes.seconds(giveUp) + " on the route clock is the give-up time: the latest that still finishes by the end of AUTO "
                + "(after a late tip the second FLOWER release is cut short so the robot still parks). A later tip gets no volley: the robot skips it "
                + "and goes on to the FLOWER and PARK.";
    }

    private static AutoRoute waterBears(double giveUpSec, String description) {
        double[] red = FieldGeometry.FLOWER_CENTERS_IN[RED_WALL_FLOWER];
        double[] rear = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 s = WATER_BEARS_START;
        Pose2 redLineUp = RED_PRESS.lineUp;
        Pose2 hold = WB_HOLD;
        Pose2 shot = REAR_PRESS.lineUp;
        return AutoRoute.builder(WATER_BEARS)
                .partnerTipsFirst(WATER_BEARS_TIP_SEC)
                .title("WATER BEARS: release the side-wall FLOWER toward the GARDEN, up the side outside the HIVE, Coastside tips by "
                        + PartnerTipRoutes.seconds(WATER_BEARS_TIP_SEC) + ", shoot " + WATER_BEARS_VOLLEY
                        + ", release the end-wall FLOWER toward the LOADING ZONE, park at the corner end")
                .description(description)
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees())
                    .note("Front edge ON the red wall, facing it, right edge ON the A3/A4 seam, just above the red-wall FLOWER (clear of its plate).")
                .driveConstant(redLineUp.x, redLineUp.y, redLineUp.headingDegrees()).via(WB_START_BEND_X, WB_START_BEND_Y).label("to the FLOWER")
                    .note("A short curve off the wall and down to the spot above the FLOWER, still facing the wall (a straight move would graze the "
                            + "FLOWER plate's margin).")
                .intakeFlower(red[0], red[1], IntakeWheel.LEFT, GameRules.FLOWER_POLLEN)
                    .note(redFlowerNote())
                .driveLinear(hold.x, hold.y, hold.headingDegrees()).label("up the side")
                    .note("Up the side corridor, outside the HIVE, turning a quarter turn while it drives so it ends facing the rear wall, the front "
                            + "3 in below the HIVE frame's top edge (Coastside crosses above it into the zone) and the right side clear of the spill "
                            + "beside the HIVE.")
                .waitUntil(COASTSIDE_PARKED_SEC)
                    .note("Holds until " + PartnerTipRoutes.seconds(COASTSIDE_PARKED_SEC) + " on the route clock (a clock time, not a number of "
                            + "seconds: a robot that is early still waits). Coastside crosses right above from about "
                            + PartnerTipRoutes.seconds(COASTSIDE_CROSSING_FROM_SEC) + " and MUST be parked by then: the robot drives up past its "
                            + "parking spot next.")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(WB_TO_SHOT_BEND_X, WB_TO_SHOT_BEND_Y).label("past Coastside")
                    .note("One curve: straight up past the parked Coastside (between it and the HIVE), then right below the rear FLOWER to the spot "
                            + "where the LEFT wheel lines up with it. The flywheel spins up on the way. The ball leaves "
                            + PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()) + " in from the rear cell's aim point there.")
                .waitForTip(giveUpSec).giveUpByAutoEnd().note(waterBearsWaitNote(giveUpSec))
                .shootUp(shot.x, shot.y, shot.headingDegrees(), WATER_BEARS_VOLLEY)
                    .note("All 4 POLLEN into the empty cell that came up: they do not tip it (it needs 8). Half of a second tip, for TELEOP.")
                .intakeFlower(rear[0], rear[1], IntakeWheel.LEFT, GameRules.FLOWER_POLLEN)
                    .note("The rear-wall FLOWER, straight ahead, no turn: the robot drives straight in slowly, slides its LEFT wheel into the bottom "
                            + "POLLEN and back 4 times (the POLLEN outboard of the wheel) and backs straight out. The wheel slides toward the red wall, so "
                            + "the POLLEN go toward the LOADING ZONE, for TELEOP. The robot takes none.")
                .driveConstant(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees()).label("slide into the zone")
                    .note("Slides sideways toward the red wall, still facing the rear wall, below the POLLEN it knocked out and above the parked "
                            + "Coastside, into the corner end of the LOADING ZONE.")
                .park(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees())
                    .note(String.format(Locale.ROOT, "Parks at the corner (rear) end of the LOADING ZONE, %.1f in into it (PARK needs %.0f), "
                                    + "%.1f in off the red wall so the LEAVE is kept (QA21), %.1f in above the parked Coastside (assumed 18 in, "
                                    + "at the zone's HIVE end, reaching %.1f in into the zone).",
                            parkOverlap(WATER_BEARS_PARK), AutoPlanning.Checker.PARK_MIN_OVERLAP_IN, Footprint.of(WATER_BEARS_PARK).bounds().minX,
                            parkGapToCoastside(), coastsideZoneDepth()))
                .build();
    }

    /**
     * PATH A for WATER BEARS, timed for the comparison but NOT in the menu: today's shape under the HIVE (red-wall FLOWER, one curve
     * below the HIVE and up its lane, wait, shoot 4, rear FLOWER, park). {@code holdSec} (s) at the red-wall FLOWER first; 0 = none.
     */
    static AutoRoute waterBearsUnderHive(double holdSec) {
        double[] red = FieldGeometry.FLOWER_CENTERS_IN[RED_WALL_FLOWER];
        double[] rear = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 s = WATER_BEARS_START;
        Pose2 redLineUp = RED_PRESS.lineUp;
        Pose2 shot = REAR_PRESS.lineUp;
        AutoRoute.Builder b = AutoRoute.builder(WATER_BEARS + "_under_hive")
                .partnerTipsFirst(WATER_BEARS_TIP_SEC)
                .title("PATH A (not in the menu)")
                .description("")
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees())
                .driveConstant(redLineUp.x, redLineUp.y, redLineUp.headingDegrees()).via(WB_START_BEND_X, WB_START_BEND_Y)
                .intakeFlower(red[0], red[1], IntakeWheel.LEFT, GameRules.FLOWER_POLLEN);
        if (holdSec > 0.0) {
            b.waitSeconds(holdSec);
        }
        return b.driveConstant(shot.x, shot.y, shot.headingDegrees()).via(PATH_A_BEND_1_X, PATH_A_BEND_1_Y).via(PATH_A_BEND_2_X, PATH_A_BEND_2_Y)
                    .allowUnderHive()
                .waitForTip(GameRules.AUTO_DURATION_SEC)
                .shootUp(shot.x, shot.y, shot.headingDegrees(), WATER_BEARS_VOLLEY)
                .intakeFlower(rear[0], rear[1], IntakeWheel.LEFT, GameRules.FLOWER_POLLEN)
                .driveConstant(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees())
                .park(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees())
                .build();
    }

    // ---- words and numbers ----

    private static String redFlowerNote() {
        return "The red-wall FLOWER: the robot stands above it, facing the wall, drives straight in slowly, slides its LEFT wheel into the bottom "
                + "POLLEN and back 4 times (the POLLEN outboard of the wheel) and backs straight out. The wheel slides toward the audience wall, so "
                + "the POLLEN go toward the GARDEN, for TELEOP. The robot takes none.";
    }

    private static double floorTenth(double sec) {
        return Math.floor(sec * 10.0 + 1e-9) / 10.0;
    }

    private static double ceilTenth(double sec) {
        return Math.ceil(sec * 10.0 - 1e-9) / 10.0;
    }

    /**
     * The numbers a printed partner page quotes (s of AUTO, in), measured on the route as built. NaN where a number does not apply to
     * that route (M^2 has no partner park, WATER BEARS no under-HIVE window).
     */
    public static final class Facts {
        /** The partner's tip the route assumes (s). */
        public final double tipSec;
        /** The latest tip to tell the partner (s), as on the Driver Station. */
        public final double latestTipToTellSec;
        /** The robot stops waiting for the tip then (s) and skips its volley. */
        public final double giveUpSec;
        /** Our volley: shots, start and end (s). */
        public final int shots;
        public final double volleyStartSec;
        public final double volleyEndSec;
        /** How deep (in) our robot parks in the LOADING ZONE, and the zone length (in) left free beside it. */
        public final double parkDepthIn;
        public final double zoneFreeIn;
        /** M^2: our robot is out from under the HIVE and its spill zone by then (s). */
        public final double outFromUnderHiveSec;
        /** M^2: after a missed tip (no tip by the latest time) the partner must not tip until then (s). */
        public final double noLateTipUntilSec;
        /** WATER BEARS: the partner must be parked by then (s), reaching at most this far (in) into the zone. */
        public final double partnerParkedBySec;
        public final double partnerZoneDepthIn;
        /** WATER BEARS: gap (in) between our parked robot and the parked partner. */
        public final double parkGapIn;
        /** WATER BEARS: our robot enters the partner's crossing then (s). */
        public final double inPartnerCrossingSec;
        /** M^2: our robot enters TEAM M's side corridor then (s). */
        public final double inTeamMCorridorSec;

        private Facts(RouteAnalysis a, boolean m2) {
            RouteAnalysis.StepInfo shot = shootStep(a);
            tipSec = a.partnerTipSec();
            latestTipToTellSec = quotedLatestTip(a);
            giveUpSec = ((Step.WaitForTip) waitStep(a).step).giveUpSec();
            shots = ((Step.Shoot) shot.step).count();
            volleyStartSec = shot.startSec;
            volleyEndSec = shot.endSec();
            Pose2 park = m2 ? M2_PARK : WATER_BEARS_PARK;
            parkDepthIn = parkOverlap(park);
            zoneFreeIn = zoneFreeAbove(park);
            outFromUnderHiveSec = m2 ? m2OutBy(a) : Double.NaN;
            noLateTipUntilSec = m2 ? ceilTenth(unsafeTipWindow(a.giveUpPlan(), a.field().initialUpSide())[1]) : Double.NaN;
            partnerParkedBySec = m2 ? Double.NaN : COASTSIDE_PARKED_SEC;
            partnerZoneDepthIn = m2 ? Double.NaN : coastsideZoneDepth();
            parkGapIn = m2 ? Double.NaN : parkGapToCoastside();
            inPartnerCrossingSec = m2 ? Double.NaN : firstTimeIn(a, COASTSIDE_CROSSING);
            inTeamMCorridorSec = m2 ? firstTimeIn(a, TEAM_M_CORRIDOR) : Double.NaN;
        }
    }

    /** The {@link Facts} of route {@link #M2} or {@link #WATER_BEARS} (the catalog route, default timing). */
    public static Facts facts(String id) {
        if (!id.equals(M2) && !id.equals(WATER_BEARS)) {
            throw new IllegalArgumentException("not a partner team route: " + id);
        }
        return new Facts(RouteCatalog.byId(id).analyze(), id.equals(M2));
    }

    /** The latest partner tip (s) the text promises: the real limit less {@link #TIP_TEXT_MARGIN_SEC}, rounded down to a tenth. */
    public static double quotedLatestTip(RouteAnalysis a) {
        return floorTenth(a.latestPartnerTipSec() - TIP_TEXT_MARGIN_SEC);
    }

    /** How deep (in) the robot parked at this pose reaches into the LOADING ZONE (the smaller of the two overlaps). */
    static double parkOverlap(Pose2 park) {
        return RouteCatalog.parkDepth(park.x, park.y, park.headingDegrees());
    }

    /** Zone length (in) left free above (rear side of) a robot parked at this pose. */
    static double zoneFreeAbove(Pose2 park) {
        return FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - Footprint.of(park).bounds().maxY;
    }

    /** How far (in) the parked Coastside reaches into the LOADING ZONE from its HIVE end (RED frame). */
    static double coastsideZoneDepth() {
        return COASTSIDE_PARKED.maxY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
    }

    /** Gap (in) between the WATER BEARS park and the parked Coastside below it (RED frame). */
    static double parkGapToCoastside() {
        return gap(Footprint.of(WATER_BEARS_PARK).bounds(), COASTSIDE_PARKED);
    }

    /** Room (in) at the M^2 start between the robot's left edge and the rear FLOWER's wall bracket. */
    static double m2StartRoom() {
        Rect bracket = redField().flowerBracket(REAR_WALL_FLOWER);
        return Footprint.of(M2_START).bounds().minX - bracket.maxX;
    }

    /** A RED-frame rectangle in the route's own alliance frame (BLUE: the half turn). */
    public static Rect inFrame(RouteAnalysis a, Rect red) {
        return a.field().alliance() == Alliance.BLUE ? red.rotated180(CENTER, CENTER) : red;
    }

    /** Distance (in) between two rectangles; 0 if they touch or overlap. */
    static double gap(Rect a, Rect b) {
        double dx = Math.max(0.0, Math.max(b.minX - a.maxX, a.minX - b.maxX));
        double dy = Math.max(0.0, Math.max(b.minY - a.maxY, a.minY - b.maxY));
        return Math.hypot(dx, dy);
    }

    /** Smallest gap (in) between the robot's bounding box and the RED-frame rectangle from {@code fromSec} to {@code toSec}. */
    static double gapBetween(RouteAnalysis a, Rect red, double fromSec, double toSec) {
        Rect zone = inFrame(a, red);
        double best = Double.POSITIVE_INFINITY;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (Pose2 p : a.posesDuring(info, fromSec, toSec)) {
                best = Math.min(best, gap(Footprint.of(p).bounds(), zone));
            }
        }
        return best;
    }

    /** Smallest gap (in) between the robot's bounding box and the HIVE frame over the whole route. */
    static double hiveFrameGap(RouteAnalysis a) {
        double best = Double.POSITIVE_INFINITY;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (Pose2 p : a.posesDuring(info, 0.0, Double.POSITIVE_INFINITY)) {
                best = Math.min(best, gap(Footprint.of(p).bounds(), a.field().hiveFrame()));
            }
        }
        return best;
    }

    /** True if the robot touches the RED-frame rectangle at any time from {@code fromSec} to {@code toSec}. */
    static boolean inBetween(RouteAnalysis a, Rect red, double fromSec, double toSec) {
        Rect zone = inFrame(a, red);
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (Pose2 p : a.posesDuring(info, fromSec, toSec)) {
                if (Footprint.of(p).overlaps(zone)) {
                    return true;
                }
            }
        }
        return toSec > a.totalSeconds() && Footprint.of(a.endPose()).overlaps(zone);
    }

    /** First route time (s) the robot touches the RED-frame rectangle; NaN if never. */
    static double firstTimeIn(RouteAnalysis a, Rect red) {
        return timesIn(a, inFrame(a, red))[0];
    }

    /** First and last route time (s) at which the robot's outline overlaps our own LOADING ZONE; NaN if never (what partners are told about HIDE). */
    public static double[] timesInOwnLoadingZone(RouteAnalysis a) {
        Rect red = new Rect(FieldGeometry.RED_LOADING_ZONE_X_MIN_IN, FieldGeometry.RED_LOADING_ZONE_X_MAX_IN,
                FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN, FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN);
        return timesIn(a, inFrame(a, red));
    }

    /** First and last route time (s) at which the robot's footprint overlaps the rectangle (already in the route's frame); NaN if never. */
    static double[] timesIn(RouteAnalysis a, Rect zone) {
        double first = Double.NaN;
        double last = Double.NaN;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (double t = info.startSec; t <= info.endSec() + 1e-9; t += 0.05) {
                for (Pose2 p : a.posesDuring(info, t, t)) {
                    if (Footprint.of(p).overlaps(zone)) {
                        first = Double.isNaN(first) ? t : first;
                        last = t;
                    }
                }
            }
        }
        return new double[] {first, last};
    }

    /** First and last route time (s) at which the robot is under the HIVE frame; NaN if never. */
    static double[] underHiveWindow(RouteAnalysis a) {
        return timesIn(a, a.field().hiveFrame());
    }

    /** Start and end time (s) of the DRIVE that goes under the HIVE (allowUnderHive); NaN if none. */
    static double[] laneDriveWindow(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Drive && ((Step.Drive) info.step).allowsUnderHive()) {
                return new double[] {info.startSec, info.endSec()};
            }
        }
        return new double[] {Double.NaN, Double.NaN};
    }

    /**
     * Tip times (s), {from, to}, at which a tip of the cell that goes DOWN on {@code downSide} would hurt the robot: the HIVE swings
     * while the robot is under its frame (until the tip has settled), or the POLLEN spill on it (G409: settle plus the spill-clear time).
     * NaN if the robot is never in danger.
     */
    static double[] unsafeTipWindow(RouteAnalysis a, Side downSide) {
        double settle = a.tipSettleSec();
        double[] frame = underHiveWindow(a);
        double[] spill = timesIn(a, a.field().spillZone(a.field().alliance(), downSide));
        double from = minIgnoringNaN(frame[0] - settle, spill[0] - settle - GameRules.TIP_SPILL_CLEAR_SEC);
        double to = maxIgnoringNaN(frame[1], spill[1]);
        return new double[] {from, to};
    }

    private static double minIgnoringNaN(double a, double b) {
        return Double.isNaN(a) ? b : Double.isNaN(b) ? a : Math.min(a, b);
    }

    private static double maxIgnoringNaN(double a, double b) {
        return Double.isNaN(a) ? b : Double.isNaN(b) ? a : Math.max(a, b);
    }

    /** Route time (s) when the first FLOWER release ends. */
    private static double flowerEnd(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.press != null) {
                return info.endSec();
            }
        }
        return Double.NaN;
    }

    /** The first step of this kind; NaN times if none. */
    private static RouteAnalysis.StepInfo firstStep(RouteAnalysis a, Class<? extends Step> kind) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (kind.isInstance(info.step)) {
                return info;
            }
        }
        return null;
    }

    /** Route time (s) when the first step of this kind starts; NaN if none. */
    static double stepStart(RouteAnalysis a, Class<? extends Step> kind) {
        RouteAnalysis.StepInfo info = firstStep(a, kind);
        return info == null ? Double.NaN : info.startSec;
    }

    /** Route time (s) when the first step of this kind ends; NaN if none. */
    static double stepEnd(RouteAnalysis a, Class<? extends Step> kind) {
        RouteAnalysis.StepInfo info = firstStep(a, kind);
        return info == null ? Double.NaN : info.endSec();
    }

    /** The route's WAIT_FOR_TIP. */
    private static RouteAnalysis.StepInfo waitStep(RouteAnalysis a) {
        return firstStep(a, Step.WaitForTip.class);
    }

    /** The route's volley. */
    static RouteAnalysis.StepInfo shootStep(RouteAnalysis a) {
        return firstStep(a, Step.Shoot.class);
    }

    /** Route time (s) when the robot reaches its WAIT_FOR_TIP. */
    public static double waitStart(RouteAnalysis a) {
        return stepStart(a, Step.WaitForTip.class);
    }

    /** True if the robot is ever inside the spill zone of the cell the partner tips, from the tip until it is clear (G409). */
    static boolean inPartnerSpill(RouteAnalysis a) {
        Rect zone = a.field().spillZone(a.field().alliance(), a.field().initialUpSide());
        double from = a.partnerTipSec();
        double to = from + a.tipSettleSec() + GameRules.TIP_SPILL_CLEAR_SEC;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (Pose2 p : a.posesDuring(info, from, to)) {
                if (Footprint.of(p).overlaps(zone)) {
                    return true;
                }
            }
        }
        return false;
    }
}
