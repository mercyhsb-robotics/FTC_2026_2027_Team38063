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
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/** Routes made for one partner team each (RED frame; BLUE is the half turn). Partner times are from their match videos (s of AUTO). */
public final class PartnerTeamRoutes {
    /** M^2, for TEAM M: they tip first, we shoot 2 and park at the zone's HIVE end. */
    public static final String M2 = "team_m2";
    /** WATER BEARS, for COASTSIDE CIRCUITS: they tip first, we shoot 4, collect the rear FLOWER, shoot 4 and park at the corner end. */
    public static final String WATER_BEARS = "team_water_bears";
    /** M&Ms, for TEAM 18233: they tip first, then the same 4 + FLOWER 4, park at the HIVE end. */
    public static final String M_AND_MS = "team_m_and_ms";
    /** M&Ms FIRST, for TEAM 18233: we tip first, collect our side-wall FLOWER and park; they tip second. */
    public static final String M_AND_MS_FIRST = "team_m_and_ms_first";

    /** True for a route made for one partner team. */
    public static boolean isTeamRoute(String routeId) {
        return M2.equals(routeId) || WATER_BEARS.equals(routeId) || M_AND_MS.equals(routeId) || M_AND_MS_FIRST.equals(routeId);
    }

    // ---- partner timelines (s of AUTO) ----

    /** TEAM M: the HIVE is flipped up by then (s). */
    public static final double M2_TIP_SEC = 8.0;
    /** TEAM M's first volley ends by about then (s). */
    public static final double TEAM_M_FIRST_VOLLEY_END_SEC = 5.0;
    /** TEAM M drives up our side corridor from about then (s)... */
    public static final double TEAM_M_CORRIDOR_FROM_SEC = 8.5;
    /** ... to about then (s). */
    public static final double TEAM_M_CORRIDOR_TO_SEC = 12.5;
    /** TEAM M's 8th POLLEN tips the rear cell about then (s). */
    public static final double TEAM_M_REAR_TIP_SEC = 20.0;
    /** TEAM M is parked by then (s). */
    public static final double TEAM_M_PARKED_BY_SEC = 25.0;
    /** TEAM M stands in front of the rear FLOWER by then (s). */
    public static final double TEAM_M_AT_REAR_FLOWER_SEC = 14.0;
    /** TEAM M's earliest 4th rear shot (s). */
    public static final double TEAM_M_FOURTH_REAR_SHOT_SEC = 16.0;
    /** Safety margin (s) on every Team M time below. */
    public static final double M2_SAFETY_MARGIN_SEC = 0.5;
    /** TEAM M may be on its way in from then (s)... */
    public static final double TEAM_M_WAY_FROM_SEC = TEAM_M_CORRIDOR_FROM_SEC - M2_SAFETY_MARGIN_SEC;
    /** ... until then (s). */
    public static final double TEAM_M_WAY_TO_SEC = TEAM_M_AT_REAR_FLOWER_SEC + M2_SAFETY_MARGIN_SEC;
    /** M^2 must be 3 in clear of Team M's spot by then (s). */
    public static final double M2_SPOT_CLEAR_BY_SEC = TEAM_M_AT_REAR_FLOWER_SEC - M2_SAFETY_MARGIN_SEC;
    /** M^2 holds above the HIVE until then (s), then crosses below Team M's spot. */
    public static final double M2_HOLD_UNTIL_SEC = TEAM_M_AT_REAR_FLOWER_SEC + M2_SAFETY_MARGIN_SEC;
    /** M^2 is out of the rear cell's spill zone by then (s). */
    public static final double M2_SAFE_BY_SEC = TEAM_M_FOURTH_REAR_SHOT_SEC - M2_SAFETY_MARGIN_SEC;
    /** M^2 volley: 2 of the 4, so it is out of Team M's spot in time and 2 + their 4 do not tip the rear cell. */
    public static final int M2_VOLLEY = 2;

    /** COASTSIDE: the HIVE has tipped by then (s). */
    public static final double WATER_BEARS_TIP_SEC = 8.0;
    /** COASTSIDE crosses into the LOADING ZONE from about then (s)... */
    public static final double COASTSIDE_CROSSING_FROM_SEC = 9.0;
    /** ... and is parked by then (s). */
    public static final double COASTSIDE_PARKED_SEC = 11.0;
    /** WATER BEARS first volley: all 4 pre-loads. */
    public static final int WATER_BEARS_VOLLEY = 4;

    /** The latest tip the text promises is this much (s) early: the camera sees UP a little after the tip. */
    public static final double TIP_TEXT_MARGIN_SEC = 0.3;

    static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    static final double SIDE = BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
    static final double SIZE = FieldGeometry.SIZE_IN;
    static final double CENTER = FieldGeometry.CENTER_IN;
    /** Tile seam 3 (in): the center line in x, and the A3/A4 row seam in y. */
    static final double SEAM_3 = TileGrid.seamIn(3);

    /** Index of the rear-wall FLOWER in FLOWER_CENTERS_IN. */
    static final int REAR_WALL_FLOWER = 1;

    // ---- partner places on the field (RED frame, in) ----

    /** TEAM M's robot, assumed the largest allowed (in). */
    public static final double TEAM_M_ROBOT_IN = 18.0;
    /** We stay at least this far (in) from TEAM M's robot. */
    public static final double TEAM_M_CLEARANCE_IN = 3.0;
    /** TEAM M's robot facing the rear FLOWER, its front on the FLOWER plate's edge. */
    public static final Rect TEAM_M_SPOT = teamMSpot();
    /** TEAM M's way up our side, between the HIVE and the red wall. */
    public static final Rect TEAM_M_CORRIDOR = new Rect(0.0, CENTER - FieldGeometry.HIVE_FRAME_WIDTH_X_IN / 2.0, TileGrid.seamIn(1),
            FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN);
    /** The strip between the top of TEAM M's corridor and its spot. */
    public static final Rect TEAM_M_APPROACH = new Rect(0.0, TEAM_M_SPOT.maxX, TEAM_M_CORRIDOR.maxY, TEAM_M_SPOT.minY);
    /** Where TEAM M can be while it drives in. */
    public static final Rect TEAM_M_WAY = new Rect(0.0, TEAM_M_CORRIDOR.maxX, TEAM_M_CORRIDOR.minY, TEAM_M_SPOT.maxY);
    /** COASTSIDE's crossing from the HIVE lane into the zone. */
    public static final Rect COASTSIDE_CROSSING = new Rect(0.0, CENTER, redField().hiveFrame().maxY, 120.0);
    /** COASTSIDE parked (asked of them): at the zone's HIVE end. */
    public static final Rect COASTSIDE_PARKED = new Rect(0.0, 18.0, 95.0, 111.0);

    /** The camera may stop its turn this far (deg) off the aim, so the shot spot must be legal over the band. */
    public static final double M2_AIM_BAND_DEG = 2.0;

    /** M^2 park overlap (in): just enough to PARK, so Team M keeps most of the zone. */
    static final double M2_PARK_OVERLAP_IN = AutoPlanning.Checker.PARK_MIN_OVERLAP_IN + 0.5;
    /** M^2 park: facing the red wall at the zone's HIVE end. */
    static final Pose2 M2_PARK = Pose2.ofDegrees(ParkPoses.LOW_FACING_WALL.x,
            FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN - SIDE + M2_PARK_OVERLAP_IN, 180.0);
    /** WATER BEARS park overlap (in): 2 in more than PARK needs, past the zone's tape. */
    static final double WATER_BEARS_PARK_OVERLAP_IN = AutoPlanning.Checker.PARK_MIN_OVERLAP_IN + 2.1;
    /** WATER BEARS park: at the zone's corner end. */
    static final Pose2 WATER_BEARS_PARK = Pose2.ofDegrees(ParkPoses.SIDE_ON_X,
            FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - WATER_BEARS_PARK_OVERLAP_IN + REAR, 90.0);

    /** 18233 runs on timers only, so times asked of them have this much (s) to spare. */
    public static final double T18233_SAFETY_MARGIN_SEC = 1.0;
    /** 18233 must be parked by then (s, asked of them). */
    public static final double T18233_PARKED_BY_SEC = 20.0;
    /** M&Ms holds below the zone until then (s). */
    public static final double MM_HOLD_UNTIL_SEC = T18233_PARKED_BY_SEC + T18233_SAFETY_MARGIN_SEC;
    /** We stay at least this far (in) from 18233's parked robot. */
    public static final double T18233_CLEARANCE_IN = 3.0;
    /** 18233's robot, assumed the largest allowed (in). */
    public static final double T18233_ROBOT_IN = 18.0;
    /** M&Ms park: the zone's HIVE end, facing the rear wall as at the shot. */
    static final Pose2 MM_PARK = Pose2.ofDegrees(ParkPoses.SIDE_ON_X,
            FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + ParkPoses.ZONE_OVERLAP_IN - FRONT, 90.0);
    /** Gap (in) from our parked robot to 18233's: the clearance plus 1 in of stop error. */
    public static final double T18233_PARK_GAP_IN = T18233_CLEARANCE_IN + 1.0;
    /** TEAM 18233 parked (asked of them): at the zone's corner end, above us. */
    public static final Rect T18233_PARKED = new Rect(0.0, T18233_ROBOT_IN, Footprint.of(MM_PARK).bounds().maxY + T18233_PARK_GAP_IN,
            Footprint.of(MM_PARK).bounds().maxY + T18233_PARK_GAP_IN + T18233_ROBOT_IN);
    /** 18233's way to its park (asked of them): along the red wall. */
    public static final Rect T18233_WAY = new Rect(0.0, T18233_ROBOT_IN, 0.0, T18233_PARKED.maxY);

    private PartnerTeamRoutes() {
    }

    static AllianceField redField() {
        return new AllianceField(new FieldModel(), Alliance.RED);
    }

    /** TEAM_M_SPOT: centered on the rear FLOWER, up to the plate's field-side edge. */
    private static Rect teamMSpot() {
        double x = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER][0];
        double front = redField().flowerPlate(REAR_WALL_FLOWER).minY;
        return new Rect(x - TEAM_M_ROBOT_IN / 2.0, x + TEAM_M_ROBOT_IN / 2.0, front - TEAM_M_ROBOT_IN, front);
    }

    /** The team routes (RED frame), M^2 first. */
    public static List<AutoRoute> routes() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(TeamMRoute.m2());
        routes.add(WaterBearsRoute.waterBears());
        routes.add(MercyMechsRoutes.mAndMs());
        routes.add(MercyMechsRoutes.mAndMsFirst());
        return routes;
    }

    /** The earliest time (s) MERCY MECHS may fire into the rear cell: our tip complete plus the margin. */
    public static double mmfRearVolleyFromSec(RouteAnalysis a) {
        return ceilTenth(a.lastTipCompleteSec() + T18233_SAFETY_MARGIN_SEC);
    }

    /** The farthest toward the rear wall (in) our outline reaches on the plan. */
    public static double mmfTopY(RouteAnalysis a) {
        double most = Footprint.of(a.endPose()).bounds().maxY;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (double t = info.startSec; t <= info.endSec() + 1e-9; t += 0.05) {
                for (Pose2 p : a.posesDuring(info, t, t)) {
                    most = Math.max(most, Footprint.of(p).bounds().maxY);
                }
            }
        }
        return most;
    }

    /** The closest our outline comes to 18233's parked robot (in). */
    public static double t18233Gap(RouteAnalysis a) {
        Rect box = inFrame(a, T18233_PARKED);
        double best = Double.POSITIVE_INFINITY;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (double t = info.startSec; t <= info.endSec() + 1e-9; t += 0.05) {
                for (Pose2 p : a.posesDuring(info, t, t)) {
                    best = Math.min(best, Footprint.of(p).signedGap(box));
                }
            }
        }
        return Math.min(best, Footprint.of(a.endPose()).signedGap(box));
    }

    /** The closest our outline comes to TEAM M's robot, with when and where. */
    public static final class TeamMGap {
        /** Gap (in); below 0 = overlap. */
        public final double gapIn;
        /** Route time (s) and our pose then. */
        public final double sec;
        public final Pose2 pose;
        /** "spot" or "way in". */
        public final String where;

        public TeamMGap(double gapIn, double sec, Pose2 pose, String where) {
            this.gapIn = gapIn;
            this.sec = sec;
            this.pose = pose;
            this.where = where;
        }

        /** The smaller of two gaps. */
        public TeamMGap min(TeamMGap o) {
            return o != null && o.gapIn < gapIn ? o : this;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "%.2f in from Team M's %s at %.2f s, our robot at %s", gapIn, where, sec, pose);
        }
    }

    /** Gap to TEAM M at route time t (s) in either frame; null when Team M is in neither place then. */
    public static TeamMGap teamMGapAt(double t, Pose2 p, boolean blue) {
        Footprint fp = Footprint.of(p);
        TeamMGap best = null;
        if (t >= M2_SPOT_CLEAR_BY_SEC - 1e-9) {
            Rect spot = blue ? TEAM_M_SPOT.rotated180(CENTER, CENTER) : TEAM_M_SPOT;
            best = new TeamMGap(fp.signedGap(spot), t, p, "spot");
        }
        if (t >= TEAM_M_WAY_FROM_SEC - 1e-9 && t <= TEAM_M_WAY_TO_SEC + 1e-9) {
            Rect way = blue ? TEAM_M_WAY.rotated180(CENTER, CENTER) : TEAM_M_WAY;
            TeamMGap g = new TeamMGap(fp.signedGap(way), t, p, "way in");
            best = best == null ? g : best.min(g);
        }
        return best;
    }

    /** The closest we come to TEAM M on this plan, to the end of AUTO. */
    public static TeamMGap teamMGap(RouteAnalysis a) {
        boolean blue = a.field().alliance() == Alliance.BLUE;
        TeamMGap best = null;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (double t = info.startSec; t <= info.endSec() + 1e-9; t += 0.05) {
                for (Pose2 p : a.posesDuring(info, t, t)) {
                    TeamMGap g = teamMGapAt(t, p, blue);
                    best = best == null ? g : best.min(g);
                }
            }
        }
        for (double t = a.totalSeconds(); t <= GameRules.AUTO_DURATION_SEC + 1e-9; t += 0.05) {
            TeamMGap g = teamMGapAt(t, a.endPose(), blue);    // parked until the end of AUTO
            best = best == null ? g : best.min(g);
        }
        return best;
    }

    /** The smallest Team M gap over the plan, the give-up plan and both latest tips. */
    public static TeamMGap teamMGapOfAllPlans(AutoRoute r) {
        RouteAnalysis a = r.analyze();
        TeamMGap g = teamMGap(a).min(teamMGap(a.giveUpPlan()));
        g = g.min(teamMGap(RouteAnalysis.ofWithPartnerTipAt(r, quotedLatestTip(a))));
        return g.min(teamMGap(RouteAnalysis.ofWithPartnerTipAt(r, a.latestPartnerTipSec())));
    }

    /** Width (in) of the HIVE lane on our half, leg to center line, at its narrowest. */
    static double ownLaneWidth(RouteAnalysis a) {
        double[] lane = a.field().model().hiveSolid().narrowestLane();
        return CENTER - lane[0];
    }

    static String percent(double share) {
        return String.format(Locale.ROOT, "%.0f%%", share * 100.0);
    }

    /** The robot's width (in). */
    static double robotWidth() {
        return BioBuzzConstants.Robot.LEFT_EXTENT_IN + BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
    }

    /** Route time (s) WATER BEARS is first in Coastside's crossing after Coastside must be parked; NaN if never. */
    public static double coastsideCrossingAfterParkedSec(RouteAnalysis a) {
        return timesIn(a, inFrame(a, COASTSIDE_CROSSING), COASTSIDE_PARKED_SEC, Double.POSITIVE_INFINITY)[0];
    }

    // ---- words and numbers ----

    static double floorTenth(double sec) {
        return Math.floor(sec * 10.0 + 1e-9) / 10.0;
    }

    static double ceilTenth(double sec) {
        return Math.ceil(sec * 10.0 - 1e-9) / 10.0;
    }

    /** The numbers the printed partner pages quote (s, in), measured on the route; NaN where they do not apply. */
    public static final class Facts {
        /** The partner tip the route assumes (s). */
        public final double tipSec;
        /** The latest tip to tell the partner (s). */
        public final double latestTipToTellSec;
        /** The robot stops waiting then (s). */
        public final double giveUpSec;
        /** Our volley: shots, start and end (s). */
        public final int shots;
        public final double volleyStartSec;
        public final double volleyEndSec;
        /** Park depth into the LOADING ZONE and zone length left free (in). */
        public final double parkDepthIn;
        public final double zoneFreeIn;
        /** M^2: out of the rear cell's spill zone by then (s). */
        public final double outOfRearSpillSec;
        /** M^2: after a missed tip the partner must not tip until then (s). */
        public final double noLateTipUntilSec;
        /** M^2: Team M must be in its spot by then (s). */
        public final double partnerInSpotBySec;
        /** M^2: we are out of Team M's spot by spotClearSec, and Team M may not enter before spotClearBySec (s). */
        public final double spotClearSec;
        public final double spotClearBySec;
        /** M^2: we hold above the HIVE until then (s). */
        public final double holdUntilSec;
        /** M^2: we are in Team M's way into its spot from (on plan, after a give-up) until (s). */
        public final double approachFromSec;
        public final double approachFromAfterGiveUpSec;
        public final double approachUntilSec;
        /** The partner is parked by then (s), at most this far (in) into the zone. */
        public final double partnerParkedBySec;
        public final double partnerZoneDepthIn;
        /** Gap (in) between our parked robot and the parked partner. */
        public final double parkGapIn;
        /** We enter the partner's crossing then (s). */
        public final double inPartnerCrossingSec;
        /** M^2: we enter Team M's side corridor then (s). */
        public final double inTeamMCorridorSec;
        /** M&Ms: we come down beside 18233's park from then (s). */
        public final double besidePartnerParkSec;
        /** M&Ms: we slide into the zone from then (s). */
        public final double intoZoneSec;

        private Facts(RouteAnalysis a, String id) {
            boolean m2 = id.equals(M2);
            boolean mm = id.equals(M_AND_MS);
            RouteAnalysis.StepInfo shot = shootStep(a);
            tipSec = a.partnerTipSec();
            latestTipToTellSec = quotedLatestTip(a);
            giveUpSec = ((Step.WaitForTip) waitStep(a).step).giveUpSec();
            shots = ((Step.Shoot) shot.step).count();
            volleyStartSec = shot.startSec;
            volleyEndSec = shot.endSec();
            Pose2 park = m2 ? M2_PARK : mm ? MM_PARK : WATER_BEARS_PARK;
            parkDepthIn = parkOverlap(park);
            zoneFreeIn = zoneFreeAbove(park);
            outOfRearSpillSec = m2 ? ceilTenth(TeamMRoute.m2OutBy(a)) : Double.NaN;
            noLateTipUntilSec = m2 ? ceilTenth(unsafeTipWindow(a.giveUpPlan(), a.field().initialUpSide())[1]) : Double.NaN;
            partnerParkedBySec = m2 ? Double.NaN : mm ? T18233_PARKED_BY_SEC : COASTSIDE_PARKED_SEC;
            partnerZoneDepthIn = m2 ? Double.NaN : mm ? T18233_PARKED.maxY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN : coastsideZoneDepth();
            parkGapIn = m2 ? Double.NaN : mm ? gap(Footprint.of(MM_PARK).bounds(), T18233_PARKED) : parkGapToCoastside();
            inPartnerCrossingSec = m2 ? Double.NaN : mm ? MM_HOLD_UNTIL_SEC : coastsideCrossingAfterParkedSec(a);
            besidePartnerParkSec = mm ? floorTenth(a.step(firstStep(a, Step.Wait.class).index - 1).startSec) : Double.NaN;
            intoZoneSec = mm ? a.step(firstStep(a, Step.Wait.class).index + 1).startSec : Double.NaN;
            inTeamMCorridorSec = m2 ? firstTimeIn(a, TEAM_M_CORRIDOR) : Double.NaN;
            partnerInSpotBySec = m2 ? TEAM_M_AT_REAR_FLOWER_SEC : Double.NaN;
            spotClearSec = m2 ? ceilTenth(TeamMRoute.m2SpotClearSec(a)) : Double.NaN;
            spotClearBySec = m2 ? M2_SPOT_CLEAR_BY_SEC : Double.NaN;
            holdUntilSec = m2 ? M2_HOLD_UNTIL_SEC : Double.NaN;
            double[] approach = m2 ? TeamMRoute.m2ApproachQuoted(a) : new double[] {Double.NaN, Double.NaN, Double.NaN};
            approachFromSec = approach[0];
            approachFromAfterGiveUpSec = approach[1];
            approachUntilSec = approach[2];
        }
    }

    /** The Facts of M2, WATER_BEARS or M_AND_MS (catalog route, default timing). */
    public static Facts facts(String id) {
        if (!id.equals(M2) && !id.equals(WATER_BEARS) && !id.equals(M_AND_MS)) {
            throw new IllegalArgumentException("not a partner team route: " + id);
        }
        return new Facts(RouteCatalog.byId(id).analyze(), id);
    }

    /** The latest partner tip (s) the text promises. */
    public static double quotedLatestTip(RouteAnalysis a) {
        return floorTenth(a.latestPartnerTipSec() - TIP_TEXT_MARGIN_SEC);
    }

    /** How deep (in) a robot parked here reaches into the LOADING ZONE. */
    static double parkOverlap(Pose2 park) {
        return RouteCatalog.parkDepth(park.x, park.y, park.headingDegrees());
    }

    /** Zone length (in) left free above a robot parked here. */
    static double zoneFreeAbove(Pose2 park) {
        return FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - Footprint.of(park).bounds().maxY;
    }

    /** How far (in) the parked Coastside reaches into the zone. */
    static double coastsideZoneDepth() {
        return COASTSIDE_PARKED.maxY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
    }

    /** Gap (in) between the WATER BEARS park and the parked Coastside. */
    static double parkGapToCoastside() {
        return gap(Footprint.of(WATER_BEARS_PARK).bounds(), COASTSIDE_PARKED);
    }

    /** A RED-frame rectangle in the route's alliance frame. */
    public static Rect inFrame(RouteAnalysis a, Rect red) {
        return a.field().alliance() == Alliance.BLUE ? red.rotated180(CENTER, CENTER) : red;
    }

    /** Distance (in) between two rectangles; 0 if they touch. */
    static double gap(Rect a, Rect b) {
        double dx = Math.max(0.0, Math.max(b.minX - a.maxX, a.minX - b.maxX));
        double dy = Math.max(0.0, Math.max(b.minY - a.maxY, a.minY - b.maxY));
        return Math.hypot(dx, dy);
    }

    /** First route time (s) the robot touches the RED-frame rectangle; NaN if never. */
    static double firstTimeIn(RouteAnalysis a, Rect red) {
        return timesIn(a, inFrame(a, red))[0];
    }

    /** First and last route time (s) the robot is in our LOADING ZONE; NaN if never. */
    public static double[] timesInOwnLoadingZone(RouteAnalysis a) {
        Rect red = new Rect(FieldGeometry.RED_LOADING_ZONE_X_MIN_IN, FieldGeometry.RED_LOADING_ZONE_X_MAX_IN,
                FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN, FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN);
        return timesIn(a, inFrame(a, red));
    }

    /** First and last route time (s) the robot overlaps the rectangle (route frame); NaN if never. */
    static double[] timesIn(RouteAnalysis a, Rect zone) {
        return timesIn(a, zone, 0.0, Double.POSITIVE_INFINITY);
    }

    /** Like timesIn, but only from fromSec to toSec. */
    static double[] timesIn(RouteAnalysis a, Rect zone, double fromSec, double toSec) {
        double first = Double.NaN;
        double last = Double.NaN;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (double t = Math.max(info.startSec, fromSec); t <= Math.min(info.endSec(), toSec) + 1e-9; t += 0.05) {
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

    /** Tip times (s) {from, to} at which POLLEN from a tip on downSide would land on the robot (G409). */
    static double[] unsafeTipWindow(RouteAnalysis a, Side downSide) {
        double[] spill = timesIn(a, a.field().spillZone(a.field().alliance(), downSide));
        return new double[] {spill[0] - GameRules.TIP_FALL_WINDOW_SEC, spill[1] + GameRules.TIP_FALL_WINDOW_SEC};
    }

    /** The first step of this kind; null if none. */
    static RouteAnalysis.StepInfo firstStep(RouteAnalysis a, Class<? extends Step> kind) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (kind.isInstance(info.step)) {
                return info;
            }
        }
        return null;
    }

    static RouteAnalysis.StepInfo waitStep(RouteAnalysis a) {
        return firstStep(a, Step.WaitForTip.class);
    }

    /** The route's volley. */
    static RouteAnalysis.StepInfo shootStep(RouteAnalysis a) {
        return firstStep(a, Step.Shoot.class);
    }

    /** The route's last volley. */
    static RouteAnalysis.StepInfo lastShootStep(RouteAnalysis a) {
        RouteAnalysis.StepInfo last = null;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Shoot) {
                last = info;
            }
        }
        return last;
    }

    /** Route time (s) when the robot reaches its WAIT_FOR_TIP. */
    public static double waitStart(RouteAnalysis a) {
        return waitStep(a).startSec;
    }
}
