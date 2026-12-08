package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The FLOWER routes: a FLOWER release after our first tip (menu group TIP 1) and one after the partner's tip (TIP 2), each with a
 * PARK ending and a HIDE twin. A FLOWER is only RELEASED: the wiggle knocks its POLLEN onto the field for TELEOP, the robot takes none.
 * Route ids must be unique. Run {@code tools/render-autos.sh} after a change.
 */
public final class FlowerRoutes {
    public static final String FLOWER_RELEASE_PARK = "self_flower_release_park";
    public static final String FLOWER_RELEASE_HIDE = "self_flower_release_hide";
    public static final String PARTNER_FLOWER_PARK = "partner_shoot_flower_park";
    public static final String PARTNER_FLOWER_HIDE = "partner_shoot_flower_hide";
    /** Partner tip time (s) the partner FLOWER routes assume: early, so the volley, the FLOWER release and the end fit in 30 s (the other routes assume 12 s). */
    public static final double PARTNER_FLOWER_TIP_SEC = 5.0;

    /** FLOWER indexes in {@code FieldGeometry.FLOWER_CENTERS_IN}: the red-wall one and the rear-wall one (both ours). */
    private static final int RED_WALL_FLOWER = 0;
    private static final int REAR_WALL_FLOWER = 1;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    /** Park after the red-wall FLOWER: front toward the red wall, no turn needed. */
    private static final Pose2 PARK_FACING_WALL = ParkPoses.LOW_FACING_WALL;
    /** Start of the partner FLOWER routes: front edge on the rear wall, left edge on the A6/B6 seam: the straight start nearest the rear FLOWER. */
    private static final Pose2 B6_START = Pose2.ofDegrees(PartnerTipRoutes.REAR_WALL_START_X, PartnerTipRoutes.REAR_WALL_FRONT_ON_Y, 90.0);
    /** Where the LEFT wheel's release at the rear FLOWER starts its straight approach (about 30 in from the aim point: too close to shoot). */
    static final Pose2 REAR_FLOWER_LINE_UP = press(REAR_WALL_FLOWER, IntakeWheel.LEFT).lineUp;
    /**
     * Shooting pose before the rear FLOWER release (routes that shoot, then release it): ON the straight line in, 2.7 in past the line-up,
     * so the volley needs no step and the release then drives straight in from here (no step back). About 32.8 in from the aim point
     * (inside the 31.5 to 41.5 in band), front edge 1.2 in below the FLOWER plate.
     */
    static final Pose2 REAR_FLOWER_SHOT = Pose2.ofDegrees(REAR_FLOWER_LINE_UP.x, 125.4, 90.0);
    /**
     * The wheel at the red-wall FLOWER: LEFT. Facing the red wall, the robot stands on the LOADING ZONE side of the FLOWER, so the wheel
     * slides toward the GARDEN and knocks the POLLEN that way, ready for TELEOP (user, 2026-12-05; M^2 does the same).
     */
    static final IntakeWheel RED_FLOWER_WHEEL = IntakeWheel.LEFT;
    /** Where the robot is after the red-wall FLOWER release (it backs straight out to here). */
    private static final Pose2 RED_FLOWER_RETREAT = press(RED_WALL_FLOWER, RED_FLOWER_WHEEL).retreat;
    /** Where the robot is after the rear FLOWER release. */
    private static final Pose2 REAR_FLOWER_RETREAT = press(REAR_WALL_FLOWER, IntakeWheel.LEFT).retreat;
    /** Hide pose after the red-wall FLOWER: the rear corner, still facing the red wall (no turn; extra wall gap after the long route). */
    private static final Pose2 HIDE_FACING_WALL = HidePoses.rearCorner(180.0, HidePoses.LONG_LEG_WALL_GAP_IN);
    /** Hide pose after the rear FLOWER: the rear corner, still facing the rear wall (no turn; extra wall gap after the long route). */
    private static final Pose2 HIDE_FACING_REAR = HidePoses.rearCorner(90.0, HidePoses.LONG_LEG_WALL_GAP_IN);

    private FlowerRoutes() {
    }

    /** The release plan of one wheel at one of our FLOWERs (RED frame). */
    private static FlowerPress press(int flower, IntakeWheel wheel) {
        return FlowerPress.plan(new AllianceField(new FieldModel(), Alliance.RED), flower, wheel, GameRules.FLOWER_POLLEN);
    }

    /** Every FLOWER route, written for RED (BLUE is the half turn). */
    public static List<AutoRoute> routes() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(flowerRelease(false));
        routes.add(flowerRelease(true));
        routes.add(partnerFlower(false));
        routes.add(partnerFlower(true));
        return routes;
    }

    // ---- 1 and 2. TIP 1: anchor start, shoot 4 (first tip), release the 4 POLLEN of the red-wall FLOWER, park (or hide) ----

    private static AutoRoute flowerRelease(boolean hide) {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[RED_WALL_FLOWER];
        Pose2 s = SelfTipRoutes.ANCHOR_START;
        String ending = hide
                ? "Then it backs straight out, drives off the red wall, up wide of the FLOWER, the released POLLEN and the LOADING ZONE and into "
                        + "the corner above the zone, still facing the red wall, and stops there "
                        + PartnerTipRoutes.oneDecimal(HidePoses.redWallGap(HIDE_FACING_WALL)) + " in off both walls, out of the partner's way. POINTS: LEAVE 3 + the tip 20 if the volley tips the "
                        + "HIVE = 23 (no PARK, on purpose); "
                : "Then it backs straight out, drives up wide of the released POLLEN and parks in the lower half of the LOADING ZONE, front toward "
                        + "the red wall. POINTS: LEAVE 3 + PARK 5 + the tip 20 if the volley tips the "
                        + "HIVE = 28; ";
        AutoRoute.Builder b = SelfTipRoutes.firstVolley(SelfTipRoutes.opening(hide ? FLOWER_RELEASE_HIDE : FLOWER_RELEASE_PARK, s,
                hide ? "TIP 1: shoot 4 (first tip), release the 4 POLLEN of our side-wall FLOWER, hide in the corner above the LOADING ZONE"
                        : "TIP 1: shoot 4 (first tip), release the 4 POLLEN of our side-wall FLOWER, park",
                (hide ? "THE FLOWER RELEASE THAT KEEPS OUT OF THE WAY (the HIDE twin of the FLOWER-and-park route). " : "THE FLOWER RELEASE. ")
                        + "From the anchor start the robot fires the 4 pre-loads (the first tip; the camera stops the feeder when it sees "
                        + "the tip), slides along the audience wall and goes up beside the red wall, past the red-wall FLOWER, to just above it. It stands facing the wall, on the LOADING ZONE side "
                        + "of the FLOWER, with one flat wheel (the LEFT one) beside the bottom POLLEN, the POLLEN OUTBOARD of that wheel, and SLIDES sideways into it "
                        + "(toward the GARDEN) and back " + wiggleTimes() + ". "
                        + "It never turns. Each slide knocks a POLLEN out of the FLOWER onto the field, toward the GARDEN, for TELEOP: the robot takes none. " + ending
                        + "the released POLLEN score nothing in AUTO. WHAT TO WATCH: does each slide knock a POLLEN out, is each slide straight side to side "
                        + "(no loop toward the wall), does the chassis stay off the FLOWER plate, how long each slide really takes (the wiggle numbers are placeholders).",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1: the same start as "
                        + "the basic route, a shooting pose, so the first volley needs no drive."), s)
                .driveConstant(SelfTipRoutes.CORRIDOR_X, SelfTipRoutes.SLIDE_Y, -90.0).label("along the wall")
                .note("Slides sideways along the audience wall with the front still toward it, "
                        + PartnerTipRoutes.oneDecimal(SelfTipRoutes.SLIDE_Y - FRONT) + " in off the wall, until it is beside the left corridor.")
                .intakeFlower(flower[0], flower[1], RED_FLOWER_WHEEL, GameRules.FLOWER_POLLEN)
                .note("The red-wall FLOWER: the robot lines up facing the red wall, on the LOADING ZONE side of the FLOWER, drives straight in slowly, slides its "
                        + "LEFT wheel into the bottom POLLEN and back " + wiggleTimes() + " (the POLLEN outboard of the wheel) to release the FLOWER POLLEN onto the field, "
                        + "then backs straight out. The LEFT wheel is forced: it slides toward the GARDEN, so the POLLEN roll that way for TELEOP.");
        if (!hide) {
            double lane = HidePoses.laneX(PARK_FACING_WALL.headingDegrees());
            return b.driveConstant(lane, PARK_FACING_WALL.y, PARK_FACING_WALL.headingDegrees()).label("up, wide of the POLLEN")
                    .note("Up the field and a little away from the red wall, still facing it, so the robot passes wide of the FLOWER and the POLLEN it "
                            + "just knocked out. It stops beside the LOADING ZONE, not in it.")
                    .driveConstant(PARK_FACING_WALL.x, PARK_FACING_WALL.y, PARK_FACING_WALL.headingDegrees()).label("into the zone")
                    .note("Straight toward the red wall into the lower half of the LOADING ZONE.")
                    .park(PARK_FACING_WALL.x, PARK_FACING_WALL.y, PARK_FACING_WALL.headingDegrees())
                    .note("Parks in the LOWER half of the LOADING ZONE, front toward the red wall, " + PartnerTipRoutes.oneDecimal(PARK_FACING_WALL.x - FRONT)
                            + " in off it so the LEAVE is kept (QA21). The upper half of the zone stays free for the partner.")
                    .build();
        }
        Pose2 corner = HIDE_FACING_WALL;
        double lane = HidePoses.laneX(corner.headingDegrees());
        return b.driveConstant(lane, RED_FLOWER_RETREAT.y, corner.headingDegrees()).label("off the wall")
                .note("Straight away from the red wall, still facing it, until the robot's front edge is " + PartnerTipRoutes.oneDecimal(HidePoses.ZONE_GAP_IN)
                        + " in past the LOADING ZONE's field edge.")
                .driveConstant(lane, corner.y, corner.headingDegrees()).label("up past the zone")
                .note("Straight up the field, wide of the FLOWER and the POLLEN it knocked out, and beside the LOADING ZONE (never in it, so a robot "
                        + "parked there is not touched), still facing the red wall.")
                .driveConstant(corner.x, corner.y, corner.headingDegrees()).gentleStop().label("into the corner")
                .note("Toward the red wall into the corner, above the zone, braking gently at the end. " + HidePoses.rearCornerNote(corner))
                .build();
    }

    // ---- 3 and 4. TIP 2: partner tips first, shoot 4 at the rear cell, release the rear FLOWER POLLEN, park (or hide) ----

    /** Built in passes like the partner routes: a draft finds the latest give-up time, then the text quotes the real numbers. */
    private static AutoRoute partnerFlower(boolean hide) {
        AutoRoute draft = partnerFlower(GameRules.AUTO_DURATION_SEC, "", hide);
        double giveUp = Math.floor(PartnerTipRoutes.latestGiveUp(draft.analyze()) * 10.0) / 10.0;
        RouteAnalysis a = partnerFlower(giveUp, "", hide).analyze();
        String text = String.format(Locale.ROOT, (hide ? "THE SECOND TIP START THAT KEEPS OUT OF THE WAY (the HIDE twin of the partner FLOWER-and-park route). " : "HALF OF THE SECOND TIP, AND A FLOWER. ")
                        + "It needs a partner (or a person) that tips our HIVE EARLY: the plan assumes the "
                        + "audience cell is tipped by %.1f s (the other partner routes assume %.0f s), and a tip as late as %.1f s still works. The robot starts on the rear "
                        + "wall left of the rear-wall FLOWER, drives below the FLOWER onto the straight line in to it, where its LEFT wheel lines up with that FLOWER, and waits until the "
                        + "camera has SEEN the rear cell come up and stay steady. Then it fires its 4 pre-loads into it from there, without moving (the cell holds no NECTAR, so 4 do not tip it: "
                        + "half of a second tip for TELEOP). Then it releases the 4 POLLEN of the FLOWER (straight on in, the wheel slides into the bottom POLLEN and back "
                        + wiggleTimes() + ", the POLLEN outboard of the wheel, straight back out): they fall onto the field for TELEOP, the robot takes none. "
                        + (hide ? "Then it drives down off the rear wall and west to the corner above the LOADING ZONE, still facing the rear wall, and stops there, out of the partner's way. "
                                + "The route ends at %.1f s. POINTS: LEAVE 3 = %d (no PARK, on purpose; the partner's first tip is 20 more for the alliance, not counted). "
                                : "Then it parks in the LOADING ZONE. The route ends at %.1f s. POINTS: LEAVE 3 + PARK 5 = %d (the partner's first tip is 20 more for the alliance, not "
                                + "counted). ")
                        + "If the tip is not seen by %.1f s the robot skips the volley (it still holds 4), still releases the FLOWER POLLEN and "
                        + (hide ? "hides" : "parks") + ". WHAT TO WATCH: the FLOWER release, the time of each part, and how many of the 4 land.",
                a.partnerTipSec(), BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC, a.latestPartnerTipSec(), a.totalSeconds(), a.points(), giveUp);
        return partnerFlower(giveUp, text, hide);
    }

    private static AutoRoute partnerFlower(double giveUpSec, String description, boolean hide) {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 shot = REAR_FLOWER_SHOT;
        AutoRoute.Builder b = AutoRoute.builder(hide ? PARTNER_FLOWER_HIDE : PARTNER_FLOWER_PARK)
                .partnerTipsFirst(PARTNER_FLOWER_TIP_SEC)
                .title("TIP 2: partner tips by " + PartnerTipRoutes.seconds(PARTNER_FLOWER_TIP_SEC)
                        + ", shoot 4, release the FLOWER behind the cell, " + (hide ? "hide in the corner above the LOADING ZONE" : "park"))
                .description(description)
                .startTile(TileGrid.nameAt(B6_START.x, B6_START.y))
                .start(B6_START.x, B6_START.y, B6_START.headingDegrees())
                    .note("Front edge ON the rear wall, facing it, the robot's left edge on the A6/B6 seam, left of the rear-wall FLOWER: the same start as the B6 partner route.")
                .driveConstant(B6_START.x, REAR_FLOWER_LINE_UP.y, 90.0).label("off the wall")
                    .note("Straight away from the wall, keeping the heading, so the front leaves the FLOWER's side before the robot goes east.")
                .driveConstant(shot.x, shot.y, 90.0).label("below the FLOWER")
                    .note("East below the FLOWER plate, rising a little, onto the straight line in to the FLOWER (the front edge ends "
                            + PartnerTipRoutes.oneDecimal(FieldGeometry.SIZE_IN - FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN - (shot.y + FRONT))
                            + " in below the plate). The ball leaves " + PartnerTipRoutes.standoffText(shot.x, shot.y, 90.0)
                            + " in from the rear cell's aim point, inside the range band, so the volley shoots from here without moving.")
                .waitForTip(giveUpSec).note(PartnerTipRoutes.waitNote(giveUpSec))
                .shootUp(shot.x, shot.y, 90.0, 4)
                    .note("4 POLLEN into the empty cell that came up: they do not tip it (it needs 8). Half of a second tip, for TELEOP.")
                .intakeFlower(flower[0], flower[1], IntakeWheel.LEFT, GameRules.FLOWER_POLLEN)
                    .note("The rear-wall FLOWER, straight ahead: the robot drives straight in slowly, slides its LEFT wheel into the bottom POLLEN and back "
                            + wiggleTimes() + " (the POLLEN outboard of the wheel) to release the FLOWER POLLEN onto the field, and backs straight out. The robot "
                            + "takes none. It starts from the shooting spot, which is already on the straight line in, so it never backs up first. The LEFT wheel "
                            + "is forced: that line is the LEFT wheel's.");
        if (!hide) {
            Pose2 park = PartnerTipRoutes.PARK_1;
            return b.driveLinear(park.x, park.y, park.headingDegrees()).label("to zone").note(PartnerTipRoutes.zoneNote())
                    .park(park.x, park.y, park.headingDegrees()).note(PartnerTipRoutes.parkNote(park))
                    .build();
        }
        Pose2 corner = HIDE_FACING_REAR;
        return b.driveConstant(REAR_FLOWER_RETREAT.x, PartnerTipRoutes.EXIT_Y, 90.0).label("off the wall")
                    .note(PartnerTipRoutes.exitNote())
                .driveConstant(corner.x, corner.y, corner.headingDegrees()).gentleStop().label("to the corner")
                    .note(PartnerTipRoutes.cornerLegNote(corner))
                .build();
    }

    /**
     * How many times a whole-FLOWER release slides into the POLLEN, in words: "5 times (once per POLLEN, plus 1 spare)".
     * From Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN and FLOWER_WIGGLE_SPARE_CYCLES, so the text follows Kinetic.
     */
    static String wiggleTimes() {
        FlowerWiggle.Spec spec = FlowerWiggle.Spec.fromConstants();
        int cycles = FlowerWiggle.cyclesFor(spec, GameRules.FLOWER_POLLEN);
        int spare = cycles - GameRules.FLOWER_POLLEN * spec.cyclesPerPollen;
        return cycles + " times (" + (spec.cyclesPerPollen == 1 ? "once" : spec.cyclesPerPollen + " times") + " per POLLEN"
                + (spare > 0 ? ", plus " + spare + " spare" : "") + ")";
    }
}
