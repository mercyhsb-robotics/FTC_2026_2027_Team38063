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
 * TEST routes for practice on a real field, not match plans: a FLOWER pick-up after our first tip, and a second tip after the partner's.
 * Titles start with "TEST:". Route ids must be unique. Run {@code tools/render-autos.sh} after a change.
 */
public final class TestRoutes {
    public static final String FLOWER_PICKUP = "test_flower_pickup";
    public static final String SECOND_TIP = "test_second_tip";
    /** Partner tip time (s) the second-tip test assumes: early, so 4 + 4 more and the PARK fit in 30 s (the match routes assume 12 s). */
    public static final double SECOND_TIP_PARTNER_SEC = 6.0;

    /** FLOWER indexes in {@code FieldGeometry.FLOWER_CENTERS_IN}: the red-wall one and the rear-wall one (both ours). */
    private static final int RED_WALL_FLOWER = 0;
    private static final int REAR_WALL_FLOWER = 1;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    /** Park after the red-wall FLOWER: front toward the red wall, as deep in the zone as {@code SelfTipRoutes.PARK_LOW}, no turn needed. */
    private static final Pose2 PARK_FACING_WALL = Pose2.ofDegrees(12.5, SelfTipRoutes.PARK_LOW.y, 180.0);
    /** Start of the second-tip test: front edge on the rear wall, left of the rear FLOWER, tile B6 (the same as the B6 partner route). */
    private static final Pose2 B6_START = Pose2.ofDegrees(28.0, PartnerTipRoutes.REAR_WALL_FRONT_ON_Y, 90.0);
    /**
     * Where the LEFT wheel's pick-up at the rear FLOWER starts its straight approach. Also the SHOOT steps' pose: 30.1 in from the aim
     * point, under the shooting sequence's band (31.5 to 41.5 in), so each volley first steps to a spot the planner picks.
     */
    static final Pose2 REAR_FLOWER_LINE_UP = FlowerPress.plan(new AllianceField(new FieldModel(), Alliance.RED), REAR_WALL_FLOWER,
            IntakeWheel.LEFT, GameRules.FLOWER_POLLEN).lineUp;

    private TestRoutes() {
    }

    /** Every TEST route, written for RED (BLUE is the half turn). */
    public static List<AutoRoute> routes() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(flowerPickup());
        routes.add(secondTip());
        return routes;
    }

    // ---- 1. FLOWER pick-up: anchor start, shoot 4 (first tip), take the 4 POLLEN of the red-wall FLOWER, park ----

    private static AutoRoute flowerPickup() {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[RED_WALL_FLOWER];
        Pose2 s = SelfTipRoutes.ANCHOR_START;
        return SelfTipRoutes.firstVolley(SelfTipRoutes.opening(FLOWER_PICKUP, s,
                "TEST: shoot 4 (first tip), take the 4 POLLEN of our side-wall FLOWER, park",
                "A TEST OF THE FLOWER PICK-UP. From the anchor start the robot fires the 4 pre-loads (the first tip; the camera stops the feeder when it sees "
                        + "the tip), slides along the audience wall and goes up beside the red wall to the red-wall FLOWER. It stands facing the wall with one flat "
                        + "wheel (the LEFT one) beside the bottom POLLEN, the POLLEN OUTBOARD of that wheel, and SLIDES sideways into it and back, once per POLLEN, 4 times "
                        + "(a turn on the spot would swing the wheel away from the wall). Then it backs straight out and parks in the lower half of the LOADING "
                        + "ZONE, front toward the red wall, holding the 4 POLLEN for TELEOP. POINTS: LEAVE 3 + PARK 5 + the tip 20 if the volley tips the HIVE = 28; "
                        + "the FLOWER POLLEN score nothing in AUTO. WHAT TO WATCH: does each slide roll a POLLEN out and into the robot, does the chassis stay off "
                        + "the FLOWER plate, how long each push really takes (the wiggle numbers are placeholders). If the feeder stopped in time the robot "
                        + "already holds 1 and the intake stops at 4 held (G407).",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, in line with the HIVE: the same start as "
                        + "the basic route, a shooting pose, so the first volley needs no drive."), s)
                .driveConstant(SelfTipRoutes.CORRIDOR_X, SelfTipRoutes.SLIDE_Y, -90.0).label("along the wall")
                .note("Slides sideways along the audience wall with the front still toward it, "
                        + PartnerTipRoutes.oneDecimal(SelfTipRoutes.SLIDE_Y - FRONT) + " in off the wall, until it is beside the left corridor.")
                .intakeFlower(flower[0], flower[1], IntakeWheel.LEFT, GameRules.FLOWER_POLLEN)
                .note("The red-wall FLOWER: the robot lines up facing the red wall, drives straight in slowly, slides its LEFT wheel into the bottom POLLEN "
                        + "and back 4 times (the POLLEN outboard of the wheel), then backs straight out. "
                        + "The LEFT wheel is forced: both wheels take the same time.")
                .driveConstant(PARK_FACING_WALL.x, PARK_FACING_WALL.y, PARK_FACING_WALL.headingDegrees()).label("to the zone")
                .note("Up along the red wall, still facing it, into the lower half of the LOADING ZONE.")
                .park(PARK_FACING_WALL.x, PARK_FACING_WALL.y, PARK_FACING_WALL.headingDegrees())
                .note("Parks in the LOWER half of the LOADING ZONE, front toward the red wall, " + PartnerTipRoutes.oneDecimal(PARK_FACING_WALL.x - FRONT)
                        + " in off it so the LEAVE is kept (QA21). The upper half of the zone stays free for the partner.")
                .build();
    }

    // ---- 2. Second tip: partner tips first, shoot 4, take 4 at the rear FLOWER, shoot 4 more (8 = a tip), park ----

    /** Built in passes like the partner routes: a draft finds the latest give-up time, then the text quotes the real numbers. */
    private static AutoRoute secondTip() {
        AutoRoute draft = secondTip(GameRules.AUTO_DURATION_SEC, "");
        double giveUp = Math.floor(PartnerTipRoutes.latestGiveUp(draft.analyze()) * 10.0) / 10.0;
        RouteAnalysis a = secondTip(giveUp, "").analyze();
        String text = String.format(Locale.ROOT, "A TEST OF THE SECOND TIP. It needs a partner (or a person) that tips our HIVE EARLY: the plan assumes the "
                        + "audience cell is tipped by %.1f s (the match routes assume %.0f s), and a tip as late as %.1f s still works. The robot starts on the rear "
                        + "wall left of the rear-wall FLOWER, drives below the FLOWER to the spot where its LEFT wheel lines up with that FLOWER and waits until the "
                        + "camera has SEEN the rear cell come up and stay steady. Then it fires its 4 pre-loads into it (the cell holds no NECTAR, so 4 do not tip it), "
                        + "takes the 4 POLLEN of the FLOWER (straight in, the wheel slides into the bottom POLLEN and back 4 times, the POLLEN outboard of the wheel, "
                        + "straight back out to the same spot) and fires those 4 too: 8 POLLEN in an empty cell is the second tip (+20, no spare: all 8 must land). "
                        + "Then it parks in the LOADING ZONE. The route ends at %.1f s. POINTS: LEAVE 3 + PARK 5 + our tip 20 = %d (the partner's first tip is 20 more "
                        + "for the alliance, not counted). If the tip is not seen by %.1f s the robot skips both volleys (it still holds 4, so the pick-up takes "
                        + "nothing) and parks. WHAT TO WATCH: the FLOWER pick-up, the time of each part, and how many of the 8 land (real robots land about 6 in 10, "
                        + "so 8 of 8 is rare: a test, not a match plan).",
                a.partnerTipSec(), BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC, a.latestPartnerTipSec(), a.totalSeconds(), a.points(), giveUp);
        return secondTip(giveUp, text);
    }

    private static AutoRoute secondTip(double giveUpSec, String description) {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 shot = REAR_FLOWER_LINE_UP;
        double[] park = PartnerTipRoutes.PARK_1;
        return AutoRoute.builder(SECOND_TIP)
                .partnerTipsFirst(SECOND_TIP_PARTNER_SEC)
                .title("TEST: partner tips by " + PartnerTipRoutes.seconds(SECOND_TIP_PARTNER_SEC)
                        + ", shoot 4, take 4 at the FLOWER behind the cell, shoot 4 more (second tip), park")
                .description(description)
                .startTile(TileGrid.nameAt(B6_START.x, B6_START.y))
                .start(B6_START.x, B6_START.y, B6_START.headingDegrees())
                    .note("Front edge ON the rear wall, facing it, in tile B6, left of the rear-wall FLOWER: the same start as the B6 partner route.")
                .driveConstant(B6_START.x, shot.y, 90.0).label("off the wall")
                    .note("Straight away from the wall, keeping the heading, so the front leaves the FLOWER's side before the robot goes east.")
                .driveConstant(shot.x, shot.y, 90.0).label("below the FLOWER")
                    .note("East below the FLOWER plate (the front edge " + PartnerTipRoutes.oneDecimal(FieldGeometry.SIZE_IN - FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN
                            - (shot.y + FRONT)) + " in below it) to the spot where the LEFT wheel lines up with the FLOWER. The ball leaves "
                            + PartnerTipRoutes.standoffText(shot.x, shot.y, 90.0) + " in from the rear cell's aim point. That is less than "
                            + PartnerTipRoutes.oneDecimal(BioBuzzConstants.Shooter.RANGE_MARGIN_IN) + " in inside the shot table, so each volley first "
                            + "steps to a spot the planner picks (a small camera range error would refuse every shot here).")
                .waitForTip(giveUpSec).note(PartnerTipRoutes.waitNote(giveUpSec))
                .shootUp(shot.x, shot.y, 90.0, 4)
                    .note("4 POLLEN into the empty cell that came up: they do not tip it (it needs 8). Half of the second tip.")
                .intakeFlower(flower[0], flower[1], IntakeWheel.LEFT, GameRules.FLOWER_POLLEN)
                    .note("The rear-wall FLOWER, straight ahead: the robot drives straight in slowly, slides its LEFT wheel into the bottom POLLEN and back "
                            + "4 times (the POLLEN outboard of the wheel) and backs straight out to the shooting spot. The LEFT wheel is forced: its line-up "
                            + "spot is the shooting spot.")
                .shootUp(shot.x, shot.y, 90.0, 4)
                    .note("4 more into the same cell: 4 + 4 = 8 POLLEN, the second tip. No spare: an empty cell is planned with exactly 8.")
                .driveConstant(SelfTipRoutes.CORRIDOR_X, shot.y, 90.0).label("away from the cell")
                    .note("West along the rear side first, staying high, so the robot keeps clear of what falls out of the cell that just tipped (G409).")
                .driveLinear(park[0], park[1], park[2]).label("to zone").note(PartnerTipRoutes.zoneNote())
                .park(park[0], park[1], park[2]).note(PartnerTipRoutes.parkNote(park))
                .build();
    }
}
