package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.HiveSolid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;

import static org.firstinspires.ftc.teamcode.logic.routes.RouteValidator.describe;
import static org.firstinspires.ftc.teamcode.logic.routes.RouteValidator.describeStep;
import static org.firstinspires.ftc.teamcode.logic.routes.RouteValidator.error;
import static org.firstinspires.ftc.teamcode.logic.routes.RouteValidator.in;
import static org.firstinspires.ftc.teamcode.logic.routes.RouteValidator.pose;
import static org.firstinspires.ftc.teamcode.logic.routes.RouteValidator.sec;

/** Route checks of every move: field, HIVE, FLOWERS, own side and the shovel. Legs are swept by {@link LegSweeps}. */
final class LegRules {
    private static final double EPS = 1e-9;

    private LegRules() {
    }

    /**
     * On our side at the start but closer than {@code SIDE_LINE_MARGIN_IN} to the center line
     * (G304.A allows it).
     */
    static boolean startInsideLineMargin(RouteAnalysis a) {
        double past = a.field().bodyPastCenterLine(Footprint.of(a.route().startPose()));
        return past <= EPS && past + AutoPlanning.Checker.SIDE_LINE_MARGIN_IN > EPS;
    }

    /**
     * Center-line margin (in) a leg must keep; step 1 from a start inside it only must not get
     * closer.
     */
    private static double lineMarginFor(RouteAnalysis a, RouteAnalysis.StepInfo info, DrivePath leg) {
        double margin = AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
        if (info.index != 1 || leg != (info.path != null ? info.path : info.approach) || !startInsideLineMargin(a)) {
            return margin;
        }
        double gap = -a.field().bodyPastCenterLine(Footprint.of(a.route().startPose()));
        return Math.max(0.0, Math.min(margin, gap));
    }

    /** A start inside the margin: step 1 must move the whole robot off the line. */
    private static void checkDeparture(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (info.index != 1 || !startInsideLineMargin(a)) {
            return;
        }
        double margin = AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
        DrivePath leg = info.path != null ? info.path : info.approach;
        if (leg == null) {
            out.add(error(info.index, Rule.SIDE_G402, describe(info) + ": the robot starts inside the " + in(margin) + " center-line margin "
                    + "and this step does not move it off the line. Make step 1 a move that ends " + in(margin) + " or more from the line "
                    + "(AutoPlanning.Checker.SIDE_LINE_MARGIN_IN): in AUTO the WHOLE robot stays on its side"));
            return;
        }
        Pose2 end = leg.end();
        double past = a.field().bodyPastCenterLine(Footprint.of(end));
        if (past + margin > EPS) {
            out.add(error(info.index, Rule.SIDE_G402, describe(info) + ": the first move from a start on the center line ends only "
                    + in(Math.max(0.0, -past)) + " from the line at " + pose(end) + "; it must end " + in(margin) + " or more from it "
                    + "(AutoPlanning.Checker.SIDE_LINE_MARGIN_IN)"));
        }
    }

    // Legs stay in the field, out of the HIVE and FLOWER plates, and on our side (G402).
    // Exceptions: a FLOWER collect and a DRIVE with allowUnderHive.

    static void check(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        checkDeparture(a, info, out);
        FlowerCollectPlan collect = info.collect;
        DrivePath leg = info.path != null ? info.path : info.approach;
        if (leg != null) {
            checkLeg(a, info, leg, describe(info), null, out);
        }
        if (collect != null) {
            // only here may the front touch this FLOWER's plate
            String pickup = describeStep(info);
            checkLeg(a, info, collect.driveIn, pickup + ", the straight drive in with the shovel out", collect, out);
            checkLeg(a, info, collect.backOut, pickup + ", the straight back-out with the shovel out", collect, out);
            checkCollect(a, info, collect, out);
        }
        StraightPickup straight = info.straightPickup;
        if (straight != null) {
            // the GARDEN wiggle stays on these two lines, so they cover it
            String pickup = describeStep(info);
            checkLeg(a, info, straight.approach, pickup + ", the straight drive in to the pick-up pose", null, out);
            checkLeg(a, info, straight.retreatPath, pickup + ", the straight back-out to the line-up pose", null, out);
        }
    }

    /** Sweeps every rule over one leg. With a {@code collect}, the shovel is out. */
    private static void checkLeg(RouteAnalysis a, RouteAnalysis.StepInfo info, DrivePath leg, String what, FlowerCollectPlan collect,
                          List<Issue> out) {
        final AllianceField f = a.field();
        // only the planned path of a DRIVE may use the lane under the HIVE
        final boolean underHive = info.step instanceof Step.Drive && ((Step.Drive) info.step).allowsUnderHive() && leg == info.path;
        final HiveSolid solid = f.model().hiveSolid();
        final double laneMargin = AutoPlanning.Checker.HIVE_LANE_MARGIN_IN;
        final double fieldTol = AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
        double jumpArc = leg.headingJumpArc();
        if (!Double.isNaN(jumpArc)) {
            // a heading jump cannot be swept: report only that
            out.add(pathShapeError(info, what, leg.poseAt(jumpArc)));
            return;
        }
        final double lineMargin = lineMarginFor(a, info, leg);
        LegSweeps sweeps = LegSweeps.run(f, leg, collect, underHive, lineMargin);
        Sweep.Result bounds = sweeps.bounds;
        Sweep.Result hive = sweeps.hive;
        Sweep.Result side = sweeps.side;
        Sweep.Result[] flowers = sweeps.flowers;

        Pose2 unprovable = sweeps.unprovablePose();
        if (unprovable != null) {
            out.add(pathShapeError(info, what, unprovable));       // a gap that could not be proven clear
        }
        if (bounds.broken()) {
            out.add(error(info.index, Rule.FIELD_BOUNDS, what + ": the robot footprint leaves the field by up to "
                    + in(bounds.worst + fieldTol + EPS) + " (first at " + pose(bounds.firstPose) + "); a robot cannot drive or turn through"
                    + " a wall"));
        }
        if (hive.broken() && underHive) {
            out.add(error(info.index, Rule.HIVE_KEEPOUT, what + ": the robot footprint comes within " + in(laneMargin) + " of the HIVE's foot bars or"
                    + " leg stubs (it may drive under the HIVE, along the lane between the feet, but it needs " + in(laneMargin)
                    + " to spare on both sides) from " + in(hive.firstArc) + " to " + in(hive.lastArc) + " along the move, first at "
                    + pose(hive.firstPose) + "; the lane is " + in(solid.narrowestLane()[1] - solid.narrowestLane()[0]) + " wide where the leg stubs"
                    + " narrow it, x " + in(solid.narrowestLane()[0]) + " to " + in(solid.narrowestLane()[1])));
        } else if (hive.broken()) {
            out.add(error(info.index, Rule.HIVE_KEEPOUT, what + ": the robot footprint enters the HIVE frame keep-out ("
                    + "frame + " + in(AutoPlanning.Checker.HIVE_KEEPOUT_MARGIN_IN) + ") from "
                    + in(hive.firstArc) + " to " + in(hive.lastArc) + " along the move, first at " + pose(hive.firstPose)
                    + "; a robot is kept out of the whole HIVE unless the DRIVE says allowUnderHive"));
        }
        for (int i = 0; i < flowers.length; i++) {
            if (flowers[i].broken() && collect != null && collect.flower == i) {
                out.add(error(info.index, Rule.FLOWER_COLLECT, what + ": the robot's front goes over the plate of FLOWER " + (i + 1)
                        + " it collects, by up to " + in(flowers[i].worst + EPS) + " (first at " + pose(flowers[i].firstPose)
                        + "); only the shovel goes under the FLOWER, the front stops at the plate edge"));
            } else if (flowers[i].broken()) {
                out.add(error(info.index, Rule.FLOWER_KEEPOUT, what + ": the robot footprint comes within "
                        + in(AutoPlanning.Checker.FLOWER_KEEPOUT_MARGIN_IN) + " of the plate of FLOWER " + (i + 1) + " (first at "
                        + pose(flowers[i].firstPose) + "); only a FLOWER collect may bring the front up to the plate of the FLOWER it collects"));
            }
        }
        if (sweeps.shovelBounds.broken()) {
            out.add(error(info.index, Rule.FIELD_BOUNDS, what + ": the extended shovel leaves the field by up to "
                    + in(sweeps.shovelBounds.worst + fieldTol + EPS) + " (first at " + pose(sweeps.shovelBounds.firstPose) + ")"));
        }
        if (sweeps.shovelHive.broken()) {
            out.add(error(info.index, Rule.HIVE_KEEPOUT, what + ": the extended shovel enters the HIVE frame keep-out (first at "
                    + pose(sweeps.shovelHive.firstPose) + ")"));
        }
        for (int i = 0; i < sweeps.shovelFlowers.length; i++) {
            if (sweeps.shovelFlowers[i].broken()) {
                out.add(error(info.index, Rule.FLOWER_KEEPOUT, what + ": the extended shovel runs into the plate of FLOWER " + (i + 1)
                        + " (first at " + pose(sweeps.shovelFlowers[i].firstPose) + "); it may only go under the FLOWER it collects"));
            }
        }
        if (side.broken()) {
            out.add(error(info.index, Rule.SIDE_G402, what + ": the robot center crosses the center line into the opponent"
                    + " half by up to " + in(side.worst + EPS) + " (first at " + pose(side.firstPose) + "); in AUTO a "
                    + a.route().alliance() + " robot must stay on its own side"));
        } else if (sweeps.sideBody.broken()) {
            // the center is fine but a corner reaches over
            double margin = AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
            double past = sweeps.sideBody.worst - lineMargin + EPS;
            String how = past > 0.0 ? "reaches " + in(past) + " past the center line into the opponent half"
                    : "comes within " + in(-past) + " of the center line";
            out.add(error(info.index, Rule.SIDE_G402, what + ": the robot outline " + how + " (first at " + pose(sweeps.sideBody.firstPose)
                    + "); in AUTO columns A-C are red and D-F blue, so the WHOLE robot stays at least " + in(margin) + " on the "
                    + a.route().alliance() + " side (AutoPlanning.Checker.SIDE_LINE_MARGIN_IN). Going into the other side is a MAJOR FOUL"));
        }
    }

    private static Issue pathShapeError(RouteAnalysis.StepInfo info, String what, Pose2 at) {
        return error(info.index, Rule.PATH_SHAPE, what + ": the robot's heading JUMPS near " + pose(at) + ", so the robot cannot follow this path and no check can say"
                + " where it is during the jump. A path that turns back on itself does this (a via point past the target, or in a line with it, in a tangent"
                + " mode), and so does a leg that keeps facing a point and drives through that point. A via point only bends the path toward it: it is not a"
                + " point to pass through");
    }

    /**
     * The shovel swinging out at the spot and in at the clear pose (into the next step) may only
     * have its own FLOWER ahead.
     */
    private static void checkCollect(RouteAnalysis a, RouteAnalysis.StepInfo info, FlowerCollectPlan collect, List<Issue> out) {
        AllianceField f = a.field();
        String what = describeStep(info) + " at FLOWER " + (collect.flower + 1);
        Pose2[] poses = {collect.spot, collect.clear};
        String[] names = {"swings out", "swings in"};
        for (int k = 0; k < poses.length; k++) {
            if (k == 1 && poses[1].distanceTo(poses[0]) < EPS) {
                break;
            }
            List<String> hits = ShovelClearance.swingHits(f, collect.flower, poses[k]);
            if (!hits.isEmpty()) {
                out.add(error(info.index, Rule.FLOWER_COLLECT, what + ": the shovel " + names[k] + " at " + pose(poses[k]) + " and reaches "
                        + in(BioBuzzConstants.Shovel.swingReachIn()) + " ahead of the robot center, into or within " + in(BioBuzzConstants.Shovel.WALL_GUARD_MARGIN_IN)
                        + " (Shovel.WALL_GUARD_MARGIN_IN) of " + String.join(", ", hits) + "; only the FLOWER it collects may be in front of it"));
            }
        }
        checkShovelStaysOut(a, info, collect, out);
        // the next step starts while the shovel swings in
        RouteAnalysis.StepInfo next = nextMoving(a, info);
        DrivePath leg = next == null ? null : next.path != null ? next.path : next.approach;
        if (leg == null || collect.stowFirst) {
            return;
        }
        double stowSec = BioBuzzConstants.Shovel.extendSec();
        for (Pose2 p : ShovelClearance.legStartPoses(leg, stowSec)) {
            List<String> hits = ShovelClearance.swingHits(f, collect.flower, p);
            if (!hits.isEmpty()) {
                out.add(error(next.index, Rule.FLOWER_COLLECT, describe(next) + ": starts while the shovel still swings in after the collect at"
                        + " FLOWER " + (collect.flower + 1) + " (about " + String.format(Locale.ROOT, "%.2f", stowSec) + " s); at " + pose(p) + " the shovel reaches into or within "
                        + in(BioBuzzConstants.Shovel.WALL_GUARD_MARGIN_IN) + " (Shovel.WALL_GUARD_MARGIN_IN) of " + String.join(", ", hits)
                        + ". Start this step straighter or farther from the FLOWER"));
                return;
            }
        }
    }

    private static RouteAnalysis.StepInfo nextMoving(RouteAnalysis a, RouteAnalysis.StepInfo info) {
        for (int j = info.index + 1; j < a.steps().size(); j++) {
            if (!a.step(j).skipped) {
                return a.step(j);
            }
        }
        return null;
    }

    /**
     * While the shovel stays out after backing clear (side wiggle, AUTO stay-down) it keeps the
     * wall guard margin.
     */
    private static void checkShovelStaysOut(RouteAnalysis a, RouteAnalysis.StepInfo info, FlowerCollectPlan collect, List<Issue> out) {
        AllianceField f = a.field();
        double margin = BioBuzzConstants.Shovel.WALL_GUARD_MARGIN_IN;
        String what = describeStep(info) + " at FLOWER " + (collect.flower + 1);
        for (Pose2 p : ShovelClearance.sideWigglePoses(collect.clear, collect.sideWiggleIn)) {
            ShovelClearance.Gap g = ShovelClearance.nearest(f, p, collect.flower);
            if (g.gapIn < margin) {
                out.add(error(info.index, Rule.FLOWER_COLLECT, what + ": in the side-to-side wiggle at " + pose(p) + " the shovel, still out,"
                        + " is only " + in(g.gapIn) + " from " + g.what() + " (it swings in up to " + in(BioBuzzConstants.Shovel.swingReachIn())
                        + " ahead of the robot center), inside the " + in(margin) + " wall guard margin (Shovel.WALL_GUARD_MARGIN_IN): the guard"
                        + " would stow it early. Lower " + BioBuzzConstants.Shovel.settingName("COLLECT_SIDE_WIGGLE_IN")
                        + " or collect this FLOWER from farther out"));
                return;
            }
        }
        if (collect.stowFirst || BioBuzzConstants.Shovel.AUTO_STOW_DELAY_SEC <= 0.0) {
            return;
        }
        RouteAnalysis.StepInfo next = nextMoving(a, info);
        DrivePath leg = next == null ? null : next.path != null ? next.path : next.approach;
        double stayDown = Math.min(BioBuzzConstants.Shovel.AUTO_STOW_DELAY_SEC,
                ShovelClearance.stayDownMaxSec(f, collect.clear, leg, ShovelClearance.STAY_DOWN_CAP_SEC, margin));
        if (stayDown <= 0.0) {
            return;
        }
        List<Pose2> poses = leg == null ? Collections.singletonList(collect.clear)
                : ShovelClearance.legStartPoses(leg, stayDown + BioBuzzConstants.Shovel.extendSec());
        for (Pose2 p : poses) {
            ShovelClearance.Gap g = ShovelClearance.nearest(f, p, -1);
            if (g.gapIn < margin) {
                out.add(error(next != null ? next.index : info.index, Rule.FLOWER_COLLECT, what + ": the shovel stays down "
                        + sec(stayDown) + " (Shovel.AUTO_STOW_DELAY_SEC) and swings in at the start of the next step; at " + pose(p)
                        + " it is only " + in(g.gapIn) + " from " + g.what() + ", inside the " + in(margin) + " wall guard margin"
                        + " (Shovel.WALL_GUARD_MARGIN_IN)"));
                return;
            }
        }
    }
}
