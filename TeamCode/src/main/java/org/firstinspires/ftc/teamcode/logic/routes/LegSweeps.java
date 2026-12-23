package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.field.HiveSolid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Every geometric rule of one leg, swept over every pose: field, HIVE, FLOWER plates, own side and,
 * on a collect leg, the shovel.
 */
final class LegSweeps {
    static final double EPS = 1e-9;

    final Sweep.Result bounds;
    final Sweep.Result hive;
    final Sweep.Result side;
    /** The whole outline stays {@code SIDE_LINE_MARGIN_IN} on our side of the center line. */
    final Sweep.Result sideBody;
    /**
     * Per FLOWER plate keep-out; the collected FLOWER is judged by its bare plate (may touch, not
     * go over).
     */
    final Sweep.Result[] flowers;
    /** Collect legs only: the extended shovel. */
    final Sweep.Result shovelBounds;
    final Sweep.Result shovelHive;
    final Sweep.Result[] shovelFlowers;
    private LegSweeps(Sweep.Result bounds, Sweep.Result hive, Sweep.Result side, Sweep.Result sideBody, Sweep.Result[] flowers,
                      Sweep.Result shovelBounds, Sweep.Result shovelHive, Sweep.Result[] shovelFlowers) {
        this.bounds = bounds;
        this.hive = hive;
        this.side = side;
        this.sideBody = sideBody;
        this.flowers = flowers;
        this.shovelBounds = shovelBounds;
        this.shovelHive = shovelHive;
        this.shovelFlowers = shovelFlowers;
    }

    /**
     * Sweeps every rule with the center-line margin {@code sideMargin} (in). {@code collect} !=
     * null: a straight drive with the shovel out.
     */
    static LegSweeps run(AllianceField f, DrivePath leg, FlowerCollectPlan collect, boolean underHive, double sideMargin) {
        HiveSolid solid = f.model().hiveSolid();
        double laneMargin = AutoPlanning.Checker.HIVE_LANE_MARGIN_IN;
        // a wall may be touched, never entered
        double fieldTol = AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
        Rect field = f.fieldRect();
        Rect hiveKeepOut = f.hiveKeepOut();

        // a depth above 0 breaks the rule
        Sweep.Result bounds = Sweep.run(leg, p -> Footprint.of(p).signedOvershoot(field) - fieldTol - EPS);
        Sweep.Result hive = Sweep.run(leg, p -> {
            if (underHive) {
                // the exact HIVE solid; the lane itself is open
                return laneMargin - solid.signedGap(Footprint.of(p)) - EPS;
            }
            return -Footprint.of(p).signedGap(hiveKeepOut) - EPS;
        });
        Sweep.Result side = Sweep.run(leg, p -> f.pastCenterLine(p.x) - EPS);
        Sweep.Result sideBody = Sweep.run(leg, p -> f.bodyPastCenterLine(Footprint.of(p)) + sideMargin - EPS);
        int collected = collect == null ? -1 : collect.flower;
        Sweep.Result[] flowers = new Sweep.Result[f.flowerPlates().size()];
        for (int i = 0; i < flowers.length; i++) {
            Rect keepOut = i == collected ? f.flowerPlate(i) : f.flowerKeepOut(i);
            flowers[i] = Sweep.run(leg, p -> -Footprint.of(p).signedGap(keepOut) - EPS);
        }
        Sweep.Result shovelBounds = new Sweep.Result();
        Sweep.Result shovelHive = new Sweep.Result();
        Sweep.Result[] shovelFlowers = new Sweep.Result[flowers.length];
        for (int i = 0; i < shovelFlowers.length; i++) {
            shovelFlowers[i] = new Sweep.Result();
        }
        if (collect != null) {
            shovelBounds = Sweep.run(leg, p -> Footprint.shovelOut(p).signedOvershoot(field) - fieldTol - EPS);
            shovelHive = Sweep.run(leg, p -> -Footprint.shovelOut(p).signedGap(hiveKeepOut) - EPS);
            for (int i = 0; i < shovelFlowers.length; i++) {
                if (i == collected) {
                    continue;       // the shovel goes under this FLOWER on purpose
                }
                Rect keepOut = f.flowerKeepOut(i);
                shovelFlowers[i] = Sweep.run(leg, p -> -Footprint.shovelOut(p).signedGap(keepOut) - EPS);
            }
        }
        return new LegSweeps(bounds, hive, side, sideBody, flowers, shovelBounds, shovelHive, shovelFlowers);
    }

    private List<Sweep.Result> all() {
        List<Sweep.Result> all = new ArrayList<Sweep.Result>(Arrays.asList(bounds, hive, side, sideBody, shovelBounds, shovelHive));
        all.addAll(Arrays.asList(flowers));
        all.addAll(Arrays.asList(shovelFlowers));
        return all;
    }

    /** The pose where a sweep gave up because the heading jumps, or null. */
    Pose2 unprovablePose() {
        for (Sweep.Result r : all()) {
            if (r.unprovable) {
                return r.unprovablePose;
            }
        }
        return null;
    }
}
