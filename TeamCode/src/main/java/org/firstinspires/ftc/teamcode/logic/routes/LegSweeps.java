package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.field.HiveSolid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Every geometric rule of one leg, swept over every pose ({@link Sweep}): in the field, out of the HIVE and FLOWER plates, own side,
 * and the pick-up rules for the FLOWER being emptied. Shared by {@link RouteValidator} and {@link WheelChoice}.
 */
final class LegSweeps {
    final Sweep.Result bounds;
    final Sweep.Result hive;
    final Sweep.Result side;
    /** The whole robot outline stays {@code SIDE_LINE_MARGIN_IN} on our side of the center line (AUTO opponent interference). */
    final Sweep.Result sideBody;
    /** One result per FLOWER plate; empty for the FLOWER being pressed (the next three rules judge that one). */
    final Sweep.Result[] flowers;
    final Sweep.Result chassis;
    final Sweep.Result pressing;
    final Sweep.Result otherWheel;
    /** True if the leg was checked against the exact HIVE solid (lane under the HIVE) instead of the whole keep-out box. */
    final boolean underHive;

    private LegSweeps(Sweep.Result bounds, Sweep.Result hive, Sweep.Result side, Sweep.Result sideBody, Sweep.Result[] flowers,
                      Sweep.Result chassis, Sweep.Result pressing, Sweep.Result otherWheel, boolean underHive) {
        this.bounds = bounds;
        this.hive = hive;
        this.side = side;
        this.sideBody = sideBody;
        this.flowers = flowers;
        this.chassis = chassis;
        this.pressing = pressing;
        this.otherWheel = otherWheel;
        this.underHive = underHive;
    }

    /**
     * Sweeps every rule over one leg. With a press, that FLOWER's plate is judged by the pick-up rules instead of the keep-out.
     * {@code underHive} allows the lane under the HIVE.
     */
    static LegSweeps run(final AllianceField f, DrivePath leg, FlowerPress press, final boolean underHive) {
        return run(f, leg, press, underHive, AutoPlanning.Checker.SIDE_LINE_MARGIN_IN);
    }

    /** Like {@link #run(AllianceField, DrivePath, FlowerPress, boolean)}, with the center-line margin {@code sideMargin} (in). */
    static LegSweeps run(final AllianceField f, DrivePath leg, FlowerPress press, final boolean underHive, final double sideMargin) {
        final HiveSolid solid = f.model().hiveSolid();
        final double laneMargin = AutoPlanning.Checker.HIVE_LANE_MARGIN_IN;
        // A wall may be touched, never entered.
        final double fieldTol = AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
        final Rect field = f.fieldRect();
        final Rect hiveKeepOut = f.hiveKeepOut();
        final double eps = PressRules.EPS;

        // Each rule is a depth (above 0 = broken); Sweep checks it along the whole leg.
        Sweep.Result bounds = Sweep.run(leg, PressRules.insideField(field, fieldTol, 0.0));
        Sweep.Result hive = Sweep.run(leg, new Sweep.Depth() {
            @Override
            public double at(Pose2 p) {
                if (underHive) {
                    // the exact solid with the lane margin; the lane itself is open
                    return laneMargin - solid.signedGap(Footprint.of(p)) - eps;
                }
                return -Footprint.of(p).signedGap(hiveKeepOut) - eps;
            }
        });
        Sweep.Result side = Sweep.run(leg, new Sweep.Depth() {
            @Override
            public double at(Pose2 p) {
                return f.pastCenterLine(p.x) - eps;
            }
        });
        Sweep.Result sideBody = Sweep.run(leg, new Sweep.Depth() {
            @Override
            public double at(Pose2 p) {
                // the corner deepest toward the other half, plus the margin (in)
                return f.bodyPastCenterLine(Footprint.of(p)) + sideMargin - eps;
            }
        });
        Sweep.Result[] flowers = new Sweep.Result[f.flowerPlates().size()];
        for (int i = 0; i < flowers.length; i++) {
            final Rect keepOut = f.flowerKeepOut(i);
            flowers[i] = (press != null && press.flower == i) ? new Sweep.Result() : Sweep.run(leg, new Sweep.Depth() {
                @Override
                public double at(Pose2 p) {
                    return -Footprint.of(p).signedGap(keepOut) - eps;
                }
            });
        }
        Sweep.Result chassis = new Sweep.Result();
        Sweep.Result pressing = new Sweep.Result();
        Sweep.Result otherWheel = new Sweep.Result();
        if (press != null) {
            // I2: the body stays off the plate and its clearance, even while turning. Not with the release spot the drive team
            // measured on the field (2026-12-11): there the chassis edge reaches over the CAD plate; G418 allows touching a FLOWER
            // while taking POLLEN, so this keep-out is only our own margin.
            // I3 (stop line): the pressing wheel may enter the plate, never past the POLLEN center line. The measured spot puts the
            // wheel front 2 in from the wall, past that line on purpose, so it skips this check too.
            if (Double.isNaN(press.spec.releaseTipFromWallIn)) {
                chassis = Sweep.run(leg, PressRules.chassisOffPlate(f.flowerChassisKeepOut(press.flower), press.spec.intakeReachIn, 0.0));
                pressing = Sweep.run(leg, PressRules.wheelShortOfStopLine(press.wheel, f.flowerPressZone(press.flower), 0.0));
            }
            // I3: the other wheel never enters the plate
            otherWheel = Sweep.run(leg, PressRules.wheelOffPlate(press.wheel.other(), f.flowerKeepOut(press.flower), 0.0));
        }
        return new LegSweeps(bounds, hive, side, sideBody, flowers, chassis, pressing, otherWheel, underHive);
    }

    /** Every result: the fixed rules first, then one per FLOWER. */
    private List<Sweep.Result> all() {
        List<Sweep.Result> all = new ArrayList<Sweep.Result>(Arrays.asList(bounds, hive, side, sideBody, chassis, pressing, otherWheel));
        all.addAll(Arrays.asList(flowers));
        return all;
    }

    /** The pose where a sweep gave up because the heading jumps ({@link Sweep.Result#unprovable}), or null if all are proven. */
    Pose2 unprovablePose() {
        for (Sweep.Result r : all()) {
            if (r.unprovable) {
                return r.unprovablePose;
            }
        }
        return null;
    }

    /** True if any rule is broken anywhere on the leg. */
    boolean broken() {
        for (Sweep.Result r : all()) {
            if (r.broken()) {
                return true;
            }
        }
        return false;
    }

    /** The first broken rule in plain words, or an empty string if none is broken. */
    String firstProblem() {
        if (bounds.broken()) {
            return "the robot would leave the field (by up to " + oneDecimal(bounds.worst + AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN) + " in)";
        }
        if (hive.broken()) {
            return "the robot would run into the HIVE keep-out";
        }
        if (side.broken()) {
            return "the robot center would cross the center line into the opponent half (G402)";
        }
        if (sideBody.broken()) {
            return "the robot would reach over the center line into the opponent half (G402)";
        }
        for (int i = 0; i < flowers.length; i++) {
            if (flowers[i].broken()) {
                return "the robot would run into the plate of FLOWER " + (i + 1);
            }
        }
        if (chassis.broken()) {
            return "the chassis would come " + oneDecimal(chassis.worst) + " in too close to the plate";
        }
        if (pressing.broken()) {
            return "the pressing wheel would go " + oneDecimal(pressing.worst) + " in past the stop line";
        }
        if (otherWheel.broken()) {
            return "the other wheel would enter the plate";
        }
        return "";
    }

    private static String oneDecimal(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }
}
