package org.firstinspires.ftc.teamcode.dashboard;

import java.util.function.BooleanSupplier;

import com.kinetic.Kinetic;
import com.kinetic.KineticMechanismView;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;

/**
 * Drawings for the Kinetic app: the planned shot on the field ("Field/Shot") and the gate and shovel ("Gate and shovel/State").
 * Commanded values only (no hub reads). Drawn only when something changed and a laptop is connected; never throws.
 */
public final class RobotDrawings {
    /** The shot is drawn again when the hold pose moved more than this (in, rad). */
    private static final double REDRAW_IN = 0.5;
    private static final double REDRAW_RAD = Math.toRadians(1.0);
    /** Points on each arc of the range band. */
    private static final int ARC_POINTS = 13;
    /** DRAWING: shovel pivot ahead of the center of rotation and above the floor (in, CAD). */
    private static final double SHOVEL_PIVOT_FORWARD_IN = 6.76;
    private static final double SHOVEL_PIVOT_UP_IN = 4.23;
    /** DRAWING: gate arm length (in). */
    private static final double GATE_ARM_IN = 4.0;

    /** Is a laptop connected? Tests replace it. */
    static BooleanSupplier connected = Kinetic::isDashboardConnected;

    // The shot drawn now (null = none).
    private static Pose2 shotPose;
    private static CellSpec shotCell;
    // Gate angle and shovel angle last sent (deg).
    private static double sentGateDeg = Double.NaN;
    private static double sentShovelDeg = Double.NaN;

    private RobotDrawings() {
    }

    /**
     * The shot auto-score plans: the line from the launch point (robot at {@code hold}) to the cell, the range band it may shoot from and
     * the keep-out around the HIVE. {@code hold} null = keep what is drawn.
     */
    public static void shot(Pose2 hold, CellSpec cell, ScoringPlanner.Config cfg, Rect hive) {
        if (hold == null || cell == null || (cell == shotCell && !moved(hold))) {
            return;
        }
        DashboardHooks.send(() -> {
            if (!connected.getAsBoolean()) {
                return;
            }
            Point2 from = RouteShotGeometry.launchPoint(hold);
            Point2 to = RouteShotGeometry.aimPoint(cell);
            Rect keepOut = hive.inflate(AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN);
            Kinetic.field("Shot")
                    .poly(rangeBand(cell, cfg), "#22c55e", "#22c55e22")
                    .rect(keepOut.minX, keepOut.minY, keepOut.maxX - keepOut.minX, keepOut.maxY - keepOut.minY, "#ef4444")
                    .line(new double[]{from.x, from.y, to.x, to.y}, "#3b82f6", 3.0, true)
                    .send();
            shotPose = hold;
            shotCell = cell;
        });
    }

    /** Takes the shot off the field (auto-score ended). */
    public static void clearShot() {
        if (shotPose != null) {
            DashboardHooks.send(() -> {
                Kinetic.field("Shot").send();     // an empty drawing replaces the old one
                shotPose = null;
                shotCell = null;
            });
        }
    }

    private static boolean moved(Pose2 hold) {
        return shotPose == null || hold.distanceTo(shotPose) > REDRAW_IN || Math.abs(hold.heading - shotPose.heading) > REDRAW_RAD;
    }

    /** {x, y, ...} (in) of the area in front of the cell where the launch point may be: its cone between the two ranges. */
    static double[] rangeBand(CellSpec cell, ScoringPlanner.Config cfg) {
        double half = Math.toRadians(cfg.coneHalfAngleDeg);
        double[] xy = new double[4 * ARC_POINTS];
        for (int i = 0; i < ARC_POINTS; i++) {
            double a = cell.facingHeading - half + 2.0 * half * i / (ARC_POINTS - 1);
            int back = xy.length - 2 - 2 * i;      // the inner arc runs back, so the outline closes
            xy[2 * i] = cell.originX + cfg.rangeMaxIn * Math.cos(a);
            xy[2 * i + 1] = cell.originY + cfg.rangeMaxIn * Math.sin(a);
            xy[back] = cell.originX + cfg.rangeMinIn * Math.cos(a);
            xy[back + 1] = cell.originY + cfg.rangeMinIn * Math.sin(a);
        }
        return xy;
    }

    /** The gate arm (seen from behind) and the shovel (seen from the right, front to the right) at their commanded angles. */
    public static void mechanisms(boolean gateOpen, boolean shovelOut, boolean shovelLift) {
        double gate = 90.0 + (gateOpen ? BioBuzzConstants.Gate.OPEN_FROM_MIDDLE_DEG : BioBuzzConstants.Gate.CLOSED_FROM_MIDDLE_DEG);
        double fromStop = !shovelOut ? BioBuzzConstants.Shovel.STOWED_DEG
                : shovelLift ? Math.max(BioBuzzConstants.Shovel.STOWED_DEG, BioBuzzConstants.Shovel.EXTENDED_DEG - BioBuzzConstants.Shovel.jogDeg())
                : BioBuzzConstants.Shovel.EXTENDED_DEG;
        if (gate == sentGateDeg && fromStop == sentShovelDeg) {
            return;
        }
        DashboardHooks.send(() -> {
            if (!connected.getAsBoolean()) {
                return;
            }
            // Its length is the farthest reach of the swing; out, it points as far below level as its reach says.
            double length = BioBuzzConstants.Shovel.swingReachIn() - SHOVEL_PIVOT_FORWARD_IN;
            double outDeg = -Math.toDegrees(Math.acos((BioBuzzConstants.Shovel.extendedReachIn() - SHOVEL_PIVOT_FORWARD_IN) / length));
            double shovel = outDeg + BioBuzzConstants.Shovel.EXTENDED_DEG - fromStop;
            KineticMechanismView v = Kinetic.mechanismView("Gate and shovel", 18.0, 12.0);
            v.root("Gate pivot", 5.0, SHOVEL_PIVOT_UP_IN).ligament("Gate", GATE_ARM_IN, gate).angle(gate);
            v.root("Shovel pivot", 11.0, SHOVEL_PIVOT_UP_IN).ligament("Shovel", length, shovel).angle(shovel);
            v.send();
            sentGateDeg = gate;
            sentShovelDeg = fromStop;
        });
    }
}
