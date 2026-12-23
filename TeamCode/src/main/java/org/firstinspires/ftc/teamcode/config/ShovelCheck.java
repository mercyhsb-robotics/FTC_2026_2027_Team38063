package org.firstinspires.ftc.teamcode.config;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Robot;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel;

/** The INIT check's rules between two shovel settings: the shovel must never swing, jog or drive into the FLOWER. */
final class ShovelCheck {
    /** MEASURED: field-side face of the FLOWER's vertical bar, from the wall (in), just above the tile. */
    static final double FLOWER_BAR_FACE_FROM_WALL_IN = 1.5;
    /** Smallest gap from the shovel tip to that bar at the end of the drive in (in), so the jog swings up clear of it. */
    static final double SHOVEL_BAR_GAP_MIN_IN = 0.25;

    private ShovelCheck() {
    }

    /** EXTENDED must be inside the servo's travel, or the shovel silently stops short. */
    static void checkServoTravel(ConstantsCheck.Report r, boolean isError) {
        if (Shovel.STOP_SERVO_DEG + Shovel.EXTENDED_DEG > Shovel.SERVO_RANGE_DEG) {
            (isError ? r.errors : r.warnings).add(text("Shovel.STOP_SERVO_DEG + Shovel.EXTENDED_DEG = %.0f + %.0f deg is past the servo's %.0f deg:"
                    + " the shovel stops short of EXTENDED.", Shovel.STOP_SERVO_DEG, Shovel.EXTENDED_DEG, Shovel.SERVO_RANGE_DEG));
        }
    }

    /** The FLOWER collect (BioBuzzRobot and AUTO), with the numbers of the shovel on the robot (Shovel.VERSION). */
    static void checkCollect(ConstantsCheck.Report r) {
        double standoff = Shovel.COLLECT_STANDOFF_IN;
        double driveIn = Shovel.driveInMaxIn();
        String driveInName = Shovel.settingName("COLLECT_DRIVE_IN_MAX_IN");
        if (Shovel.jogDeg() > 0.0 && Shovel.EXTENDED_DEG - Shovel.jogDeg() < Shovel.STOWED_DEG) {
            r.errors.add(text("Shovel.EXTENDED_DEG - %s = %.0f - %.0f deg is below STOWED_DEG (%.0f deg): a jog would stow the shovel inside the FLOWER.",
                    Shovel.settingName("COLLECT_JOG_DEG"), Shovel.EXTENDED_DEG, Shovel.jogDeg(), Shovel.STOWED_DEG));
        }
        if (Shovel.COLLECT_ROLL_ALLOWANCE_IN >= driveIn) {
            r.errors.add("The roll allowance, Shovel.COLLECT_ROLL_ALLOWANCE_IN = " + Shovel.COLLECT_ROLL_ALLOWANCE_IN
                    + " in, is not less than the longest drive in, " + driveInName + " = " + driveIn
                    + " in: the FLOWER drive in would cut the power before it moves.");
        }
        if (driveIn > standoff) {
            r.errors.add("The longest drive in, " + driveInName + " = " + driveIn
                    + " in, is more than the gap it starts from, Shovel.COLLECT_STANDOFF_IN = " + standoff
                    + " in: the front would end over the FLOWER plate.");
        }
        // The planned end, not the power cut: the robot rolls on, so crediting COLLECT_ROLL_ALLOWANCE_IN would assume it does not.
        double tip = tipFromWallAfterDriveIn(standoff, driveIn);
        if (tip < FLOWER_BAR_FACE_FROM_WALL_IN + SHOVEL_BAR_GAP_MIN_IN - 1e-6) {
            r.errors.add(text("Shovel.COLLECT_STANDOFF_IN - %s = %.2f - %.2f in puts the extended"
                            + " shovel tip %.2f in from the wall, closer than %.2f in to the FLOWER's vertical bar (its face %.2f in from the wall):"
                            + " the jog would grind on the bar. Lower %s.", driveInName, standoff, driveIn, tip, SHOVEL_BAR_GAP_MIN_IN,
                    FLOWER_BAR_FACE_FROM_WALL_IN, driveInName.substring("Shovel.".length())));
        }
        checkSwingGap(r, standoff, AutoPlanning.Run.FLOWER_LINEUP_TOL_IN, AutoPlanning.Run.TURN_DONE_DEG);
        // Kinetic's lowest gap (4.5 in) is for the CURRENT shovel; V2 swings farther.
        if (Shovel.isV2() && Shovel.CLEAR_BEFORE_STOW_IN < Shovel.V2_COLLECT_SWING_GAP_MIN_IN) {
            r.errors.add(text("Shovel.CLEAR_BEFORE_STOW_IN (%.2f in) must be at least %.2f in with the v2 shovel: it swings in up to %.2f in past"
                    + " the front.", Shovel.CLEAR_BEFORE_STOW_IN, Shovel.V2_COLLECT_SWING_GAP_MIN_IN, swingPastFrontIn()));
        }
    }

    /**
     * The shovel goes out anywhere within {@code lineUpTolIn} and {@code turnDeg} of the collect spot, so the gap must hold the swing
     * past the front, that tolerance and the turned shovel corner (5.88 in today, 6.65 in with V2).
     */
    static void checkSwingGap(ConstantsCheck.Report r, double standoffIn, double lineUpTolIn, double turnDeg) {
        double swingIn = swingPastFrontIn();
        double cornerIn = Shovel.halfWidthIn() * Math.sin(Math.toRadians(turnDeg));
        double needIn = swingIn + lineUpTolIn + cornerIn;
        if (standoffIn < needIn) {
            r.errors.add(text("Shovel.COLLECT_STANDOFF_IN = %.2f in is too small for AutoPlanning.Run."
                            + "FLOWER_LINEUP_TOL_IN = %.2f in and TURN_DONE_DEG = %.1f deg: the shovel goes out up to that far off the spot and swings"
                            + " %.2f in past the front, so it could hit the FLOWER plate. Make the gap at least %.2f in or the tolerance smaller.",
                    standoffIn, lineUpTolIn, turnDeg, swingIn + cornerIn, needIn));
        }
    }

    /** Extended shovel tip from the wall (in) after a drive in that starts {@code standoffIn} from the FLOWER plate. */
    static double tipFromWallAfterDriveIn(double standoffIn, double driveInIn) {
        double shovelPastFront = Shovel.extendedReachIn() - Robot.FRONT_EXTENT_IN;
        return FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN + standoffIn - driveInIn - shovelPastFront;
    }

    private static double swingPastFrontIn() {
        return Shovel.swingReachIn() - Robot.FRONT_EXTENT_IN;
    }

    private static String text(String format, Object... args) {
        return String.format(Locale.ROOT, format, args);
    }
}
