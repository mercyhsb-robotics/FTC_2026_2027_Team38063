package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The end of the own LOADING ZONE to park at, as the drive team sees it (the same words for both
 * alliances).
 */
public enum ParkSide {
    /** Corner end (RED frame: high y). */
    LEFT("LEFT", "corner end"),
    /** HIVE end (RED frame: low y). */
    RIGHT("RIGHT", "HIVE end");

    public final String label;
    public final String zoneEnd;

    ParkSide(String label, String zoneEnd) {
        this.label = label;
        this.zoneEnd = zoneEnd;
    }

    public ParkSide other() {
        return this == LEFT ? RIGHT : LEFT;
    }

    public String text() {
        return label + " (" + zoneEnd + ")";
    }

    /** The side a RED-frame park pose is on. */
    public static ParkSide of(Pose2 redPark) {
        double middle = (FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN) / 2.0;
        return redPark.y < middle ? RIGHT : LEFT;
    }

    /** The side of a route's last PARK step; null if none. */
    public static ParkSide of(AutoRoute route) {
        AutoRoute red = route.forAlliance(Alliance.RED);
        Step.Park park = null;
        for (Step s : red.steps()) {
            if (s instanceof Step.Park) {
                park = (Step.Park) s;
            }
        }
        return park == null ? null : of(park.pose());
    }
}
