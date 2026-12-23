package org.firstinspires.ftc.teamcode.logic.shooting;

import java.util.List;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;

/**
 * The aim point the camera last saw, kept in the odometry frame so the Pinpoint can carry it while no tag is in view.
 * An "aim" is {aim error (rad, counter-clockwise +), range (in) from the ball exit to the aim point}.
 */
final class CarriedAim {
    private final double launchForwardIn;
    private final double launchLeftIn;
    private boolean known;
    private double x;
    private double y;
    private double seenSec;

    /** Ball exit in the robot frame (in). */
    CarriedAim(double launchForwardIn, double launchLeftIn) {
        this.launchForwardIn = launchForwardIn;
        this.launchLeftIn = launchLeftIn;
    }

    void clear() {
        known = false;
    }

    boolean known() {
        return known;
    }

    /** True if the camera saw the aim point within {@code maxSec} (s). */
    boolean fresh(double nowSec, double maxSec) {
        return known && nowSec - seenSec <= maxSec;
    }

    /** Remembers the aim the camera measured from this pose. */
    void see(double nowSec, Pose2 pose, double[] aim) {
        double forward = forwardOf(aim[0], aim[1]);
        double left = leftOf(aim[0], aim[1]);
        x = pose.fieldX(forward, left);
        y = pose.fieldY(forward, left);
        seenSec = nowSec;
        known = true;
    }

    /** The aim from this pose. */
    double[] from(Pose2 pose) {
        return aim(pose.forwardOf(x, y) - launchForwardIn, pose.leftOf(x, y) - launchLeftIn);
    }

    /** The pose jumped to another frame: keep the aim point at the same place next to the robot. */
    void moveFrame(Pose2 before, Pose2 after) {
        double forward = before.forwardOf(x, y);
        double left = before.leftOf(x, y);
        x = after.fieldX(forward, left);
        y = after.fieldY(forward, left);
    }

    /**
     * The camera's aim NOW, after the robot turned {@code turnRad} since the image. Only the tag positions are from the image: the
     * analyzer's offset (tag row to aim point) already uses this loop's heading, so it is not turned.
     */
    double[] now(ClusterView view, List<TagObservation> tags, double turnRad) {
        double aimForward = forwardOf(view.aimErrorRad, view.rangeIn);
        double aimLeft = leftOf(view.aimErrorRad, view.rangeIn);
        // average tag position of this cell (in, robot frame at the image)
        double tagForward = 0.0;
        double tagLeft = 0.0;
        int n = 0;
        for (TagObservation t : tags) {
            if (view.cell.ownsTag(t.id) && t.hasPosition) {
                tagForward += t.forwardIn;
                tagLeft += t.leftIn;
                n++;
            }
        }
        tagForward = n == 0 ? aimForward : tagForward / n;
        tagLeft = n == 0 ? aimLeft : tagLeft / n;
        double offsetForward = aimForward - tagForward;
        double offsetLeft = aimLeft - tagLeft;
        double c = Math.cos(turnRad);
        double s = Math.sin(turnRad);
        return aim(c * tagForward + s * tagLeft + offsetForward - launchForwardIn,
                -s * tagForward + c * tagLeft + offsetLeft - launchLeftIn);
    }

    /** Aim point in the robot frame: it lies at bearing PI + aim error from the ball exit (the shooter fires out the back). */
    private double forwardOf(double aimErrorRad, double rangeIn) {
        return launchForwardIn - rangeIn * Math.cos(aimErrorRad);
    }

    private double leftOf(double aimErrorRad, double rangeIn) {
        return launchLeftIn - rangeIn * Math.sin(aimErrorRad);
    }

    /** The aim for a vector (in, robot frame) from the ball exit to the aim point. */
    private static double[] aim(double forward, double left) {
        return new double[]{Angles.error(Math.PI, Math.atan2(left, forward)), Math.hypot(forward, left)};
    }
}
