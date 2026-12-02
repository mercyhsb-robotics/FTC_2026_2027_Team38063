package org.firstinspires.ftc.teamcode.logic.geometry;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;

/**
 * Builds awkward TeleOp starts: the robot at a wall or in a corner, facing any way. Gap = free space (in) from robot to wall.
 * Walls: 0 audience (y = 0), 1 rear (y = field size), 2 red (x = 0), 3 blue (x = field size). Corner bits: 0 = far x, 1 = far y.
 */
public final class WallStarts {
    private WallStarts() {
    }

    /**
     * The robot against a wall, {@code gapIn} (in) from it. The pose is not the robot's center, so the pose-to-wall distance
     * depends on heading.
     *
     * @param wall       0 audience, 1 rear, 2 red, 3 blue
     * @param along      position along the wall (in): x for the audience and rear walls, y for the side walls
     * @param headingDeg facing direction (deg, 0 = +x, counter-clockwise positive)
     */
    public static Pose2 againstWall(FieldModel field, RobotShape robot, int wall, double along, double headingDeg, double gapIn) {
        double h = Math.toRadians(headingDeg);
        Rect box = Footprint.of(new Pose2(0.0, 0.0, h), robot).bounds();
        double far = field.size();
        switch (wall) {
            case 0:  return new Pose2(along, -box.minY + gapIn, h);
            case 1:  return new Pose2(along, far - box.maxY - gapIn, h);
            case 2:  return new Pose2(-box.minX + gapIn, along, h);
            default: return new Pose2(far - box.maxX - gapIn, along, h);
        }
    }

    /** The robot in a corner, {@code gapIn} (in) from both walls. */
    public static Pose2 inCorner(FieldModel field, RobotShape robot, int corner, double headingDeg, double gapIn) {
        double h = Math.toRadians(headingDeg);
        Rect box = Footprint.of(new Pose2(0.0, 0.0, h), robot).bounds();
        double far = field.size();
        double x = (corner & 1) == 0 ? -box.minX + gapIn : far - box.maxX - gapIn;
        double y = (corner & 2) == 0 ? -box.minY + gapIn : far - box.maxY - gapIn;
        return new Pose2(x, y, h);
    }

    /** Wall and corner starts: 12 headings (every 30 deg), gap 0 and 1.5 in, three spots per wall (30, center, 114 in), four corners. */
    public static List<Pose2> all(FieldModel field, RobotShape robot) {
        List<Pose2> out = new ArrayList<Pose2>();
        double[] gaps = {0.0, 1.5};
        double[] places = {30.0, FieldGeometry.CENTER_IN, 114.0};
        for (double gap : gaps) {
            for (int deg = -180; deg < 180; deg += 30) {
                for (int wall = 0; wall < 4; wall++) {
                    for (double along : places) {
                        out.add(againstWall(field, robot, wall, along, deg, gap));
                    }
                }
                for (int corner = 0; corner < 4; corner++) {
                    out.add(inCorner(field, robot, corner, deg, gap));
                }
            }
        }
        return out;
    }
}
