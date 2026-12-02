package org.firstinspires.ftc.teamcode.logic.position;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The odometry poses of the last {@code spanSec} seconds, so a camera image can be matched to where the robot was when the image
 * was taken (the image is a little old when it arrives). Times in seconds, poses in the odometry frame. Pure Java (no FTC SDK).
 */
public final class OdomHistory {

    /** One saved pose and its time (s). */
    private static final class Sample {
        final double t;
        final Pose2 pose;

        Sample(double t, Pose2 pose) {
            this.t = t;
            this.pose = pose;
        }
    }

    private final double spanSec;
    // Oldest first.
    private final List<Sample> samples = new ArrayList<Sample>();

    /** Keeps at least {@code spanSec} seconds of poses. */
    public OdomHistory(double spanSec) {
        this.spanSec = spanSec;
    }

    /**
     * Saves the pose at time {@code t} (s). The same time again replaces the newest pose; an older time means the clock started
     * over, so everything is forgotten first. A null pose or NaN time is ignored.
     */
    public void add(double t, Pose2 pose) {
        if (pose == null || Double.isNaN(t)) {
            return;
        }
        if (!samples.isEmpty()) {
            double newest = samples.get(samples.size() - 1).t;
            if (t < newest) {
                samples.clear();
            } else if (t == newest) {
                samples.remove(samples.size() - 1);
            }
        }
        samples.add(new Sample(t, pose));
        // Drop the oldest while the next one still covers the whole span (so at(t - span) still has a pose before it).
        int drop = 0;
        while (drop + 1 < samples.size() && samples.get(drop + 1).t <= t - spanSec) {
            drop++;
        }
        if (drop > 0) {
            samples.subList(0, drop).clear();
        }
    }

    /**
     * The pose at time {@code t} (s): a straight line between the two saved poses around it (heading turned the short way).
     * Before the oldest pose gives the oldest, after the newest gives the newest. Null if nothing is saved.
     */
    public Pose2 at(double t) {
        if (samples.isEmpty()) {
            return null;
        }
        Sample first = samples.get(0);
        Sample last = samples.get(samples.size() - 1);
        if (Double.isNaN(t) || t >= last.t) {
            return last.pose;
        }
        if (t <= first.t) {
            return first.pose;
        }
        // Newest first: camera images are usually only a few loops old.
        for (int i = samples.size() - 1; i > 0; i--) {
            Sample a = samples.get(i - 1);
            Sample b = samples.get(i);
            if (t >= a.t) {
                double f = (t - a.t) / (b.t - a.t);
                return new Pose2(a.pose.x + f * (b.pose.x - a.pose.x), a.pose.y + f * (b.pose.y - a.pose.y),
                        a.pose.heading + f * Angles.error(a.pose.heading, b.pose.heading));
            }
        }
        return first.pose;
    }

    /** How many poses are saved. */
    public int size() {
        return samples.size();
    }

    /** Time (s) of the oldest saved pose; NaN if none. */
    public double oldestTime() {
        return samples.isEmpty() ? Double.NaN : samples.get(0).t;
    }

    /** Time (s) of the newest saved pose; NaN if none. */
    public double newestTime() {
        return samples.isEmpty() ? Double.NaN : samples.get(samples.size() - 1).t;
    }

    /** Forgets every pose. */
    public void clear() {
        samples.clear();
    }
}
