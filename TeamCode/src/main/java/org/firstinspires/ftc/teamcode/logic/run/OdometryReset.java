package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.KineticShadow;
import org.firstinspires.ftc.teamcode.logic.position.OdometryFix;

/**
 * Resets the odometry x, y once per shooting stop, standing still with the HIVE tags in view. The heading stays the Pinpoint's.
 * Also runs Kinetic's pose filter next to the odometry for the PoseCmp log lines (only with a shadow).
 */
final class OdometryReset {
    private final RouteExecutor run;
    private final OdometryFix fix;
    private boolean doneThisStop;
    /** Not before the robot has once left its start: there the odometry is the exact start pose. */
    private boolean leftStart;
    /** Null = no shadow. */
    KineticShadow shadow;
    private Pose2 shadowBeforeLoop;
    /** The odometry and the Kinetic pose as the robot first stood still at this stop (null = not yet). */
    private Pose2 curAtStill;
    private Pose2 shadowAtStill;

    OdometryReset(RouteExecutor run) {
        this.run = run;
        this.fix = new OdometryFix(run.field, Auto.ODOMETRY_FIX_FRAMES, Auto.ODOMETRY_FIX_AGREE_IN, Auto.ODOMETRY_FIX_HEADING_DEG);
    }

    /** Runs the Kinetic filter for this loop. */
    void updateShadow() {
        if (shadow == null) {
            return;
        }
        try {
            shadowBeforeLoop = shadow.pose();
            shadow.update(run.now, run.pose, run.cur.speedInS, run.cur.omegaRadS, run.frame, run.pose);
        } catch (RuntimeException e) {
            shadow.note("FAILED " + e);    // only the comparison: the route goes on
        }
    }

    void update(RouteExecutor.Outputs out) {
        leftStart |= run.pose.distanceTo(run.route.startPose()) > Run.ODOMETRY_FIX_LEAVE_START_IN;
        boolean shooting = run.phase == RouteExecutor.Phase.SHOOTING || run.phase == RouteExecutor.Phase.CONFIRMING_TIP
                || run.phase == RouteExecutor.Phase.WAITING_FOR_TIP;
        if (!shooting || !leftStart) {
            doneThisStop = false;
            restart();
            return;
        }
        if (doneThisStop || out.setPose != null || run.odometry.faultedNow()
                || (run.runner instanceof VolleyRunner && ((VolleyRunner) run.runner).resetUnsafe())) {
            return;
        }
        if (!(Math.abs(run.cur.speedInS) <= Auto.ODOMETRY_FIX_STILL_IN_S)
                || !(Math.abs(run.cur.omegaRadS) <= Math.toRadians(Auto.ODOMETRY_FIX_STILL_DEG_S))) {
            restart();                    // images only while standing still
            return;
        }
        if (curAtStill == null) {
            curAtStill = run.pose;
            shadowAtStill = shadowBeforeLoop;
        }
        Pose2 camera = fix.add(run.frame, run.pose);
        if (camera != null) {
            doneThisStop = true;
            resetTo(out, camera);
        }
    }

    private void restart() {
        fix.reset();
        curAtStill = null;
    }

    private void resetTo(RouteExecutor.Outputs out, Pose2 camera) {
        Pose2 pose = run.pose;
        Pose2 kinetic = shadow == null ? null : shadow.pose();
        boolean useKinetic = run.cfg.kineticResets && kinetic != null;
        Pose2 target = useKinetic ? kinetic : camera;
        double moved = target.distanceTo(pose);
        boolean tooFar = moved > Auto.ODOMETRY_FIX_MAX_IN;
        note(String.format(Locale.ROOT, "RESET where=auto filter=%s applied=%s moved=%.2f cam=%s cur=%s shadow=%s curAtStill=%s shadowAtStill=%s",
                filterName(), tooFar ? "skipped-too-far" : useKinetic ? "kinetic" : "camera", moved, KineticShadow.fmt(camera),
                KineticShadow.fmt(pose), KineticShadow.fmt(kinetic), KineticShadow.fmt(curAtStill), KineticShadow.fmt(shadowAtStill)));
        if (tooFar) {
            run.event(String.format(Locale.ROOT, "the %s puts the robot %.1f in from the odometry: too far, the odometry is kept",
                    useKinetic ? "Kinetic filter" : "camera", moved));
            return;
        }
        run.event(String.format(Locale.ROOT, "odometry reset by the %s while shooting: moved %.1f in (x %+.1f, y %+.1f)",
                useKinetic ? "Kinetic filter" : "AprilTags", moved, target.x - pose.x, target.y - pose.y));
        apply(out, new Pose2(target.x, target.y, pose.heading));
    }

    /** Sets the odometry to {@code target} from now on. */
    void apply(RouteExecutor.Outputs out, Pose2 target) {
        out.setPose = target;
        if (shadow != null) {
            shadow.odometrySet(run.pose, target);
        }
        run.pose = target;
    }

    private String filterName() {
        return run.cfg.kineticResets ? "KINETIC" : "CURRENT";
    }

    void use(KineticShadow s) {
        shadow = s;
        // id: tells runs apart in the log
        note("MODE where=auto filter=" + filterName() + " id=" + System.currentTimeMillis());
    }

    /** Logs a GARDEN seat's reset onto the wall. */
    void noteWall(String applied, double movedIn, Pose2 wall) {
        note(String.format(Locale.ROOT, "RESET where=garden-seat applied=%s moved=%.2f cur=%s wall=%s", applied, movedIn,
                KineticShadow.fmt(run.pose), KineticShadow.fmt(wall)));
    }

    private void note(String text) {
        if (shadow != null) {
            shadow.note(text);
        }
    }

    List<String> drainLines() {
        return shadow == null ? Collections.<String>emptyList() : shadow.drainLines();
    }
}
