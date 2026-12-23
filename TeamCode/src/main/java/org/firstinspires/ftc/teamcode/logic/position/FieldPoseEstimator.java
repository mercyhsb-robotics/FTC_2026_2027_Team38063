package org.firstinspires.ftc.teamcode.logic.position;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.Positioning.HeadingSource;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Where the robot is on the FIELD, from the odometry (Pinpoint), the two gyros and the HIVE AprilTags. Inches, radians, seconds.
 * It keeps a correction T from the odometry frame to the field: field x, y = turn(theta) of odom x, y + (tx, ty); field heading =
 * odom heading + theta. The camera only changes T; it NEVER writes the odometry. A start pose is trusted less than the camera.
 * Field-centric drive has its own heading ({@link #driveHeading()}) that the camera never changes, so an auto-shoot can never turn
 * the driver's "up".
 */
public final class FieldPoseEstimator {

    /** The settings; defaults come from {@link AutoAimSettings.Positioning}. */
    public static final class Config {
        /** Which gyro turns the heading between camera fixes. */
        public HeadingSource headingSource;
        /** The gyros disagree if their turns within imuWindowSec (s) differ by more than this (deg) plus this share (%) of the turn. */
        public double imuDisagreeDeg;
        public double imuDisagreePct;
        public double imuWindowSec;
        /** Odometry kept to match a camera image to where the robot was (s); older images are not used. */
        public double historySec;
        /** No images while turning faster (deg/s) or driving faster (in/s) than this. */
        public double cameraMaxOmegaDegS;
        public double cameraMaxSpeedInS;
        /** Share (0-1) of each camera heading taken. */
        public double headingFilterAlpha;
        /** A camera heading this far off (deg) is ignored, unless this many images in a row agree. */
        public double headingOutlierDeg;
        public int headingOutlierFrames;
        /** Share (0-1) of each camera position taken. */
        public double positionFilterAlpha;
        /** A camera position this far off (in) is ignored, unless this many images in a row agree. */
        public double positionOutlierIn;
        public int positionOutlierFrames;
        /** The first camera fix needs this many images in a row that agree within this (in, deg). */
        public int firstLockFrames;
        public double firstLockAgreeIn;
        public double firstLockAgreeDeg;
        /** A fix's own heading counts only if its tags span at least this far (in): close tags give a shaky heading. */
        public double minHeadingSpanIn;

        public static Config fromConstants() {
            Config c = new Config();
            c.headingSource = AutoAimSettings.Positioning.HEADING_SOURCE;
            c.imuDisagreeDeg = AutoAimSettings.Positioning.IMU_DISAGREE_DEG;
            c.imuDisagreePct = AutoAimSettings.Positioning.IMU_DISAGREE_PCT;
            c.imuWindowSec = AutoAimSettings.Positioning.IMU_WINDOW_SEC;
            c.historySec = AutoAimSettings.Positioning.HISTORY_SEC;
            c.cameraMaxOmegaDegS = AutoAimSettings.Positioning.CAMERA_MAX_OMEGA_DEG_S;
            c.cameraMaxSpeedInS = AutoAimSettings.Positioning.CAMERA_MAX_SPEED_IN_S;
            c.headingFilterAlpha = AutoAimSettings.Positioning.HEADING_FILTER_ALPHA;
            c.headingOutlierDeg = AutoAimSettings.Positioning.HEADING_OUTLIER_DEG;
            c.headingOutlierFrames = AutoAimSettings.Positioning.HEADING_OUTLIER_FRAMES;
            c.positionFilterAlpha = AutoAimSettings.Positioning.POSITION_FILTER_ALPHA;
            c.positionOutlierIn = AutoAimSettings.Positioning.POSITION_OUTLIER_IN;
            c.positionOutlierFrames = AutoAimSettings.Positioning.POSITION_OUTLIER_FRAMES;
            c.firstLockFrames = AutoAimSettings.Positioning.FIRST_LOCK_FRAMES;
            c.firstLockAgreeIn = AutoAimSettings.Positioning.FIRST_LOCK_AGREE_IN;
            c.firstLockAgreeDeg = AutoAimSettings.Positioning.FIRST_LOCK_AGREE_DEG;
            c.minHeadingSpanIn = AutoAimSettings.Positioning.MIN_HEADING_SPAN_IN;
            return c;
        }
    }

    private final TagPoseSolver solver;
    private final Config cfg;
    private final OdomHistory history;
    private final GyroWatchdog gyros;

    // The correction T (odom -> field): turn theta (rad), then shift (tx, ty) in inches.
    private double tx;
    private double ty;
    private double theta;
    /** The drive heading turn (odom -> field, rad), set by the AUTO hand-off and the View hold, then moved by the gyro check. */
    private double driveTheta;
    private boolean driveHeadingKnown;

    private boolean headingKnown;
    private boolean positionKnown;
    // Locked = set by the camera or the driver; a start pose alone is replaced by the camera without outlier checks.
    private boolean headingLocked;
    private boolean positionLocked;
    private boolean cameraConfirmed;
    /** True once the camera measured the heading (2+ tags); false after a driver heading or a start pose. */
    private boolean headingFromCamera;
    private Pose2 lastOdom;

    // Runs of camera images waiting to be trusted: corrections {tx, ty, theta}, headings (theta, rad), position errors {dx, dy} (in).
    private final List<double[]> lockRun = new ArrayList<double[]>();
    private final List<Double> headingOutliers = new ArrayList<Double>();
    private final List<double[]> positionLockRun = new ArrayList<double[]>();
    private final List<double[]> positionOutliers = new ArrayList<double[]>();

    private double gyroTurnTotal;
    private double lastCameraSec = Double.NEGATIVE_INFINITY;
    private int lastTagCount;

    /** {@code solver} null = one with the shipped settings. */
    public FieldPoseEstimator(FieldModel field, TagPoseSolver solver, Config cfg) {
        this.solver = solver != null ? solver : new TagPoseSolver(field, TagPoseSolver.Config.fromConstants());
        this.cfg = cfg;
        this.history = new OdomHistory(cfg.historySec);
        this.gyros = new GyroWatchdog(cfg);
    }

    /** Optional start pose (field, in, rad) for the current odometry pose. The first camera lock replaces it, however far off it was. */
    public void seedStart(Pose2 fieldStart, Pose2 odomNow) {
        if (fieldStart == null || !isValid(odomNow)) {
            return;
        }
        lastOdom = odomNow;
        setPose(fieldStart, odomNow);
        setDriveHeading(fieldStart.heading, odomNow);
        poseSet(false);
    }

    /** The driver says the robot faces {@code fieldHeadingRad} now (View hold). The camera can still overrule it for auto-aim. */
    public void setHeading(double fieldHeadingRad, Pose2 odomNow) {
        if (!isFinite(fieldHeadingRad) || !isValid(odomNow)) {
            return;
        }
        lastOdom = odomNow;
        setTheta(fieldHeadingRad - odomNow.heading);
        setDriveHeading(fieldHeadingRad, odomNow);
        headingKnown = true;
        headingLocked = true;
        headingFromCamera = false;
        clearRuns();
    }

    /**
     * Once per loop. {@code omegaRadS}: rad/s (NaN counts as too fast); {@code imuYawRad}: hub IMU yaw with any zero (NaN = none);
     * {@code frame}: this loop's camera snapshot.
     */
    public void update(double nowSec, Pose2 odom, double speedInS, double omegaRadS, double imuYawRad, VisionFrame frame) {
        if (!isValid(odom)) {
            return;
        }
        lastOdom = odom;
        history.add(nowSec, odom);
        followGyros(nowSec, odom, imuYawRad, omegaRadS);
        useCamera(nowSec, speedInS, omegaRadS, frame);
    }

    public boolean headingKnown() {
        return headingKnown;
    }

    boolean positionKnown() {
        return positionKnown;
    }

    /** True when both the heading and the position are known. */
    public boolean poseKnown() {
        return headingKnown && positionKnown;
    }

    /** True once the camera has set the position (a start pose alone is not). */
    public boolean cameraConfirmed() {
        return cameraConfirmed;
    }

    /** The robot's field pose now; null unless {@link #poseKnown()}. */
    public Pose2 fieldPose() {
        return poseKnown() ? toField(lastOdom) : null;
    }

    /** The robot's field heading now (rad); NaN unless {@link #headingKnown()}. */
    public double fieldHeading() {
        return headingKnown ? Angles.normalize(lastOdom.heading + theta) : Double.NaN;
    }

    /** True once the AUTO hand-off or the driver's View hold set the drive heading. */
    public boolean driveHeadingKnown() {
        return driveHeadingKnown;
    }

    /** The heading for field-centric drive (rad); NaN until {@link #driveHeadingKnown()}. The camera never changes it. */
    public double driveHeading() {
        return driveHeadingKnown ? Angles.normalize(lastOdom.heading + driveTheta) : Double.NaN;
    }

    /** An odometry pose turned into a field pose; null if the heading is not known yet. */
    public Pose2 toField(Pose2 odom) {
        return headingKnown && odom != null ? OdomTargets.toField(odom, correction()) : null;
    }

    /** The correction T: {tx (in), ty (in), theta (rad)}. */
    public double[] correction() {
        return new double[]{tx, ty, theta};
    }

    /** Seconds since a camera image last changed the estimate; +infinity if never. */
    public double secondsSinceCamera(double nowSec) {
        return nowSec - lastCameraSec;
    }

    /** Tags in the best cell of the newest camera image (0 if it gave no fix). */
    public int lastTagCount() {
        return lastTagCount;
    }

    /** True once the Pinpoint and hub IMU have disagreed this run (stays true). */
    public boolean gyrosDisagree() {
        return gyros.disagreed();
    }

    /** True while the heading follows the hub IMU instead of the Pinpoint. */
    boolean followsImu() {
        return gyros.followsImu();
    }

    /** True = the heading may follow the hub IMU, so read it every loop. A skipped read must never turn this off. */
    public boolean needsImuEveryLoop() {
        return cfg.headingSource == HeadingSource.HUB_IMU || gyros.disagreed();
    }

    /** Everything the gyro check turned the heading by so far (rad), for {@link KineticShadow#followGyro}. */
    public double gyroTurnTotal() {
        return gyroTurnTotal;
    }

    private void followGyros(double nowSec, Pose2 odom, double imuYaw, double omegaRadS) {
        boolean before = gyros.disagreed();
        double turn = gyros.update(nowSec, odom.heading, imuYaw, omegaRadS);
        if (gyros.disagreed() && !before) {
            headingFromCamera = false;      // nothing tells which gyro is right: 1-tag fixes wait for a new camera heading
        }
        if (!Double.isNaN(turn)) {
            turnBy(turn);
            gyroTurnTotal += turn;
            driveTheta = Angles.normalize(driveTheta + turn);
        }
    }

    /** Uses a new camera image if the robot is slow enough: first lock, or heading and position steps. */
    private void useCamera(double nowSec, double speedInS, double omegaRadS, VisionFrame frame) {
        if (frame == null || !frame.usable() || !frame.newFrame) {
            return;
        }
        boolean slow = Math.abs(omegaRadS) <= Math.toRadians(cfg.cameraMaxOmegaDegS) && speedInS <= cfg.cameraMaxSpeedInS;
        double age = Math.max(0.0, frame.ageSec);
        if (!slow || Double.isNaN(age) || age > cfg.historySec) {
            return;
        }
        // Where the odometry was when the image was taken.
        Pose2 odomCap = history.at(nowSec - age);
        double hint = headingKnown ? odomCap.heading + theta : Double.NaN;
        TagPoseSolver.Fix fix = TagPoseSolver.best(solver.solve(frame.tags, hint));
        lastTagCount = fix == null ? 0 : fix.tagCount;
        if (fix == null) {
            return;
        }
        if (!headingLocked) {
            firstLock(nowSec, fix, odomCap);
            return;
        }
        // One tag leans on the heading: with a driver heading half a turn wrong it would put the robot behind the HIVE.
        // So one tag is used only after the camera checked the heading (2+ tags).
        if (!fix.hasHeading && !headingFromCamera) {
            return;
        }
        if (headingUsable(fix)) {
            headingStep(nowSec, fix, odomCap);
        }
        positionStep(nowSec, fix, odomCap);
    }

    /** No heading yet, or only a start pose: enough agreeing images with 2+ tags of one cell set the pose at once. */
    private void firstLock(double nowSec, TagPoseSolver.Fix fix, Pose2 odomCap) {
        if (!fix.hasHeading) {
            return;
        }
        double[] cand = correctionFor(fix.robot, odomCap);
        // Compare where each correction puts the robot NOW (so the odometry's origin does not matter).
        Pose2 now = OdomTargets.toField(lastOdom, cand);
        if (!lockRun.isEmpty()) {
            Pose2 mean = meanPose(lockRun, lastOdom);
            if (mean.distanceTo(now) > cfg.firstLockAgreeIn
                    || Angles.distance(mean.heading, now.heading) > Math.toRadians(cfg.firstLockAgreeDeg)) {
                lockRun.clear();
            }
        }
        lockRun.add(cand);
        if (lockRun.size() >= cfg.firstLockFrames) {
            setPose(meanPose(lockRun, lastOdom), lastOdom);
            poseSet(true);
            lastCameraSec = nowSec;
        }
    }

    private boolean headingUsable(TagPoseSolver.Fix fix) {
        return fix.hasHeading && fix.spanIn >= cfg.minHeadingSpanIn;
    }

    /** Heading known: small differences are smoothed in; big ones only after headingOutlierFrames agreeing images. */
    private void headingStep(double nowSec, TagPoseSolver.Fix fix, Pose2 odomCap) {
        double camTheta = Angles.normalize(fix.robot.heading - odomCap.heading);
        double err = Angles.error(theta, camTheta);
        double gate = Math.toRadians(cfg.headingOutlierDeg);
        if (Math.abs(err) <= gate) {
            headingOutliers.clear();
            turnBy(cfg.headingFilterAlpha * err);
        } else {
            if (!headingOutliers.isEmpty() && Angles.distance(meanAngle(headingOutliers), camTheta) > gate) {
                headingOutliers.clear();
            }
            headingOutliers.add(camTheta);
            if (headingOutliers.size() < cfg.headingOutlierFrames) {
                return;
            }
            setTheta(meanAngle(headingOutliers));
            clearRuns();      // position errors measured with the old heading are no longer valid
        }
        headingFromCamera = true;
        lastCameraSec = nowSec;
    }

    /** Heading known: the position locks after firstLockFrames agreeing images, then is smoothed in, or taken after agreeing outliers. */
    private void positionStep(double nowSec, TagPoseSolver.Fix fix, Pose2 odomCap) {
        double heading = odomCap.heading + theta;
        boolean ownHeading = headingUsable(fix);
        double off = ownHeading ? Angles.distance(fix.robot.heading, heading) : 0.0;
        // An image whose heading is far off would move the position by its heading error times the range: skip it.
        if (off > Math.toRadians(cfg.headingOutlierDeg) || (positionLocked && off > Math.toRadians(cfg.firstLockAgreeDeg))) {
            return;
        }
        // Once locked, place the tags at the ESTIMATED heading: it is smoother than one image's heading.
        Pose2 cam = !ownHeading || positionLocked ? fix.atHeading(heading) : fix.robot;
        Pose2 estimate = OdomTargets.toField(odomCap, correction());
        double ex = cam.x - estimate.x;
        double ey = cam.y - estimate.y;

        if (!positionLocked) {
            addAgreeing(positionLockRun, ex, ey, cfg.firstLockAgreeIn);
            if (positionLockRun.size() < cfg.firstLockFrames) {
                return;
            }
            shiftByMean(positionLockRun);
            positionKnown = true;
            positionLocked = true;
            cameraConfirmed = true;
        } else if (Math.hypot(ex, ey) <= cfg.positionOutlierIn) {
            tx += cfg.positionFilterAlpha * ex;
            ty += cfg.positionFilterAlpha * ey;
        } else {
            addAgreeing(positionOutliers, ex, ey, cfg.positionOutlierIn);
            if (positionOutliers.size() < cfg.positionOutlierFrames) {
                return;
            }
            shiftByMean(positionOutliers);
        }
        positionLockRun.clear();
        positionOutliers.clear();
        lastCameraSec = nowSec;
    }

    /** Takes the camera's position at once, keeping the heading: TeleOp's reset while it stands to shoot ({@link OdometryFix}). */
    public void snapPosition(Pose2 cameraField, Pose2 odomNow, double nowSec) {
        if (cameraField == null || !isValid(odomNow) || !headingKnown) {
            return;
        }
        lastOdom = odomNow;
        setPose(new Pose2(cameraField.x, cameraField.y, odomNow.heading + theta), odomNow);
        positionKnown = true;
        positionLocked = true;
        cameraConfirmed = true;
        clearRuns();
        lastCameraSec = nowSec;
    }

    /**
     * Positioning.POSE_FILTER = KINETIC: the field pose follows Kinetic's pose {@code field}; call it every loop after {@link #update}.
     * {@code cameraThisLoop} = that filter took an image this loop. The drive heading and the gyro check stay this estimator's.
     */
    public void followPose(Pose2 field, Pose2 odomNow, double nowSec, boolean cameraThisLoop) {
        if (!isValid(field) || !isValid(odomNow)) {
            return;
        }
        lastOdom = odomNow;
        setPose(field, odomNow);
        poseSet(true);
        if (cameraThisLoop) {
            lastCameraSec = nowSec;
        }
    }

    /** The whole pose was just set: {@code byCamera}, or by a start pose. */
    private void poseSet(boolean byCamera) {
        headingKnown = true;
        positionKnown = true;
        headingLocked = byCamera;
        positionLocked = byCamera;
        cameraConfirmed = byCamera;
        headingFromCamera = byCamera;
        clearRuns();
    }

    private void setDriveHeading(double fieldHeadingRad, Pose2 odom) {
        driveTheta = Angles.normalize(fieldHeadingRad - odom.heading);
        driveHeadingKnown = true;
    }

    /** Sets T so that {@code odom} maps exactly onto {@code field}. */
    private void setPose(Pose2 field, Pose2 odom) {
        double[] t = correctionFor(field, odom);
        tx = t[0];
        ty = t[1];
        theta = t[2];
    }

    /** The correction {tx (in), ty (in), theta (rad)} that maps {@code odom} exactly onto {@code field}. */
    private static double[] correctionFor(Pose2 field, Pose2 odom) {
        double th = Angles.normalize(field.heading - odom.heading);
        double c = Math.cos(th);
        double s = Math.sin(th);
        return new double[]{field.x - (c * odom.x - s * odom.y), field.y - (s * odom.x + c * odom.y), th};
    }

    /** Sets theta, turning T about the robot (its field position does not jump). */
    private void setTheta(double newTheta) {
        Pose2 now = OdomTargets.toField(lastOdom, correction());
        setPose(new Pose2(now.x, now.y, lastOdom.heading + newTheta), lastOdom);
    }

    private void turnBy(double dTheta) {
        setTheta(theta + dTheta);
    }

    /** Mean of where each correction puts the odometry pose {@code odom}. */
    private static Pose2 meanPose(List<double[]> run, Pose2 odom) {
        double sx = 0.0;
        double sy = 0.0;
        List<Double> headings = new ArrayList<Double>();
        for (double[] t : run) {
            Pose2 p = OdomTargets.toField(odom, t);
            sx += p.x;
            sy += p.y;
            headings.add(p.heading);
        }
        return new Pose2(sx / run.size(), sy / run.size(), meanAngle(headings));
    }

    /** Mean of angles (rad) that are close together. */
    private static double meanAngle(List<Double> angles) {
        double first = angles.get(0);
        double sum = 0.0;
        for (double a : angles) {
            sum += Angles.error(first, a);
        }
        return Angles.normalize(first + sum / angles.size());
    }

    /** Mean of {x, y} pairs. */
    private static double[] meanXY(List<double[]> run) {
        double sx = 0.0;
        double sy = 0.0;
        for (double[] e : run) {
            sx += e[0];
            sy += e[1];
        }
        return new double[]{sx / run.size(), sy / run.size()};
    }

    /** Adds a position error (in) to a run; one farther than {@code limitIn} from the run's mean starts the run over. */
    private static void addAgreeing(List<double[]> run, double ex, double ey, double limitIn) {
        if (!run.isEmpty()) {
            double[] m = meanXY(run);
            if (Math.hypot(ex - m[0], ey - m[1]) > limitIn) {
                run.clear();
            }
        }
        run.add(new double[]{ex, ey});
    }

    private void shiftByMean(List<double[]> run) {
        double[] m = meanXY(run);
        tx += m[0];
        ty += m[1];
    }

    private void clearRuns() {
        lockRun.clear();
        headingOutliers.clear();
        positionLockRun.clear();
        positionOutliers.clear();
    }

    /** True for a pose with real numbers. */
    static boolean isValid(Pose2 p) {
        return p != null && isFinite(p.x) && isFinite(p.y) && isFinite(p.heading);
    }

    static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
