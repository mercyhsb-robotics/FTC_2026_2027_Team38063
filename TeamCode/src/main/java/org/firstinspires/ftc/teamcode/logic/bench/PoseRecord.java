package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.Locale;
import java.util.TreeSet;

/**
 * One pose check sample of the pipeline switch bench: N camera frames of one AprilTag at one tape-measured distance (m).
 * Keeps the camera-to-tag distance (from the tag's pose in camera space) and the Limelight's own robot poses, MegaTag1 and
 * MegaTag2 (field map needed), as mean and standard deviation. Errors are in mm. Without the tag's field position, the robot
 * poses are judged by how far they MOVE between two tape distances ({@link #moveErrorMm}). The rear tag check (FL-CP-5) adds the
 * mark's angle off the tag normal, every tag ID seen, the tag's size in the picture (px) and the camera's position in the tag's
 * frame, for the XY and FULL spread ({@link #xySigmaMm}, {@link #tagFullSigmaMm}). Plain Java; one thread builds it.
 */
public final class PoseRecord {
    /** Millimeters in one meter. */
    private static final double MM_PER_M = 1000.0;

    /** Fewest frames for a spread (sigma). */
    private static final int MIN_SIGMA_FRAMES = 2;

    /** Tape-measured camera-to-tag distance (m): the slant range from the lens to the tag center. */
    public final double tapeM;
    /** Angle of the mark off the tag normal (deg, protractor); 0 = straight on. */
    public final double angleDeg;
    private int tagId = -1;
    private final MeanStd distM = new MeanStd();
    private final MeanStd mt1X = new MeanStd();
    private final MeanStd mt1Y = new MeanStd();
    private final MeanStd mt1Yaw = new MeanStd();
    private final MeanStd mt2X = new MeanStd();
    private final MeanStd mt2Y = new MeanStd();
    // Rear tag check (FL-CP-5): every ID seen, the camera in the followed tag's frame, the tag's size in the picture.
    private final TreeSet<Integer> idsSeen = new TreeSet<Integer>();
    private final MeanStd camX = new MeanStd();
    private final MeanStd camY = new MeanStd();
    private final MeanStd camZ = new MeanStd();
    private final MeanStd offNormal = new MeanStd();
    private final MeanStd pxLong = new MeanStd();
    private final MeanStd pxShort = new MeanStd();
    private int cornerFrames;
    private int areaFrames;

    public PoseRecord(double tapeM) {
        this(tapeM, 0.0);
    }

    public PoseRecord(double tapeM, double angleDeg) {
        this.tapeM = tapeM;
        this.angleDeg = angleDeg;
    }

    /** The tag this record follows (the first one seen; -1 before). Frames of other tags are not added. */
    public int tagId() {
        return tagId;
    }

    /**
     * Adds one frame of tag {@code id}: camera-to-tag distance (m), MegaTag1 x, y (m) and yaw (deg), MegaTag2 x, y (m). A pose the
     * Limelight did not give (no field map, or not solved) is NaN. Returns false (nothing added) for another tag than the first.
     */
    public boolean add(int id, double distanceM, double mt1XM, double mt1YM, double mt1YawDeg, double mt2XM, double mt2YM) {
        if (tagId < 0) {
            tagId = id;
        }
        if (id != tagId) {
            return false;
        }
        distM.add(distanceM);
        mt1X.add(mt1XM);
        mt1Y.add(mt1YM);
        mt1Yaw.add(mt1YawDeg);
        mt2X.add(mt2XM);
        mt2Y.add(mt2YM);
        return true;
    }

    /** Frames with a camera-to-tag distance. */
    public long frames() {
        return distM.count();
    }

    /** Mean camera-to-tag distance (m); NaN with none. */
    public double distanceM() {
        return distM.mean();
    }

    /** Standard deviation of the distance (mm). */
    public double distanceStdMm() {
        return distM.std() * MM_PER_M;
    }

    /** Mean distance minus the tape (mm): positive = the camera reads long. NaN with no frames. */
    public double distanceErrorMm() {
        return (distM.mean() - tapeM) * MM_PER_M;
    }

    /** Frames with a MegaTag1 (true) or MegaTag2 (false) robot pose. */
    public long poseFrames(boolean mt2) {
        return mt2 ? mt2X.count() : mt1X.count();
    }

    /** Spread of the MegaTag1 or MegaTag2 position: the larger of the x and y standard deviations (mm); NaN with none. */
    public double poseStdMm(boolean mt2) {
        MeanStd x = mt2 ? mt2X : mt1X;
        MeanStd y = mt2 ? mt2Y : mt1Y;
        return Math.max(x.std(), y.std()) * MM_PER_M;
    }

    /** Mean MegaTag1 yaw (deg), to compare with the yaw sent for MegaTag2; NaN with none. */
    public double mt1YawDeg() {
        return mt1Yaw.mean();
    }

    /**
     * How much farther the robot pose moved between two records than the tape says (mm): |mean xy of b - mean xy of a| minus
     * |tape b - tape a|. Positive = it moved too far. NaN if either record has no such pose. Assumes the camera was moved
     * straight toward or away from the tag.
     */
    public static double moveErrorMm(PoseRecord a, PoseRecord b, boolean mt2) {
        double dx = (mt2 ? b.mt2X.mean() - a.mt2X.mean() : b.mt1X.mean() - a.mt1X.mean());
        double dy = (mt2 ? b.mt2Y.mean() - a.mt2Y.mean() : b.mt1Y.mean() - a.mt1Y.mean());
        return (Math.hypot(dx, dy) - Math.abs(b.tapeM - a.tapeM)) * MM_PER_M;
    }

    /** "tape 2.000 m tag 31: 30 frames, dist 1.987 m sd 2.1 mm err -13.0 mm | MT1 30 sd 8.0 mm yaw 1.2 deg | MT2 30 sd 5.0 mm". */
    public String describe() {
        StringBuilder sb = new StringBuilder(String.format(Locale.ROOT, "tape %.3f m tag %d: %d frames", tapeM, tagId, frames()));
        if (frames() > 0) {
            sb.append(String.format(Locale.ROOT, ", dist %.3f m sd %.1f mm err %+.1f mm", distanceM(), distanceStdMm(), distanceErrorMm()));
        }
        sb.append(poseFrames(false) == 0 ? " | MT1 none" : String.format(Locale.ROOT, " | MT1 %d sd %.1f mm yaw %.1f deg",
                poseFrames(false), poseStdMm(false), mt1YawDeg()));
        sb.append(poseFrames(true) == 0 ? " | MT2 none" : String.format(Locale.ROOT, " | MT2 %d sd %.1f mm", poseFrames(true), poseStdMm(true)));
        return sb.toString();
    }

    // ------------------------------------------------------------------------------------------------ rear tag check (FL-CP-5)

    /** Notes a tag ID seen in a frame while recording (any tag, followed or not). */
    public void sawTag(int id) {
        idsSeen.add(id);
    }

    /** Every tag ID seen while recording, "31,32"; "none" if none. */
    public String idsSeen() {
        if (idsSeen.isEmpty()) {
            return "none";
        }
        StringBuilder sb = new StringBuilder();
        for (int id : idsSeen) {
            sb.append(sb.length() == 0 ? "" : ",").append(id);
        }
        return sb.toString();
    }

    /**
     * Adds the followed tag's camera position in the tag's frame (m; Limelight target space: x right, y down, z out of the tag
     * face). Call only after {@link #add} returned true. NaN values are left out.
     */
    public void addTagSpace(double xM, double yM, double zM) {
        camX.add(xM);
        camY.add(yM);
        camZ.add(zM);
        if (!Double.isNaN(xM) && !Double.isNaN(zM)) {
            offNormal.add(Math.toDegrees(Math.atan2(Math.abs(xM), zM)));
        }
    }

    /** Adds the followed tag's size in the picture (px): long and short side; fromCorners false = estimated from ta. */
    public void addPixels(double longPx, double shortPx, boolean fromCorners) {
        if (Double.isNaN(longPx) || Double.isNaN(shortPx)) {
            return;
        }
        pxLong.add(longPx);
        pxShort.add(shortPx);
        if (fromCorners) {
            cornerFrames++;
        } else {
            areaFrames++;
        }
    }

    /** Mean long side of the tag in the picture (px); NaN with none. */
    public double pxLong() {
        return pxLong.mean();
    }

    /** Mean short side (px): the foreshortened one at an angle; NaN with none. */
    public double pxShort() {
        return pxShort.mean();
    }

    /** Where the tag size came from: "corners", "ta", "corners+ta" or "none". */
    public String pxSource() {
        if (cornerFrames > 0 && areaFrames > 0) {
            return "corners+ta";
        }
        return cornerFrames > 0 ? "corners" : areaFrames > 0 ? "ta" : "none";
    }

    /** Mean angle of the camera off the tag normal, from the camera's position in the tag's frame (deg); NaN with none. */
    public double angleMeasuredDeg() {
        return offNormal.mean();
    }

    /**
     * Spread of the camera position in the tag's frame across the floor: sqrt(sd x^2 + sd z^2) (mm; x right, z out of an upright
     * tag). NaN under 2 frames.
     */
    public double tagXySigmaMm() {
        return camX.count() < MIN_SIGMA_FRAMES ? Double.NaN : Math.hypot(camX.std(), camZ.std()) * MM_PER_M;
    }

    /** FULL spread of the camera position in the tag's frame: sqrt(sd x^2 + sd y^2 + sd z^2) (mm). NaN under 2 frames. */
    public double tagFullSigmaMm() {
        if (camX.count() < MIN_SIGMA_FRAMES) {
            return Double.NaN;
        }
        return Math.sqrt(camX.std() * camX.std() + camY.std() * camY.std() + camZ.std() * camZ.std()) * MM_PER_M;
    }

    /** XY spread of the MegaTag1 or MegaTag2 robot pose: sqrt(sd x^2 + sd y^2) (mm). NaN under 2 frames (no field map). */
    public double fieldXySigmaMm(boolean mt2) {
        MeanStd x = mt2 ? mt2X : mt1X;
        MeanStd y = mt2 ? mt2Y : mt1Y;
        return x.count() < MIN_SIGMA_FRAMES ? Double.NaN : Math.hypot(x.std(), y.std()) * MM_PER_M;
    }

    /**
     * The XY sigma of the FL-CP-5 hint (mm): MegaTag2 (heading held, the plan's XY mode) when a field map gives it, else the
     * camera's floor spread in the tag's frame. NaN if neither.
     */
    public double xySigmaMm() {
        double mt2 = fieldXySigmaMm(true);
        return Double.isNaN(mt2) ? tagXySigmaMm() : mt2;
    }

    /** Where {@link #xySigmaMm} came from: "MT2", "tag" or "none". */
    public String xySource() {
        if (!Double.isNaN(fieldXySigmaMm(true))) {
            return "MT2";
        }
        return Double.isNaN(tagXySigmaMm()) ? "none" : "tag";
    }

    /**
     * One log line of a rear tag mark: "mark 2.0 m x 30 deg: 30 frames tag 31, ids 31,32 | px 27.0/22.1 (corners) | slant 2.012 m
     * err +12 mm sd 2.0 mm | angle 29.1 deg | XY sigma 14 mm (MT2) | tag XY 12 mm FULL 18 mm | MT1 ... | MT2 ...".
     */
    public String describeMark() {
        StringBuilder sb = new StringBuilder(String.format(Locale.ROOT, "mark %.1f m x %.0f deg: %d frames tag %d, ids %s", tapeM, angleDeg,
                frames(), tagId, idsSeen()));
        if (frames() == 0) {
            return sb.append(" | no frames").toString();
        }
        sb.append(String.format(Locale.ROOT, " | px %.1f/%.1f (%s)", pxLong(), pxShort(), pxSource()));
        sb.append(String.format(Locale.ROOT, " | slant %.3f m err %+.0f mm sd %.1f mm", distanceM(), distanceErrorMm(), distanceStdMm()));
        sb.append(String.format(Locale.ROOT, " | angle %.1f deg", angleMeasuredDeg()));
        sb.append(String.format(Locale.ROOT, " | XY sigma %.1f mm (%s) | tag XY %.1f mm FULL %.1f mm", xySigmaMm(), xySource(),
                tagXySigmaMm(), tagFullSigmaMm()));
        sb.append(poseFrames(false) == 0 ? " | MT1 none" : String.format(Locale.ROOT, " | MT1 x %.3f y %.3f m yaw %.1f deg XY sigma %.1f mm",
                mt1X.mean(), mt1Y.mean(), mt1YawDeg(), fieldXySigmaMm(false)));
        sb.append(poseFrames(true) == 0 ? " | MT2 none" : String.format(Locale.ROOT, " | MT2 x %.3f y %.3f m XY sigma %.1f mm",
                mt2X.mean(), mt2Y.mean(), fieldXySigmaMm(true)));
        return sb.toString();
    }
}
