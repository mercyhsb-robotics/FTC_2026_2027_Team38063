package org.firstinspires.ftc.teamcode.logic.vision;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Tracks which cell of our HIVE is UP. It changes on agreeing NEW camera frames, a suspected tip, or the driver's button (always wins).
 * Shooting at the DOWN cell is a foul (G417), so the shot gate waits for {@link #confirmed()}. Time is passed in (no clock).
 */
public final class HiveTracker {

    /** Tuning numbers for the tracker; defaults come from {@code AutoAimSettings.Tags.HIVE_*}. */
    public static final class Config {
        /** NEW camera frames in a row that must agree on a different answer before the belief changes. */
        public int confirmFrames;
        /** Those frames must also span at least this long (s). */
        public double confirmSec;
        /** The up cell's tags must be seen this long (s) before losing them counts as a tip. */
        public double stableSeenSec;
        /** Tags must then be missing this long (s, camera healthy) to call it a tip. */
        public double lostSec;

        public static Config fromConstants() {
            Config c = new Config();
            c.confirmFrames = AutoAimSettings.Tags.HIVE_CONFIRM_FRAMES;
            c.confirmSec = AutoAimSettings.Tags.HIVE_CONFIRM_SEC;
            c.stableSeenSec = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
            c.lostSec = AutoAimSettings.Tags.HIVE_LOST_SEC;
            return c;
        }
    }

    /** What changed during one update. */
    public enum Event {
        NONE,
        /** Belief unchanged, but the camera has now seen the up cell. */
        CONFIRMED,
        /** Several frames convinced the tracker the OTHER cell is up; the belief flipped. */
        CHANGED_BY_VISION,
        /** Belief flipped without proof (up cell's tags vanished or were never seen): unconfirmed. */
        SUSPECTED_TIP,
        /** The driver set the belief with the button. */
        CHANGED_BY_DRIVER
    }

    private final Config cfg;

    // Belief: which side's cell is UP, whether confirmed, and how many times it changed.
    private Side upSide;
    private boolean confirmed;
    private boolean cameraConfirmed;
    private int changes;

    // A rival camera answer not yet repeated enough: its side, how many NEW frames said it, and when the first arrived.
    private Side candidate;
    private int candidateFrames;
    private double candidateSince;

    // Tip detection: seeing/seenSince = we have seen our alliance's tags since then; lastSeenSec = last sighting;
    // noTagsSince = start of the current tag-less run (NaN = none).
    private boolean seeing;
    private double seenSince;
    private double lastSeenSec;
    private double noTagsSince = Double.NaN;

    /** Starts with the match-start belief (see {@link FieldModel#initialUpSide}), unconfirmed. */
    public HiveTracker(FieldModel field, Alliance alliance, Config cfg) {
        this.cfg = cfg;
        reset(field.initialUpSide(alliance), false);
    }

    /** Sets the belief (match start, after autonomous, or after a pose reset). */
    public void reset(Side up, boolean isConfirmed) {
        this.upSide = up;
        this.confirmed = isConfirmed;
        // A hand-set belief is not camera evidence: the camera must see the cluster again.
        this.cameraConfirmed = false;
        // Drop half-built evidence about the old belief.
        this.candidate = null;
        this.candidateFrames = 0;
        this.seeing = false;
        this.noTagsSince = Double.NaN;
    }

    public Side upSide() {
        return upSide;
    }

    /** True if the camera (or the driver) has checked the belief since it last changed. */
    public boolean confirmed() {
        return confirmed;
    }

    /** True only if the CAMERA saw the believed cell read UP since the belief last changed. Autonomous uses it (no driver in AUTO). */
    public boolean cameraConfirmed() {
        return cameraConfirmed;
    }

    public int changeCount() {
        return changes;
    }

    /** Which side of the HIVE a robot at this pose is on. */
    public static Side sideOf(Pose2 robot, FieldModel field) {
        // The HIVE is on the field center line: smaller y = audience end, larger y = rear end.
        return robot.y < field.center() ? Side.AUDIENCE : Side.REAR;
    }

    /** The driver sets the UP side. Always wins and counts as confirmed (also the way on when the camera is dead). */
    public Event forceUp(Side side) {
        if (side != upSide) {
            changes++;
        }
        reset(side, true);
        return Event.CHANGED_BY_DRIVER;
    }

    /** The robot stood at the scoring pose and never saw this side's tags, so flip the belief (unconfirmed). */
    public Event flipBecauseUnseen() {
        changes++;
        reset(upSide.opposite(), false);
        return Event.SUSPECTED_TIP;
    }

    /** The driver's "other cell is up" button: forces the opposite side (confirmed). */
    public Event toggle() {
        return forceUp(upSide.opposite());
    }

    /** Call once per loop. {@code nowSec} is the logic clock (s); {@code views} is the {@link ClusterAnalyzer} output. */
    public Event update(double nowSec, VisionFrame frame, List<ClusterView> views, Side robotSide) {
        if (!frame.usable() || !frame.newFrame) {
            return Event.NONE;      // dead, stale or repeated frame
        }

        // New good frame with none of our tags: maybe a tip. Time how long they have been missing.
        if (views.isEmpty()) {
            if (Double.isNaN(noTagsSince)) {
                noTagsSince = nowSec;
            }
            return checkLost(nowSec, robotSide);
        }

        if (!seeing) {
            seeing = true;
            seenSince = nowSec;
        }
        lastSeenSec = nowSec;
        noTagsSince = Double.NaN;

        // What do this frame's clusters say is up? (null = unclear or they disagree)
        Side evidence = evidenceOf(views);
        if (evidence == null) {
            return Event.NONE;
        }
        if (evidence == upSide) {
            candidate = null;
            candidateFrames = 0;
            cameraConfirmed = true;
            if (!confirmed) {
                confirmed = true;
                return Event.CONFIRMED;
            }
            return Event.NONE;
        }
        // Camera disagrees: count NEW frames in a row with the same rival answer (a different answer restarts the count).
        if (candidate != evidence) {
            candidate = evidence;
            candidateFrames = 0;
            candidateSince = nowSec;
        }
        candidateFrames++;
        if (candidateFrames >= cfg.confirmFrames && nowSec - candidateSince >= cfg.confirmSec) {
            upSide = evidence;
            confirmed = true;
            cameraConfirmed = true;
            candidate = null;
            candidateFrames = 0;
            seeing = true;
            seenSince = nowSec;
            changes++;
            return Event.CHANGED_BY_VISION;
        }
        return Event.NONE;
    }

    /**
     * TeleOp: like {@link #update} but never guesses a tip from vanished tags. A camera the driver turned away, or one a robot drives
     * in front of, is not a tip. The camera's UP / DOWN reading and the driver's button still change the belief.
     */
    public Event updateNoTipGuess(double nowSec, VisionFrame frame, List<ClusterView> views) {
        // The side opposite the UP cell switches the vanished-tags guess off (see checkLost).
        return update(nowSec, frame, views, upSide.opposite());
    }

    /** For each new healthy frame with none of our tags: does this look like a HIVE tip? */
    private Event checkLost(double nowSec, Side robotSide) {
        // Counts only if we were seeing the tags and are on the believed-up side (a tip hides tags from the side we shot from).
        if (!seeing || robotSide != upSide) {
            return Event.NONE;
        }
        // steady = tags were seen long enough for a real loss; gone = missing too long to be a camera blink.
        boolean steady = lastSeenSec - seenSince >= cfg.stableSeenSec;
        boolean gone = nowSec - noTagsSince >= cfg.lostSec;
        if (steady && gone) {
            upSide = upSide.opposite();
            confirmed = false;
            cameraConfirmed = false;
            seeing = false;
            candidate = null;
            candidateFrames = 0;
            changes++;
            return Event.SUSPECTED_TIP;
        }
        return Event.NONE;
    }

    /** The side the clusters agree is UP, or null if unclear or they disagree. */
    private Side evidenceOf(List<ClusterView> views) {
        Side result = null;
        for (ClusterView v : views) {
            Side says;
            // A cluster reading UP means its own cell is up; DOWN means the OTHER cell is.
            if (v.orientation == ClusterView.Orientation.UP) {
                says = v.cell.side;
            } else if (v.orientation == ClusterView.Orientation.DOWN) {
                says = v.cell.side.opposite();
            } else {
                continue;
            }
            if (result != null && result != says) {
                return null;
            }
            result = says;
        }
        return result;
    }
}
