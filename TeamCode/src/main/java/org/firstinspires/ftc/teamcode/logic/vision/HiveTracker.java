package org.firstinspires.ftc.teamcode.logic.vision;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Tracks which cell of our HIVE is UP, from agreeing NEW camera frames or a suspected tip. Shooting at the DOWN cell is a foul (G417), so
 * the shot gate waits for {@link #confirmed()}.
 */
public final class HiveTracker {

    public static final class Config {
        /** NEW camera frames in a row, over at least confirmSec (s), that must agree before the belief changes. */
        public int confirmFrames;
        public double confirmSec;
        /** Tags seen for stableSeenSec (s) and then missing for lostSec (s) = a tip. */
        public double stableSeenSec;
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

    public enum Event {
        NONE,
        /** The camera has now seen the up cell. */
        CONFIRMED,
        /** The camera showed the OTHER cell up. */
        CHANGED_BY_VISION,
        /** Flipped without proof (tags vanished or were never seen): unconfirmed. */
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

    // Tip detection (s): tags seen since, last seen, and missing since (NaN = not missing).
    private boolean seeing;
    private double seenSince;
    private double lastSeenSec;
    private double noTagsSince = Double.NaN;

    /** Starts with the match-start belief, unconfirmed. */
    public HiveTracker(FieldModel field, Alliance alliance, Config cfg) {
        this.cfg = cfg;
        reset(field.initialUpSide(alliance), false);
    }

    /** Sets the belief; the camera must then see the cell again to confirm it. */
    public void reset(Side up, boolean isConfirmed) {
        this.upSide = up;
        this.confirmed = isConfirmed;
        this.cameraConfirmed = false;
        this.candidate = null;
        this.candidateFrames = 0;
        this.seeing = false;
        this.noTagsSince = Double.NaN;
    }

    public Side upSide() {
        return upSide;
    }

    /** True if the belief was checked since it last changed. */
    public boolean confirmed() {
        return confirmed;
    }

    /** True only if the CAMERA saw the believed cell UP since the belief last changed. */
    public boolean cameraConfirmed() {
        return cameraConfirmed;
    }

    public int changeCount() {
        return changes;
    }

    /** Which side of the HIVE a robot at this pose is on. */
    public static Side sideOf(Pose2 robot, FieldModel field) {
        return robot.y < field.center() ? Side.AUDIENCE : Side.REAR;
    }

    /** The robot stood at the scoring pose and never saw this side's tags: flip the belief (unconfirmed). */
    public Event flipBecauseUnseen() {
        changes++;
        reset(upSide.opposite(), false);
        return Event.SUSPECTED_TIP;
    }

    /** The driver says the other cell is UP. Unconfirmed: the camera must see it, and wins if it sees otherwise. */
    public Event flipByDriver() {
        changes++;
        reset(upSide.opposite(), false);
        return Event.CHANGED_BY_DRIVER;
    }

    /** Call once per loop with the {@link ClusterAnalyzer} views. */
    public Event update(double nowSec, VisionFrame frame, List<ClusterView> views, Side robotSide) {
        if (!frame.usable() || !frame.newFrame) {
            return Event.NONE;      // dead, stale or repeated frame
        }

        // New good frame with none of our tags: maybe a tip.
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
        // The camera disagrees: count NEW frames in a row with the same answer.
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

    /** TeleOp: never guesses a tip from vanished tags (the driver may turn the camera away, or a robot may block it). */
    public Event updateNoTipGuess(double nowSec, VisionFrame frame, List<ClusterView> views) {
        // The side opposite the UP cell switches the guess off (see checkLost).
        return update(nowSec, frame, views, upSide.opposite());
    }

    /** A new frame has none of our tags: does this look like a HIVE tip? */
    private Event checkLost(double nowSec, Side robotSide) {
        // Only while on the believed-up side: a tip hides the tags from the side we shot from.
        if (!seeing || robotSide != upSide) {
            return Event.NONE;
        }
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

    /** The side the clusters agree is UP, or null. */
    private Side evidenceOf(List<ClusterView> views) {
        Side result = null;
        for (ClusterView v : views) {
            Side says;
            // A cluster reading DOWN means the OTHER cell is up.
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
