package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.junit.Test;

/**
 * {@link TeleOpTipGate}: in TeleOp the HIVE tracker may guess a tip from vanished tags only while auto-aim aims at the cell and the
 * camera saw our tags during that aim. A driver who turns the camera away on the UP side must not flip the robot's belief.
 */
public class TeleOpTipGateTest {
    private static final AutoShootController.State IDLE = AutoShootController.State.IDLE;
    private static final AutoShootController.State ALIGN = AutoShootController.State.ALIGN;
    private static final AutoShootController.State FEED = AutoShootController.State.FEED;

    /** The anchor shot spot (RED): back to the HIVE, the camera sees the UP cell. */
    private static Pose2 anchor() {
        return Pose2.ofDegrees(BioBuzzConstants.Controls.DEFAULT_START_X_IN + 3.0,
                BioBuzzConstants.Controls.DEFAULT_START_Y_IN + 5.0, BioBuzzConstants.Controls.DEFAULT_START_HEADING_DEG + 5.0);
    }

    /**
     * Runs {@code seconds} of camera frames into a tracker through the gate (or straight with the true side), with the auto-aim
     * state {@code state}. Returns nothing; the tracker and world change.
     */
    private static void run(ShootWorld w, HiveTracker tracker, TeleOpTipGate gate, AutoShootController.State state,
                            double seconds, boolean gated) {
        double end = w.t + seconds;
        while (w.t < end) {
            w.t += ShootWorld.DT;
            VisionFrame frame = w.makeFrame();
            List<ClusterView> views = w.analyzer.analyze(w.alliance, w.heading, frame.tags);
            Side side = gated ? gate.side(tracker, w.field, w.pose(), state, frame, views) : w.robotSide();
            tracker.update(w.t, frame, views, side);
        }
    }

    /**
     * Situation: on the UP side, the camera sees the UP cell for 2 s, then the driver turns the robot to face the HIVE (camera away)
     * for 3 s, auto-aim idle.
     * Expected: through the gate the belief stays (no false tip); given the true side straight away, the tracker would flip.
     */
    @Test
    public void turningTheCameraAwayIsNotATip() {
        for (boolean gated : new boolean[]{true, false}) {
            ShootWorld w = new ShootWorld(Alliance.RED, anchor(), false);
            HiveTracker tracker = new HiveTracker(w.field, Alliance.RED, HiveTracker.Config.fromConstants());
            TeleOpTipGate gate = new TeleOpTipGate();
            Side up = tracker.upSide();
            run(w, tracker, gate, IDLE, 2.0, gated);
            assertTrue("the camera saw the cell", tracker.cameraConfirmed());
            w.heading = Angles.normalize(w.heading + Math.PI);      // turned to face the HIVE: the camera looks away
            run(w, tracker, gate, IDLE, 3.0, gated);
            if (gated) {
                assertEquals("no tip guessed through the gate", up, tracker.upSide());
            } else {
                assertEquals("without the gate it would flip", up.opposite(), tracker.upSide());
            }
        }
    }

    /**
     * Situation: auto-aim aims (ALIGN then FEED), the camera saw the cell during the aim, then the tags vanish for 3 s (a tip).
     * Expected: the tracker suspects the tip (the other cell is now believed UP).
     */
    @Test
    public void tagsVanishingWhileAimingAreStillATip() {
        ShootWorld w = new ShootWorld(Alliance.RED, anchor(), false);
        HiveTracker tracker = new HiveTracker(w.field, Alliance.RED, HiveTracker.Config.fromConstants());
        TeleOpTipGate gate = new TeleOpTipGate();
        Side up = tracker.upSide();
        run(w, tracker, gate, ALIGN, 2.0, true);
        w.trueUp = up.opposite();             // the tip: no tags from this side any more
        run(w, tracker, gate, FEED, 3.0, true);
        assertEquals(up.opposite(), tracker.upSide());
    }

    /**
     * Situation: calls straight to the gate: not aiming, aiming without a sighting, aiming after one, no field pose, and leaving
     * the aim.
     * Expected: the side opposite the UP cell (guess off) except while aiming after a sighting with a field pose.
     */
    @Test
    public void theGateOpensOnlyWhileAimingAfterASighting() {
        ShootWorld w = new ShootWorld(Alliance.RED, anchor(), false);
        HiveTracker tracker = new HiveTracker(w.field, Alliance.RED, HiveTracker.Config.fromConstants());
        TeleOpTipGate gate = new TeleOpTipGate();
        Side off = tracker.upSide().opposite();
        Pose2 onUpSide = w.pose();
        assertEquals(tracker.upSide(), HiveTracker.sideOf(onUpSide, w.field));
        VisionFrame empty = new VisionFrame(VisionFrame.Status.OK, true, 0.0, 0.0, Collections.<TagObservation>emptyList());
        List<ClusterView> none = Collections.emptyList();
        w.t += ShootWorld.DT;
        VisionFrame seen = w.makeFrame();
        List<ClusterView> views = w.analyzer.analyze(w.alliance, w.heading, seen.tags);
        assertFalse(views.isEmpty());

        assertEquals(off, gate.side(tracker, w.field, onUpSide, IDLE, seen, views));
        assertEquals(off, gate.side(tracker, w.field, onUpSide, ALIGN, empty, none));
        assertEquals(tracker.upSide(), gate.side(tracker, w.field, onUpSide, ALIGN, seen, views));
        assertEquals(tracker.upSide(), gate.side(tracker, w.field, onUpSide, FEED, empty, none));
        assertEquals("no field pose: off", off, gate.side(tracker, w.field, null, FEED, empty, none));
        assertEquals(off, gate.side(tracker, w.field, onUpSide, IDLE, empty, none));
        assertEquals("a new aim needs a new sighting", off, gate.side(tracker, w.field, onUpSide, ALIGN, empty, none));
    }
}
