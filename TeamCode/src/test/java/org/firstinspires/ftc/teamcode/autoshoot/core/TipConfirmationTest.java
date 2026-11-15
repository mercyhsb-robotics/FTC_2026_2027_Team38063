package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Tests {@link TipConfirmation} (the camera has seen the new cell UP, steady for the settle time) and the deadline wrapper {@link TipWait}.
 * A timer or a missing camera never confirms. Hand-made frames (25 per second) feed the real tracker; the red HIVE starts AUDIENCE up.
 */
public class TipConfirmationTest {
    private static final double SETTLE = BioBuzzConstants.Vision.HIVE_STABLE_SEEN_SEC;
    /** Time between new camera frames (s): 25 frames per second. */
    private static final double FRAME = 0.04;

    private final FieldModel field = new FieldModel();

    /** The tracker, the confirmation of the REAR cell and a clock, wired as the autonomous loop wires them. */
    private final class Rig {
        final HiveTracker tracker = new HiveTracker(field, Alliance.RED, HiveTracker.Config.fromConstants());
        final TipConfirmation confirmation = new TipConfirmation(tracker, Side.REAR, TipConfirmation.Config.fromConstants());
        double t;

        /** One loop with a new, usable camera frame showing the given views. */
        TipConfirmation.State frame(List<ClusterView> views) {
            t += FRAME;
            VisionFrame f = new VisionFrame(VisionFrame.Status.OK, true, 0.05, t, Collections.<TagObservation>emptyList());
            tracker.update(t, f, views, Side.REAR);
            return confirmation.update(t, f, views);
        }

        /** One loop where the camera delivers the given status instead of a picture. */
        TipConfirmation.State camera(VisionFrame.Status status) {
            t += FRAME;
            VisionFrame f = VisionFrame.unavailable(status, t);
            tracker.update(t, f, Collections.<ClusterView>emptyList(), Side.REAR);
            return confirmation.update(t, f, Collections.<ClusterView>emptyList());
        }

        /** Runs {@code seconds} of frames that all show the same views; returns the state after the last one. */
        TipConfirmation.State run(double seconds, List<ClusterView> views) {
            TipConfirmation.State s = confirmation.state();
            for (double end = t + seconds; t < end - 1e-9; ) {
                s = frame(views);
            }
            return s;
        }
    }

    private ClusterView cluster(Side side, ClusterView.Orientation orientation, boolean geometry) {
        CellSpec cell = field.cell(Alliance.RED, side);
        return new ClusterView(cell, 4, orientation, geometry, 10.0, 0.0, 34.0, 0.0, geometry, 0.0, 0.0);
    }

    private List<ClusterView> rearUp() {
        return Collections.singletonList(cluster(Side.REAR, ClusterView.Orientation.UP, true));
    }

    // ---- the settle time -------------------------------------------------------------------------------------------

    @Test
    public void upEvidenceForLessThanTheSettleTimeIsNotEnough() {
        Rig r = new Rig();
        assertEquals(TipConfirmation.State.WAITING, r.run(SETTLE - 2 * FRAME, rearUp()));
        assertFalse(r.confirmation.confirmed());
        assertTrue(Double.isNaN(r.confirmation.confirmedAtSec()));
        assertEquals(TipConfirmation.State.CONFIRMED, r.run(3 * FRAME, rearUp()));
        assertTrue(r.confirmation.confirmed());
        // confirmed SETTLE after the first frame (one frame of slack for the 25 Hz clock)
        assertEquals(SETTLE, r.confirmation.confirmedAtSec() - FRAME, FRAME + 1e-9);
        assertTrue("confirmed no earlier than the settle time after the first sighting", r.confirmation.confirmedAtSec() - FRAME >= SETTLE - 1e-9);
    }

    @Test
    public void aLongerSettleTimeWaitsLonger() {
        TipConfirmation.Config slow = new TipConfirmation.Config();
        slow.settleSec = 2.0;
        HiveTracker tracker = new HiveTracker(field, Alliance.RED, HiveTracker.Config.fromConstants());
        TipConfirmation c = new TipConfirmation(tracker, Side.REAR, slow);
        double t = 0;
        for (int i = 0; i < 40; i++) {                                  // 1.6 s
            t += FRAME;
            VisionFrame f = new VisionFrame(VisionFrame.Status.OK, true, 0.05, t, Collections.<TagObservation>emptyList());
            tracker.update(t, f, rearUp(), Side.REAR);
            assertEquals(TipConfirmation.State.WAITING, c.update(t, f, rearUp()));
        }
        assertTrue(c.why(t).contains("steady for"));
    }

    @Test
    public void aSingleMissingFrameStartsTheSettleTimeAgain() {
        Rig r = new Rig();
        assertEquals(TipConfirmation.State.WAITING, r.run(SETTLE - 3 * FRAME, rearUp()));
        // one frame without the cluster (the HIVE rocks)
        assertEquals(TipConfirmation.State.WAITING, r.frame(Collections.<ClusterView>emptyList()));
        assertEquals("the run is broken", 0.0, r.confirmation.seenSteadySec(r.t), 1e-9);
        // another stretch just under the settle time is still not enough
        assertEquals(TipConfirmation.State.WAITING, r.run(SETTLE - 3 * FRAME, rearUp()));
        assertFalse(r.confirmation.confirmed());
        assertEquals(TipConfirmation.State.CONFIRMED, r.run(4 * FRAME, rearUp()));
    }

    @Test
    public void aRepeatedFrameNeitherStartsNorBreaksTheRun() {
        Rig r = new Rig();
        r.run(0.2, rearUp());
        double steady = r.confirmation.seenSteadySec(r.t);
        // a repeat of the old frame (newFrame false) changes nothing
        r.t += 0.01;
        VisionFrame repeat = new VisionFrame(VisionFrame.Status.OK, false, 0.06, r.t, Collections.<TagObservation>emptyList());
        r.tracker.update(r.t, repeat, Collections.<ClusterView>emptyList(), Side.REAR);
        assertEquals(TipConfirmation.State.WAITING, r.confirmation.update(r.t, repeat, Collections.<ClusterView>emptyList()));
        assertEquals(steady + 0.01, r.confirmation.seenSteadySec(r.t), 1e-9);
    }

    // ---- what counts as seeing the cell UP -----------------------------------------------------------------------

    @Test
    public void aClusterThatReadsDownOrHasNoGeometryNeverConfirms() {
        Rig down = new Rig();
        assertEquals(TipConfirmation.State.WAITING, down.run(3.0, Collections.singletonList(cluster(Side.REAR, ClusterView.Orientation.DOWN, true))));
        Rig unknown = new Rig();
        assertEquals(TipConfirmation.State.WAITING, unknown.run(3.0, Collections.singletonList(cluster(Side.REAR, ClusterView.Orientation.UNKNOWN, false))));
        // UP but only a bearing, no range or position: not a full geometry
        Rig partial = new Rig();
        assertEquals(TipConfirmation.State.WAITING, partial.run(3.0, Collections.singletonList(cluster(Side.REAR, ClusterView.Orientation.UP, false))));
        assertTrue(partial.confirmation.why(partial.t), partial.confirmation.why(partial.t).contains("has not yet seen"));
    }

    @Test
    public void theOtherCellsClusterDoesNotCount() {
        // the old cell (AUDIENCE) reading UP is not the cell the robot waits for
        Rig r = new Rig();
        assertEquals(TipConfirmation.State.WAITING, r.run(3.0, Collections.singletonList(cluster(Side.AUDIENCE, ClusterView.Orientation.UP, true))));
    }

    // ---- no camera, no confirmation ---------------------------------------------------------------------------

    @Test
    public void everyKindOfDeadCameraNeverConfirmsAndSaysSo() {
        for (VisionFrame.Status status : VisionFrame.Status.values()) {
            if (status == VisionFrame.Status.OK) {
                continue;
            }
            Rig r = new Rig();
            TipConfirmation.State s = TipConfirmation.State.WAITING;
            for (int i = 0; i < 1500; i++) {                                // 60 s
                s = r.camera(status);
            }
            assertEquals(status.name(), TipConfirmation.State.NO_CAMERA, s);
            assertFalse(status.name(), r.confirmation.confirmed());
            assertTrue(status.name(), r.confirmation.why(r.t).contains("no camera"));
        }
    }

    @Test
    public void aCameraThatDiesLosesTheSettleClockAndNeedsAFreshStretch() {
        Rig r = new Rig();
        r.run(SETTLE - 3 * FRAME, rearUp());
        assertEquals(TipConfirmation.State.NO_CAMERA, r.camera(VisionFrame.Status.STALLED));
        assertEquals(0.0, r.confirmation.seenSteadySec(r.t), 1e-9);
        assertTrue(r.confirmation.why(r.t), r.confirmation.why(r.t).contains("stopped delivering frames"));
        // the old sighting does not count towards the settle time
        assertEquals(TipConfirmation.State.WAITING, r.run(SETTLE - 3 * FRAME, rearUp()));
        assertEquals(TipConfirmation.State.CONFIRMED, r.run(4 * FRAME, rearUp()));
    }

    // ---- the driver and a guess do not confirm ---------------------------------------------------------------------

    @Test
    public void theDriversButtonAndTheAssumeTheOtherSideFlipDoNotCountInAuto() {
        // the driver's word confirms the tracker for TeleOp, but not by the camera
        Rig driver = new Rig();
        driver.tracker.forceUp(Side.REAR);
        assertTrue(driver.tracker.confirmed());
        assertFalse(driver.tracker.cameraConfirmed());
        assertEquals(TipConfirmation.State.WAITING, driver.run(10.0, Collections.<ClusterView>emptyList()));
        assertFalse(driver.confirmation.confirmed());
        assertFalse(driver.tracker.cameraConfirmed());
        // a guess ("tags never seen, assume the other side") is unconfirmed
        Rig guess = new Rig();
        guess.tracker.flipBecauseUnseen();
        assertEquals(Side.REAR, guess.tracker.upSide());
        assertFalse(guess.tracker.confirmed());
        assertFalse(guess.tracker.cameraConfirmed());
        assertEquals(TipConfirmation.State.WAITING, guess.run(10.0, Collections.<ClusterView>emptyList()));
        assertFalse(guess.confirmation.confirmed());
        assertTrue(guess.confirmation.why(guess.t), guess.confirmation.why(guess.t).contains("has not yet seen"));
    }

    @Test
    public void theCameraAgreeingWithTheDriverIsConfirmationByTheCamera() {
        // the driver forced the right side AND the camera sees the cluster steady: that is camera evidence
        Rig r = new Rig();
        r.tracker.forceUp(Side.REAR);
        assertEquals(TipConfirmation.State.CONFIRMED, r.run(SETTLE + 3 * FRAME, rearUp()));
        assertTrue(r.tracker.cameraConfirmed());
    }

    @Test
    public void aDriversWordPlusAContradictoryPictureIsNotCameraEvidence() {
        // Driver forced REAR; the camera shows BOTH clusters UP. Both cannot be up, so there is no camera evidence and nothing is confirmed
        // (nobody drives in AUTO, and a driver's word is not a tip).
        List<ClusterView> contradictory = new ArrayList<ClusterView>();
        contradictory.add(cluster(Side.REAR, ClusterView.Orientation.UP, true));
        contradictory.add(cluster(Side.AUDIENCE, ClusterView.Orientation.UP, true));
        Rig r = new Rig();
        r.tracker.forceUp(Side.REAR);
        assertEquals(TipConfirmation.State.WAITING, r.run(10.0, contradictory));
        assertTrue("the tracker still believes the driver", r.tracker.confirmed() && r.tracker.upSide() == Side.REAR);
        assertFalse(r.tracker.cameraConfirmed());
        assertFalse(r.confirmation.confirmed());
        assertTrue(r.confirmation.why(r.t), r.confirmation.why(r.t).contains("does not yet believe, from the camera"));
        assertEquals(TipConfirmation.State.CONFIRMED, r.run(SETTLE + 3 * FRAME, rearUp()));
    }

    @Test
    public void theTrackerKnowsWhenItsBeliefCameFromTheCamera() {
        Rig r = new Rig();
        assertFalse("the match-start belief has not been seen yet", r.tracker.cameraConfirmed());
        // the camera shows REAR UP: the belief changes by vision and is camera-confirmed
        r.run(0.5, rearUp());
        assertEquals(Side.REAR, r.tracker.upSide());
        assertTrue(r.tracker.cameraConfirmed());
        assertTrue(r.tracker.confirmed());
        r.tracker.toggle();
        assertFalse(r.tracker.cameraConfirmed());
        // a belief restored from a saved state is not camera-confirmed either
        r.tracker.reset(Side.REAR, true);
        assertFalse(r.tracker.cameraConfirmed());
    }

    @Test
    public void tagsThatVanishAfterASteadySightingClearTheCameraConfirmation() {
        // tags vanish after a steady sighting: the tracker suspects a tip and flips, unconfirmed
        Rig r = new Rig();
        r.run(1.0, rearUp());
        assertTrue(r.tracker.cameraConfirmed());
        r.run(BioBuzzConstants.Vision.HIVE_LOST_SEC + 0.2, Collections.<ClusterView>emptyList());
        assertEquals("suspected tip: the other cell is believed up now", Side.AUDIENCE, r.tracker.upSide());
        assertFalse(r.tracker.cameraConfirmed());
        assertFalse(r.tracker.confirmed());
    }

    // ---- latching, and the spill zone (where balls roll after a tip) -----------------------------------------

    @Test
    public void onceConfirmedItStaysConfirmed() {
        Rig r = new Rig();
        r.run(SETTLE + 3 * FRAME, rearUp());
        double at = r.confirmation.confirmedAtSec();
        assertTrue(r.confirmation.confirmed());
        // the volley's shot gate watches the cluster; this class never un-confirms
        r.run(2.0, Collections.<ClusterView>emptyList());
        r.camera(VisionFrame.Status.NOT_CONNECTED);
        assertTrue(r.confirmation.confirmed());
        assertEquals(at, r.confirmation.confirmedAtSec(), 0.0);
        assertEquals("", r.confirmation.why(r.t));
    }

    @Test
    public void theSpillZoneIsForbiddenUntilTheConfirmedTimePlusTheClearTime() {
        Rig r = new Rig();
        assertTrue("not confirmed: the robot must stay out", Double.isNaN(r.confirmation.spillClearAtSec()));
        r.run(SETTLE + 3 * FRAME, rearUp());
        assertEquals(r.confirmation.confirmedAtSec() + BioBuzzConstants.Auto.TIP_SPILL_CLEAR_SEC, r.confirmation.spillClearAtSec(), 1e-9);
    }

    // ---- TipWait: a deadline only ENDS the wait, never allows a shot ----------------------------------

    private TipWait wait(Rig r, double giveUpSec) {
        return new TipWait(r.confirmation, giveUpSec);
    }

    private TipWait.Outcome loop(Rig r, TipWait w, List<ClusterView> views) {
        r.t += FRAME;
        VisionFrame f = new VisionFrame(VisionFrame.Status.OK, true, 0.05, r.t, Collections.<TagObservation>emptyList());
        r.tracker.update(r.t, f, views, Side.REAR);
        return w.update(r.t, f, views);
    }

    @Test
    public void theWaitEndsConfirmedWhenTheCameraConfirmsInTime() {
        Rig r = new Rig();
        TipWait w = wait(r, 20.0);
        for (int i = 0; i < 200; i++) {                                    // 8 s of nothing: the partner has not tipped yet
            assertEquals(TipWait.Outcome.WAITING, loop(r, w, Collections.<ClusterView>emptyList()));
            assertFalse(w.volleyMayStart());
        }
        TipWait.Outcome o = TipWait.Outcome.WAITING;
        for (int i = 0; i < 40 && o == TipWait.Outcome.WAITING; i++) {     // the cell comes up
            o = loop(r, w, rearUp());
        }
        assertEquals(TipWait.Outcome.CONFIRMED, o);
        assertTrue(w.volleyMayStart());
        assertFalse(w.gaveUp());
        assertEquals(w.endedAtSec(), r.confirmation.confirmedAtSec(), 1e-9);
        assertEquals("", w.why(r.t));
        assertEquals(TipWait.Outcome.CONFIRMED, loop(r, w, Collections.<ClusterView>emptyList()));
    }

    @Test
    public void theWaitGivesUpAtItsDeadlineWhenTheTipNeverComes() {
        Rig r = new Rig();
        TipWait w = wait(r, 20.0);
        TipWait.Outcome o = TipWait.Outcome.WAITING;
        while (r.t < 25.0) {
            o = loop(r, w, Collections.<ClusterView>emptyList());
            if (r.t < 20.0 - FRAME) {
                assertEquals("waits until the deadline on the route clock", TipWait.Outcome.WAITING, o);
            }
        }
        assertEquals(TipWait.Outcome.GAVE_UP, o);
        assertTrue(w.gaveUp());
        assertFalse("a time never lets the robot shoot, it only ends the wait", w.volleyMayStart());
        assertEquals(20.0, w.endedAtSec(), FRAME);
        assertTrue(w.endedAtSec() >= 20.0);
        assertTrue(w.why(r.t), w.why(r.t).contains("gave up at 20."));
        assertTrue(w.why(r.t), w.why(r.t).contains("has not yet seen"));
    }

    @Test
    public void aTipConfirmedAfterTheDeadlineDoesNotCount() {
        // the cluster appears at 12 s but the deadline is 12.2 s: the settle time does not fit
        Rig r = new Rig();
        TipWait w = wait(r, 12.2);
        while (r.t < 12.0) {
            loop(r, w, Collections.<ClusterView>emptyList());
        }
        TipWait.Outcome o = TipWait.Outcome.WAITING;
        while (r.t < 14.0) {
            o = loop(r, w, rearUp());
        }
        assertEquals(TipWait.Outcome.GAVE_UP, o);
        assertFalse(w.volleyMayStart());
        assertEquals("a later confirmation does not undo it", TipWait.Outcome.GAVE_UP, loop(r, w, rearUp()));
    }

    @Test
    public void withNoCameraTheWaitRunsOutAtTheDeadlineAndTheVolleyIsSkipped() {
        Rig r = new Rig();
        TipWait w = wait(r, 15.0);
        TipWait.Outcome o = TipWait.Outcome.WAITING;
        while (r.t < 20.0) {
            r.t += FRAME;
            VisionFrame dead = VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, r.t);
            r.tracker.update(r.t, dead, Collections.<ClusterView>emptyList(), Side.REAR);
            o = w.update(r.t, dead, Collections.<ClusterView>emptyList());
        }
        assertEquals(TipWait.Outcome.GAVE_UP, o);
        assertFalse(w.volleyMayStart());
        assertEquals(TipConfirmation.State.NO_CAMERA, r.confirmation.state());
        assertTrue(w.why(r.t), w.why(r.t).contains("no camera"));
    }

    @Test
    public void aDeadlineThatHasPassedAlreadyMeansNoWaitingAtAll() {
        Rig r = new Rig();
        TipWait w = wait(r, 0.0);
        assertEquals(TipWait.Outcome.GAVE_UP, loop(r, w, rearUp()));
        assertFalse(w.volleyMayStart());
    }

    @Test
    public void everyOutcomeIsReportedOnceAndNeverChanges() {
        List<TipWait.Outcome> seen = new ArrayList<TipWait.Outcome>();
        Rig r = new Rig();
        TipWait w = wait(r, 2.0);
        for (int i = 0; i < 100; i++) {
            TipWait.Outcome o = loop(r, w, Collections.<ClusterView>emptyList());
            if (seen.isEmpty() || seen.get(seen.size() - 1) != o) {
                seen.add(o);
            }
        }
        assertEquals(java.util.Arrays.asList(TipWait.Outcome.WAITING, TipWait.Outcome.GAVE_UP), seen);
    }
}
