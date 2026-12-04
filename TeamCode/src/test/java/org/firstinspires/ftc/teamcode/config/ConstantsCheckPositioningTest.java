package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests {@link ConstantsCheck#checkPositioning}: the camera position filter numbers. A typo such as alpha 3 (overshoots every image)
 * or an outlier count of 1 (one bad image turns or moves the pose at once) must stop BioBuzzRobot INIT, but never an auto
 * (the autos do not use this filter).
 */
public class ConstantsCheckPositioningTest {
    private static final double[] GOOD_LIMITS = {12.0, 10.0, 4.0, 6.0};

    private static ConstantsCheck.Report check(double headingAlpha, double positionAlpha, int headingFrames, int positionFrames,
                                               int firstLockFrames, double[] limits) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkPositioning(r, headingAlpha, positionAlpha, headingFrames, positionFrames, firstLockFrames, limits);
        return r;
    }

    /** Situation: the shipped numbers, and alpha exactly 1. Expected: no error, in the single check and in both INIT checks. */
    @Test
    public void theShippedNumbersAreAccepted() {
        assertTrue(check(AutoAimSettings.Positioning.HEADING_FILTER_ALPHA, AutoAimSettings.Positioning.POSITION_FILTER_ALPHA,
                AutoAimSettings.Positioning.HEADING_OUTLIER_FRAMES, AutoAimSettings.Positioning.POSITION_OUTLIER_FRAMES,
                AutoAimSettings.Positioning.FIRST_LOCK_FRAMES, new double[]{AutoAimSettings.Positioning.HEADING_OUTLIER_DEG,
                        AutoAimSettings.Positioning.POSITION_OUTLIER_IN, AutoAimSettings.Positioning.FIRST_LOCK_AGREE_IN,
                        AutoAimSettings.Positioning.FIRST_LOCK_AGREE_DEG}).errors.isEmpty());
        assertTrue(check(1.0, 1.0, 2, 2, 2, GOOD_LIMITS).errors.isEmpty());
        for (String e : ConstantsCheck.runBioBuzz().errors) {
            assertFalse(e, e.contains("Positioning.") || e.contains("CameraServo."));
        }
    }

    /** Situation: alpha 3 instead of 0.3, or 0. Expected: an ERROR naming the setting. */
    @Test
    public void anAlphaOutsideZeroToOneIsAnError() {
        assertOneError(check(0.2, 3.0, 5, 3, 3, GOOD_LIMITS), "POSITION_FILTER_ALPHA");
        assertOneError(check(0.0, 0.3, 5, 3, 3, GOOD_LIMITS), "HEADING_FILTER_ALPHA");
    }

    /** Situation: an outlier or first-lock count of 1. Expected: an ERROR naming it (one image must not move the pose). */
    @Test
    public void aCountOfOneImageIsAnError() {
        assertOneError(check(0.2, 0.3, 1, 3, 3, GOOD_LIMITS), "HEADING_OUTLIER_FRAMES");
        assertOneError(check(0.2, 0.3, 5, 1, 3, GOOD_LIMITS), "POSITION_OUTLIER_FRAMES");
        assertOneError(check(0.2, 0.3, 5, 3, 0, GOOD_LIMITS), "FIRST_LOCK_FRAMES");
    }

    /** Situation: each gate set to 0 in turn. Expected: an ERROR naming that setting. */
    @Test
    public void aGateOfZeroIsAnError() {
        String[] names = {"HEADING_OUTLIER_DEG", "POSITION_OUTLIER_IN", "FIRST_LOCK_AGREE_IN", "FIRST_LOCK_AGREE_DEG"};
        for (int i = 0; i < names.length; i++) {
            double[] limits = GOOD_LIMITS.clone();
            limits[i] = 0.0;
            assertOneError(check(0.2, 0.3, 5, 3, 3, limits), names[i]);
        }
    }

    /** Situation: each camera-first aim time set to 0 (the autos use these too). Expected: an ERROR naming it. */
    @Test
    public void aCameraAimTimeOfZeroIsAnError() {
        ConstantsCheck.Report ok = new ConstantsCheck.Report();
        ConstantsCheck.checkCameraAimTimes(ok, 3.0, 0.25);
        assertTrue(ok.errors.toString(), ok.errors.isEmpty());
        ConstantsCheck.Report gap = new ConstantsCheck.Report();
        ConstantsCheck.checkCameraAimTimes(gap, 0.0, 0.25);
        assertOneError(gap, "GAP_MAX_SEC");
        ConstantsCheck.Report age = new ConstantsCheck.Report();
        ConstantsCheck.checkCameraAimTimes(age, 3.0, 0.0);
        assertOneError(age, "MAX_FRAME_AGE_SEC");
    }

    /**
     * Situation: a bad Positioning setting (alpha 0, outlier count 1) on the robot.
     * Expected: BioBuzzRobot INIT (runBioBuzz) reports it; the auto INIT check (run) does not, so the Auto Route Picker still starts.
     */
    @Test
    public void aPositioningTypoStopsOnlyBioBuzzRobot() {
        double alpha = AutoAimSettings.Positioning.HEADING_FILTER_ALPHA;
        int frames = AutoAimSettings.Positioning.POSITION_OUTLIER_FRAMES;
        try {
            AutoAimSettings.Positioning.HEADING_FILTER_ALPHA = 0.0;
            AutoAimSettings.Positioning.POSITION_OUTLIER_FRAMES = 1;
            for (String e : ConstantsCheck.run().errors) {
                assertFalse(e, e.contains("Positioning."));
            }
            String bio = ConstantsCheck.runBioBuzz().errors.toString();
            assertTrue(bio, bio.contains("HEADING_FILTER_ALPHA"));
            assertTrue(bio, bio.contains("POSITION_OUTLIER_FRAMES"));
        } finally {
            AutoAimSettings.Positioning.HEADING_FILTER_ALPHA = alpha;
            AutoAimSettings.Positioning.POSITION_OUTLIER_FRAMES = frames;
        }
    }

    private static void assertOneError(ConstantsCheck.Report r, String name) {
        assertEquals(r.errors.toString(), 1, r.errors.size());
        assertTrue(r.errors.get(0), r.errors.get(0).contains(name));
    }
}
