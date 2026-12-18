package org.firstinspires.ftc.teamcode.logic.bench;

/**
 * LL #1 is the match camera: a bench never moves it off the match pipeline or sends it Python inputs, unless the settings allow
 * it (ALLOW_LL1_PIPELINE_CHANGES, with a mentor's OK). Plain Java.
 */
public final class Ll1Guard {
    /** Short reason for the Driver Station screen (the log gets the long one). */
    public static final String SCREEN_TEXT = "match camera: needs mentor OK + ALLOW_LL1_PIPELINE_CHANGES";

    private Ll1Guard() {
    }

    /**
     * Why a bench may not run on this camera, or "" if it may.
     *
     * @param camera   1 = LL #1, 2 = LL #2 (the bench's camera setting)
     * @param changes  the run would select a pipeline other than the match pipeline, or send Python inputs
     * @param allowLl1 ALLOW_LL1_PIPELINE_CHANGES
     */
    public static String refusal(int camera, boolean changes, boolean allowLl1) {
        if (camera != 1 || !changes || allowLl1) {
            return "";
        }
        return "LL #1 is the match camera and must not be changed without a mentor's OK: with it, set"
                + " ALLOW_LL1_PIPELINE_CHANGES = true (bench guide section 3.6, restored in section 10); no request was sent";
    }
}
