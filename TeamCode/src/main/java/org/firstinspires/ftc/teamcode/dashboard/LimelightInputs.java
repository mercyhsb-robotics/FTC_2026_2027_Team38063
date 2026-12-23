package org.firstinspires.ftc.teamcode.dashboard;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

/** The camera values Kinetic publishes as "Limelight/&lt;field&gt;". The nearest tag's values are NaN until one was seen, then keep the last. */
public final class LimelightInputs {
    @KineticInput(role = KineticRoles.VISION_STATUS) public String status = "";
    @KineticInput(role = KineticRoles.VISION_VALID) public boolean valid;
    public boolean newFrame;
    @KineticInput(role = KineticRoles.LATENCY_MS, units = "ms") public double ageMs;
    @KineticInput(role = KineticRoles.TAG_COUNT) public int tagCount;
    @KineticInput(role = KineticRoles.TAG_IDS) public int[] tags = new int[0];
    @KineticInput(role = KineticRoles.FPS, units = "Hz") public double fps = Double.NaN;

    // the nearest tag
    @KineticInput(role = KineticRoles.TAG_ID) public double tagId = Double.NaN;
    @KineticInput(role = KineticRoles.TX, units = "deg") public double tx = Double.NaN;
    @KineticInput(role = KineticRoles.TY, units = "deg") public double ty = Double.NaN;
    @KineticInput(role = KineticRoles.TA, units = "%") public double ta = Double.NaN;
    /** Floor range, not the straight-line range. */
    @KineticInput(role = KineticRoles.TARGET_RANGE, units = "in") public double rangeIn = Double.NaN;
    @KineticInput(units = "in") public double forwardIn = Double.NaN;
    @KineticInput(units = "in") public double leftIn = Double.NaN;
    @KineticInput(units = "in") public double heightIn = Double.NaN;
}
