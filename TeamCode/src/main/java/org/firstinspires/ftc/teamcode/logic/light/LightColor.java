package org.firstinspires.ftc.teamcode.logic.light;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/** The colors of the goBILDA RGB indicator light, each with its servo position. */
public enum LightColor {
    OFF(BioBuzzConstants.Light.OFF),
    RED(BioBuzzConstants.Light.RED),
    ORANGE(BioBuzzConstants.Light.ORANGE),
    YELLOW(BioBuzzConstants.Light.YELLOW),
    SAGE(BioBuzzConstants.Light.SAGE),
    GREEN(BioBuzzConstants.Light.GREEN),
    AZURE(BioBuzzConstants.Light.AZURE),
    BLUE(BioBuzzConstants.Light.BLUE),
    INDIGO(BioBuzzConstants.Light.INDIGO),
    VIOLET(BioBuzzConstants.Light.VIOLET),
    WHITE(BioBuzzConstants.Light.WHITE);

    /** Servo position (0-1) that shows this color. */
    public final double position;

    LightColor(double position) {
        this.position = position;
    }
}
