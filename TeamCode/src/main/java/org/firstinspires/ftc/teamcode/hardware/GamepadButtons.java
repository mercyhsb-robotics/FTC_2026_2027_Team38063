package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;

/**
 * Reads a {@link Button} from the SDK's Gamepad, so button assignments can live in constants
 * ({@code Controls}). The only place that maps the {@link Button} enum to SDK fields like {@code dpad_up}.
 */
public final class GamepadButtons {
    private GamepadButtons() {
    }

    /**
     * True for as long as the button is held (a level, not a "just pressed" edge). To detect a press, compare with the
     * previous loop. A trigger counts as held past Driving.TRIGGER_THRESHOLD (0-1).
     */
    public static boolean pressed(Gamepad g, Button b) {
        switch (b) {
            case DPAD_UP:
                return g.dpad_up;
            case DPAD_DOWN:
                return g.dpad_down;
            case DPAD_LEFT:
                return g.dpad_left;
            case DPAD_RIGHT:
                return g.dpad_right;
            case A:
                return g.a;
            case B:
                return g.b;
            case X:
                return g.x;
            case Y:
                return g.y;
            case LEFT_BUMPER:
                return g.left_bumper;
            case RIGHT_BUMPER:
                return g.right_bumper;
            case LEFT_STICK_BUTTON:
                return g.left_stick_button;
            case RIGHT_STICK_BUTTON:
                return g.right_stick_button;
            case BACK:
                return g.back;
            case START:
                return g.start;
            case GUIDE:
                return g.guide;
            case LEFT_TRIGGER:
                return g.left_trigger > BioBuzzConstants.Driving.TRIGGER_THRESHOLD;
            case RIGHT_TRIGGER:
                return g.right_trigger > BioBuzzConstants.Driving.TRIGGER_THRESHOLD;
            default:
                // Unknown button: "not pressed" is the safe answer.
                return false;
        }
    }
}
