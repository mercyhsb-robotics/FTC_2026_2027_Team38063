package org.firstinspires.ftc.teamcode.autoshoot.hardware;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.autoshoot.core.Button;

/**
 * Reads a {@link Button} from the SDK's Gamepad, so button assignments can live in constants
 * ({@code BioBuzzConstants.Controls}). The only place that maps the {@link Button} enum to SDK fields like {@code dpad_up}.
 */
public final class GamepadButtons {
    private GamepadButtons() {
    }

    /**
     * True for as long as the button is held (a level, not a "just pressed" edge). To detect a press, compare with the
     * previous loop.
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
            default:
                // Unknown button: "not pressed" is the safe answer.
                return false;
        }
    }
}
