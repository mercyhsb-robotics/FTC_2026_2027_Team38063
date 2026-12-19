package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.position.StartChoice;
import org.firstinspires.ftc.teamcode.logic.routes.HiveFill;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;

/**
 * The TeleOp Driver Station lines built from pure text: each fits the Driver Hub in landscape (at most {@link ScreenText#MAX}
 * characters, no wrapping). The assist lines are checked in ParkAssistSimTest and FlowerAssistTest, the AUTO menu in RoutePickerTest.
 */
public class DriverHubLinesTest {

    private static void fits(String line) {
        assertTrue(line.length() + " characters: " + line, line.length() <= ScreenText.MAX);
    }

    /** Situation: every sticks mode with the real buttons and the longest ones. Expected: "Sticks: ..." fits. */
    @Test
    public void everySticksLineFits() {
        Button[][] buttons = {{Controls.DRIVE_MODE_BUTTON, Controls.HEADING_RESET_BUTTON, Controls.SLOW_MODE_BUTTON},
                {Button.RIGHT_STICK_BUTTON, Button.RIGHT_STICK_BUTTON, Button.RIGHT_STICK_BUTTON}};
        boolean[] tf = {false, true};
        for (Button[] b : buttons) {
            for (boolean legacy : tf) {
                for (boolean field : tf) {
                    for (boolean assist : tf) {
                        for (boolean known : tf) {
                            for (boolean lost : tf) {
                                fits("Sticks: " + BioBuzzRobot.sticksLine(legacy, field, assist, known, lost, b[0], b[1], b[2]));
                            }
                        }
                    }
                }
            }
        }
    }

    /** Situation: the fixed alert lines of the three match OpModes. Expected: each fits. */
    @Test
    public void theAlertLinesFit() {
        fits(BioBuzzRobot.SHOVEL_FROM_AUTO_LINE);
        fits(ManualTeleOp.shovelFromAutoLine());
        fits(DiagnosticsSettings.KINETIC_LINK_ON_LINE);
        for (String line : ScreenText.wrap(HeadingStatus.warning(true, true, false, Controls.HEADING_RESET_BUTTON, 0.5))) {
            fits(line);
        }
    }

    /** Situation: every start choice and both HIVE sides with every fill text. Expected: the BioBuzzRobot lines fit. */
    @Test
    public void theStartAndHiveLinesFit() {
        StartChoice c = new StartChoice();
        for (int i = 0; i < StartChoice.Option.values().length; i++) {
            fits("Start: " + c.screenText() + "; " + Controls.SHOOT_BUTTON.shortLabel() + ": next");
            c.next();
        }
        List<String> fills = new ArrayList<String>();
        for (Side side : Side.values()) {
            HiveFill f = HiveFill.unknown(side);
            fills.add(f.text());
            f = HiveFill.start(side);
            fills.add(f.text());
            f.fired(side, 3);
            fills.add(f.text());
            for (String fill : fills) {
                fits("HIVE up: " + side + " ? " + fill);
            }
        }
    }
}
