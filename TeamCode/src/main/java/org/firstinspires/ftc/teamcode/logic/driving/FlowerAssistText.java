package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.Controls;

/** The words of {@link FlowerAssist}: a short Driver Station line and the full text for the match log. */
final class FlowerAssistText {
    private FlowerAssistText() {
    }

    /** At most 42 characters. */
    static String shortLine(FlowerAssist a) {
        String button = Controls.FLOWER_BUTTON == null ? "the button" : Controls.FLOWER_BUTTON.shortLabel();
        switch (a.state()) {
            case IDLE:
                if (a.handOutNow()) {
                    return "FLOWER: still OUT, let go of " + button + " to stow";
                }
                if (a.waitingToStow()) {
                    return "FLOWER: still OUT, drive straight back";
                }
                return a.blocked() ? "FLOWER off: shoot/park/jam has priority" : "FLOWER ready: come EMPTY, hold " + button;
            case LINE_UP:
                return "FLOWER: lining up";
            case BACK_OUT:
                return a.sideWiggling() ? "FLOWER: side-to-side wiggle, intake on" : "FLOWER: backing out, then stow";
            case DONE:
                return "FLOWER: done, let go of " + button;
            case HAND:
                return "FLOWER by hand" + shortReason(a);
            default:
                return moving(a.state());
        }
    }

    /** The full text, with what to do. */
    static String detail(FlowerAssist a) {
        String button = Controls.FLOWER_BUTTON == null ? "the FLOWER button" : Controls.FLOWER_BUTTON.label();
        switch (a.state()) {
            case IDLE:
                if (a.handOutNow()) {
                    return "FLOWER: shovel still OUT while you hold " + button + " (let go to stow it)";
                }
                if (a.waitingToStow()) {
                    return "FLOWER: shovel still OUT until the robot is clear of the FLOWER: drive straight back";
                }
                return a.blocked()
                        ? "FLOWER off: shoot, park or a jam-clearing button has priority (let go of " + button + ", then press it again)"
                        : "Ready: come EMPTY (at most 4 POLLEN, G407), drive up to a FLOWER and hold " + button;
            case LINE_UP:
                return "FLOWER: lining up in front of it";
            case BACK_OUT:
                return a.sideWiggling() ? "FLOWER: side-to-side wiggle, intake on; then the shovel stows"
                        : "FLOWER: backing out, the shovel stows when clear";
            case DONE:
                return "FLOWER: collected and stowed (let go of " + button + ")";
            case HAND:
                return reason(a) + ". Holding " + button + " = shovel out and intake on, you drive";
            default:
                return moving(a.state());
        }
    }

    /** The states with one text for both. */
    private static String moving(FlowerAssist.State state) {
        switch (state) {
            case EXTEND:
                return "FLOWER: shovel going out";
            case DRIVE_IN:
                return "FLOWER: driving in slowly";
            case COLLECT:
                return "FLOWER: collecting, intake on";
            default:
                return "FLOWER: wiggling, intake on";
        }
    }

    private static String shortReason(FlowerAssist a) {
        switch (a.fault()) {
            case NO_POSE:
                return ": position unknown";
            case TOO_FAR:
                return String.format(Locale.ROOT, ": none within %.0f in", a.maxRangeIn());
            case TIMEOUT:
                return ": lining up too long";
            case STUCK:
                return ": could not back out";
            case DRIVER_OVERRIDE:
                return ": you pushed the stick";
            default:
                return "";
        }
    }

    private static String reason(FlowerAssist a) {
        switch (a.fault()) {
            case NO_POSE:
                return "FLOWER assist off: the robot does not know where it is on the field (let the camera see HIVE tags)";
            case TOO_FAR:
                return String.format(Locale.ROOT, "FLOWER assist off: no FLOWER within %.0f in", a.maxRangeIn());
            case TIMEOUT:
                return "FLOWER assist stopped: lining up took too long (is something blocking it?)";
            case STUCK:
                return "FLOWER assist stopped: the robot could not back out (is something blocking it?)";
            case DRIVER_OVERRIDE:
                return "FLOWER assist cancelled: you pushed the stick, so you are driving";
            default:
                return "FLOWER assist stopped";
        }
    }
}
