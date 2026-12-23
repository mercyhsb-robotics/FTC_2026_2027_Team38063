package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/** How much planned time a late robot still needs after a step, and how much it can save. */
final class LateTimes {
    private LateTimes() {
    }

    /** Planned time (s) of the FLOWER collects after step {@code from} that no volley follows: they only fill the robot for TELEOP. */
    static double optionalAfter(RouteAnalysis plan, int from) {
        double sec = 0.0;
        for (int j = plan.steps().size() - 1; j > from; j--) {
            RouteAnalysis.StepInfo s = plan.step(j);
            if (s.step instanceof Step.Shoot) {
                break;
            }
            if (s.collect != null) {
                sec += s.durationSec;
            }
        }
        return sec;
    }

    /**
     * Least planned time (s) after a pick-up at step {@code from} that still ends in PARK. Left out: volleys that do not tip the HIVE
     * (cut when late), waits until a clock time, full-plan-only steps if {@code late}, and optional collects.
     */
    static double toParkAfter(RouteAnalysis plan, boolean late, int from) {
        double sec = 0.0;
        for (int j = from + 1; j < plan.steps().size(); j++) {
            RouteAnalysis.StepInfo s = plan.step(j);
            boolean cutWhenLate = s.step instanceof Step.Shoot && !ParkGuard.tipping(s, plan.route());
            if (!cutWhenLate && !(late && plan.route().fullPlanOnly(j)) && !ParkGuard.holdsUntil(s)) {
                sec += s.durationSec;
            }
        }
        return sec - optionalAfter(plan, from);
    }

    /**
     * Planned time (s) of the pick-ups after a volley that may be dropped to keep the volley: only if the tip wait before it gives up
     * by the end of AUTO, else 0.
     */
    static double droppableAfterVolley(RouteAnalysis plan, int volley) {
        int wait = volley - 1;
        while (wait >= 0 && !(plan.step(wait).step instanceof Step.WaitForTip)) {
            wait--;
        }
        double sec = 0.0;
        if (wait >= 0 && ((Step.WaitForTip) plan.step(wait).step).giveUpByAutoEnd()) {
            for (int j = volley + 1; j < plan.steps().size(); j++) {
                RouteAnalysis.StepInfo s = plan.step(j);
                boolean garden = s.step instanceof Step.Intake && ((Step.Intake) s.step).source() == IntakeSource.GARDEN;
                if (s.collect != null || garden) {
                    sec += s.durationSec;
                }
            }
        }
        return sec;
    }
}
