package org.firstinspires.ftc.teamcode.logic.routes;

/** One finding of the {@link RouteValidator}. ERROR = the route cannot work or breaks a rule. WARN = check it on the field. */
public final class Issue {

    public enum Severity {
        ERROR,
        WARN
    }

    /** The rule behind a finding, with its BIOBUZZ manual (TU12, 2026-12-05) number. */
    public enum Rule {
        START_G304("G304", "legal start placement"),
        FIELD_BOUNDS("9.2", "stay inside the field"),
        HIVE_KEEPOUT("G417/G409", "keep out of the HIVE frame"),
        /** G418 allows touching a FLOWER while taking POLLEN; the keep-out is our own margin. */
        FLOWER_KEEPOUT("G304.D/G418", "keep out of FLOWER plates"),
        FLOWER_COLLECT("9.7/G418.B", "collect the FLOWER's POLLEN with the shovel"),
        SIDE_G402("G402", "stay on the own side in AUTO"),
        CAPACITY_G407("G407", "at most 4 POLLEN held"),
        SOURCE("10.3.1/G402", "POLLEN sources"),
        /** G401 is "no driver input in AUTO"; the old name stays. */
        TIME_G401("10.1/10.4", "finish within the 30 s AUTO"),
        END_POSE("-", "end pose outside the HIVE frame box"),
        SHOOT_POSE("G417", "shooting pose"),
        SHOOT_TARGET("G417", "shoot at an UP cell"),
        PARK_ZONE("10.5.4", "PARK inside the LOADING ZONE"),
        LEAVE_QA21("10.5.4/QA21", "LEAVE needs the robot off every wall at the end"),
        /** Under the HIVE only square to the lane (the only way the robot fits our half). */
        HIVE_LANE("G402/G409", "drive under the HIVE only square to the lane and after the tips"),
        SPILL_G409("G409", "stay out of where a tipped cell's POLLEN and NECTAR fall"),
        TIP_ASSUMPTION("-", "first-tip assumption"),
        TIP_MARGIN("QA46", "plan a spare POLLEN for a cell that holds NECTAR"),
        IMPLICIT_MOVE("-", "pose reached by an unplanned move"),
        PATH_SHAPE("-", "a path the robot can follow");

        private final String manualRule;
        private final String title;

        Rule(String manualRule, String title) {
            this.manualRule = manualRule;
            this.title = title;
        }

        /** The manual rule number(s), e.g. "G402"; "-" for a design rule. */
        public String manualRule() {
            return manualRule;
        }

        public String title() {
            return title;
        }
    }

    public final Severity severity;
    /** Step index (0-based), or -1 for the whole route. */
    public final int stepIndex;
    public final Rule rule;
    public final String message;

    public Issue(Severity severity, int stepIndex, Rule rule, String message) {
        this.severity = severity;
        this.stepIndex = stepIndex;
        this.rule = rule;
        this.message = message;
    }

    public boolean isError() {
        return severity == Severity.ERROR;
    }

    /** Step number as in the diagram: 1-based, 0 for the whole route. */
    public int stepNumber() {
        return stepIndex + 1;
    }

    @Override
    public String toString() {
        String where = stepIndex < 0 ? "route" : "step " + stepNumber();
        return severity + " " + where + " [" + rule.manualRule() + "] " + message;
    }
}
