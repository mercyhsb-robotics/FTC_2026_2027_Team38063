package org.firstinspires.ftc.teamcode.logic.shooting;

/** Manual-control decisions. Priority: clear a jam, then shoot, then pull in. The reverse button pushes POLLEN out at any time. */
public final class ManualRules {
    private ManualRules() {
    }

    /** What the mechanisms do this loop. Roller: 1 = pull POLLEN in, -1 = push out, 0 = off. */
    public static final class Decision {
        public final boolean shoot;
        public final int rollerDirection;
        /** Run the feeder (indexer) slowly backward. */
        public final boolean reverseIndexer;
        /** Run the flywheel slowly backward. */
        public final boolean reverseShooter;

        Decision(boolean shoot, int rollerDirection, boolean reverseIndexer, boolean reverseShooter) {
            this.shoot = shoot;
            this.rollerDirection = rollerDirection;
            this.reverseIndexer = reverseIndexer;
            this.reverseShooter = reverseShooter;
        }

        /** True if the intake pulls POLLEN in. */
        public boolean pullingIn() {
            return rollerDirection > 0;
        }
    }

    /** Decides what to do from the held buttons. */
    public static Decision decide(boolean shootAsked, boolean intakeAsked, boolean indexerJam, boolean shooterJam,
                                  boolean rollerReverseAsked) {
        boolean clearing = indexerJam || shooterJam;
        boolean shoot = shootAsked && !clearing;
        boolean pullIn = intakeAsked && !shoot && !clearing;
        int roller = rollerReverseAsked ? -1 : (pullIn ? 1 : 0);
        return new Decision(shoot, roller, indexerJam, shooterJam);
    }

    /** Flywheel speed (ticks/s) needed before feeding: the same share of {@code shootTps} as {@code minTps} is of {@code normalTps}. */
    public static double feedThresholdTps(double shootTps, double minTps, double normalTps) {
        return shootTps * minTps / normalTps;
    }

    /** Shooting speed (ticks/s) after one press; {@code direction}: +1 = faster, -1 = slower. A bad range (min not below max): no change. */
    public static double trimShootSpeed(double currentTps, int direction, double stepTps, double minTps, double maxTps) {
        if (!(minTps < maxTps)) {
            return currentTps;
        }
        return Math.max(minTps, Math.min(maxTps, currentTps + direction * stepTps));
    }

    /** Normal shooting speed (ticks/s): the target kept within the range. */
    public static double normalShootSpeed(double targetTps, double minTps, double maxTps) {
        return trimShootSpeed(targetTps, 0, 0.0, minTps, maxTps);
    }
}
