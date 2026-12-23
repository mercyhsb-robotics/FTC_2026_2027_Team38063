package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shooter;

/**
 * Counts the shots of one button press and says when the hopper is empty. "Empty" counts feeder time, not clock time: while the gate
 * waits for the flywheel to recover the feeder is off, and that must not end the volley.
 */
final class VolleyCount {
    /** No ball counted yet: wait this much longer (s) for the first ball to reach the flywheel. */
    private static final double FIRST_BALL_EXTRA_SEC = 0.5;

    private final AutoShootController.Config cfg;
    private final ShotCounter counter;
    // Shots of this press: all, and those before this FEED (a press has several if the HIVE tips).
    private int shots;
    private int shotsBefore;
    // Feeder run time (s) in this FEED, the dips counted, and the feeder time at the last one.
    private double feederSec;
    private int dips;
    private double feederSecAtLastShot;

    VolleyCount(AutoShootController.Config cfg) {
        this.cfg = cfg;
        // arms anywhere in the at-speed window, so an "at speed" flywheel can always feed a ball it counts
        this.counter = new ShotCounter(cfg.dipFrac, Shooter.AT_SPEED_FLOOR_TPS, Shooter.SHOT_REFRACTORY_SEC, cfg.atBelow);
    }

    void newPress() {
        shots = 0;
        shotsBefore = 0;
    }

    /** FEED starts; the shots so far stay counted. */
    void startFeed() {
        counter.start(0.0);
        shotsBefore = shots;
        feederSec = 0.0;
        dips = 0;
        feederSecAtLastShot = 0.0;
    }

    /** True if a ball fed now would be counted (else a volley could fire more than its count, G407). */
    boolean canCount(double nowSec, boolean atSpeed, double targetTps, double measuredTps) {
        return counter.canCount(nowSec, atSpeed, targetTps, measuredTps);
    }

    /** One FEED loop of {@code dtSec} (s). */
    void update(double nowSec, double dtSec, boolean feederOn, boolean atSpeed, double targetTps, double measuredTps) {
        if (feederOn) {
            feederSec += dtSec;
        }
        counter.update(nowSec, feederOn, atSpeed, targetTps, measuredTps);
        if (counter.count() != dips) {
            dips = counter.count();
            feederSecAtLastShot = feederSec;
        }
        shots = shotsBefore + Math.min(dips, cfg.maxShots - shotsBefore);
    }

    /** Shots of this press. */
    int shots() {
        return shots;
    }

    /** True once the shot limit is counted. */
    boolean full() {
        return shots >= cfg.maxShots;
    }

    double feederSeconds() {
        return feederSec;
    }

    /** Feeder time (s) since the last counted shot (all of it with none counted). */
    double feederSecondsSinceLastShot() {
        return feederSec - feederSecAtLastShot;
    }

    /** True if the feeder ran long enough with no new shot. */
    boolean hopperEmpty() {
        if (dips == 0) {
            return feederSec >= cfg.emptyAfterLastShotSec + FIRST_BALL_EXTRA_SEC + Math.max(0.0, cfg.firstBallMoreSec);
        }
        return noBallSinceLastShot();
    }

    /** Same, without the extra time for a first ball. */
    boolean noBallSinceLastShot() {
        return feederSecondsSinceLastShot() >= (cfg.emptyBetweenBallsSec > 0.0 ? cfg.emptyBetweenBallsSec : cfg.emptyAfterLastShotSec);
    }

    /**
     * True if the feeder ran long enough for one more ball than expected: dips were missed, so stop. Not after a collect
     * (emptyBetweenBallsSec set): its slow balls take longer than this, and the empty rule ends that volley.
     */
    boolean dipsMissed() {
        int balls = (int) Math.floor(feederSec / Shooter.FEED_SECONDS_PER_SHOT + 1e-9);
        return cfg.emptyBetweenBallsSec <= 0.0 && balls >= cfg.maxShots - shotsBefore + 1;
    }
}
