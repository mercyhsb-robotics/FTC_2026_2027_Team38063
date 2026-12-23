package org.firstinspires.ftc.teamcode.opmodes.teleop;

import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.HiveFill;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;

/** What the UP cell of our HIVE holds: from AUTO's hand-off, then our own RT shots (not the partner's or the hand shots). */
final class HiveFillTracker {
    private final HiveTracker tracker;
    private HiveFill fill;
    // The tracker's change count and confirmed flag last loop.
    private int changes;
    private boolean wasConfirmed;
    // This RT press: shots so far, shots fired before a tip was seen (they went into the old cell), and the cell aimed at.
    private int shots;
    private int shotsBeforeTip;
    private Side target;

    /** @param auto the autonomous' hand-off, or null (the fill is unknown until the camera sees a tip) */
    HiveFillTracker(HiveTracker tracker, PoseStore.Snapshot auto) {
        this.tracker = tracker;
        fill = auto != null && auto.hasHiveFill()
                ? HiveFill.of(auto.hiveUpSide, auto.hiveNectar, auto.hivePollenOurs) : HiveFill.unknown(tracker.upSide());
        changes = tracker.changeCount();
        wasConfirmed = tracker.confirmed();
    }

    HiveFill fill() {
        return fill;
    }

    /** Call once per loop with auto-score's output; {@code prev} = its state last loop. */
    void update(AutoShootController.Outputs out, AutoShootController.State prev) {
        boolean tipSeen = tracker.changeCount() != changes;
        if (tipSeen) {
            changes = tracker.changeCount();
            if (wasConfirmed) {
                fill.flipped(tracker.upSide());
            } else {
                fill = HiveFill.unknown(tracker.upSide());   // the belief before was only a guess
            }
        }
        wasConfirmed = tracker.confirmed();
        if (out.state != AutoShootController.State.IDLE) {
            int[] press = pressShots(tipSeen, out.state, prev, out.shotsFired, shots, shotsBeforeTip);
            shots = press[0];
            shotsBeforeTip = press[1];
            target = out.targetSide;
        } else if (prev != AutoShootController.State.IDLE) {
            fill.fired(target, shots - shotsBeforeTip);        // the press just ended
            shots = 0;
            shotsBeforeTip = 0;
            target = null;
        }
    }

    /**
     * One RT press's {shots so far, shots before the last tip seen}. {@code shotsFired} = the controller's count for this press;
     * {@code shots} and {@code beforeTip} = last loop's numbers. A new press starts from 0.
     */
    static int[] pressShots(boolean tipSeen, AutoShootController.State state, AutoShootController.State prev, int shotsFired,
                            int shots, int beforeTip) {
        if (state == AutoShootController.State.IDLE) {
            return new int[]{shots, beforeTip};
        }
        if (prev == AutoShootController.State.IDLE) {
            beforeTip = 0;
        }
        if (tipSeen) {
            beforeTip = shotsFired;                 // this loop's shot too: aimed before the tip was seen
        }
        return new int[]{shotsFired, beforeTip};
    }
}
