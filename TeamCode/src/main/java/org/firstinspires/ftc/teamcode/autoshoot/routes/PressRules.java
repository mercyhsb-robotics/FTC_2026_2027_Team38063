package org.firstinspires.ftc.teamcode.autoshoot.routes;

import org.firstinspires.ftc.teamcode.autoshoot.core.Footprint;
import org.firstinspires.ftc.teamcode.autoshoot.core.IntakeWheel;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.core.Rect;

/**
 * FLOWER pick-up rules as "depths" for {@link Sweep} (in: above 0 = rule broken, below 0 = clear by that much, see {@link Sweep.Depth}).
 * Shared by {@link FlowerWiggle} and {@link RouteValidator}. {@code margin} (in) makes a rule stricter; the validator passes 0.
 */
final class PressRules {
    /** Rounding guard in inches, not a tuning value. */
    static final double EPS = 1e-9;

    private PressRules() {
    }

    /** The chassis (without the {@code reach} in where only the wheels stick out) must stay off {@code keepOut}. */
    static Sweep.Depth chassisOffPlate(final Rect keepOut, final double reach, final double margin) {
        return new Sweep.Depth() {
            @Override
            public double at(Pose2 p) {
                return -Footprint.chassis(p, reach).signedGap(keepOut) - EPS + margin;
            }
        };
    }

    /** The pressing {@code wheel} may enter the plate but must stay out of {@code zone} (nearer the wall than the POLLEN center line). */
    static Sweep.Depth wheelShortOfStopLine(final IntakeWheel wheel, final Rect zone, final double margin) {
        return wheelOffPlate(wheel, zone, margin);
    }

    /** The {@code wheel} must stay out of {@code keepOut}. */
    static Sweep.Depth wheelOffPlate(final IntakeWheel wheel, final Rect keepOut, final double margin) {
        return new Sweep.Depth() {
            @Override
            public double at(Pose2 p) {
                return -Footprint.wheelDiscGap(p, wheel, keepOut) - EPS + margin;
            }
        };
    }

    /** The whole footprint must stay inside {@code field}, within {@code tolerance} in. */
    static Sweep.Depth insideField(final Rect field, final double tolerance, final double margin) {
        return new Sweep.Depth() {
            @Override
            public double at(Pose2 p) {
                return Footprint.of(p).signedOvershoot(field) - tolerance - EPS + margin;
            }
        };
    }
}
