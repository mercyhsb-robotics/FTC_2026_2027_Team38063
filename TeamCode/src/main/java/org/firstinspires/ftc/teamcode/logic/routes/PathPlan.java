package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;

/**
 * Extra plan of one DRIVE leg, like FRC PathPlanner: rotation targets, point-towards zones, speed zones and event markers.
 * The start state is where the step before ended; the end state is the DRIVE's target pose, reached at a stop.
 * A place on the leg is a share of its length: 0 = start, 1 = end. Immutable.
 */
public final class PathPlan {

    /** No extras: the leg turns by its heading mode, drives at its speed and stops at its end. */
    public static final PathPlan NONE = new PathPlan(new ArrayList<RotationTarget>(), new ArrayList<PointTowardsZone>(),
            new ArrayList<SpeedZone>(), new ArrayList<EventMarker>());

    /** The robot faces {@code headingRad} (field angle, rad) when it is {@code at} along the leg; it turns evenly between targets. */
    public static final class RotationTarget {
        public final double at;
        public final double headingRad;

        public RotationTarget(double at, double headingRad) {
            this.at = share(at, "rotation target");
            this.headingRad = headingRad;
        }
    }

    /** From {@code from} to {@code to} along the leg the robot keeps facing {@code point} (its BACK, the shooter, if {@code withBack}). */
    public static final class PointTowardsZone {
        public final double from;
        public final double to;
        public final Point2 point;
        public final boolean withBack;

        public PointTowardsZone(double from, double to, Point2 point, boolean withBack) {
            this.from = share(from, "point-towards zone");
            this.to = share(to, "point-towards zone");
            if (!(to > from) || point == null) {
                throw new IllegalArgumentException("a point-towards zone needs from < to and a point");
            }
            this.point = point;
            this.withBack = withBack;
        }
    }

    /** From {@code from} to {@code to} along the leg the robot drives at most {@code speedFraction} (0, 1] of full speed. */
    public static final class SpeedZone {
        public final double from;
        public final double to;
        public final double speedFraction;

        public SpeedZone(double from, double to, double speedFraction) {
            this.from = share(from, "speed zone");
            this.to = share(to, "speed zone");
            if (!(to > from) || !(speedFraction > 0.0 && speedFraction <= 1.0)) {
                throw new IllegalArgumentException("a speed zone needs from < to and a speed fraction in (0, 1]");
            }
            this.speedFraction = speedFraction;
        }
    }

    /** Things the runner does on the way, at a place on the leg. */
    public enum Event {
        /** Start the flywheel (it is at speed sooner for the next volley). */
        SPIN_UP,
        /** Start the intake (it already turns when the robot reaches the POLLEN). */
        INTAKE_ON,
        /** Stop the intake. */
        INTAKE_OFF
    }

    /** {@code event} happens when the robot is {@code at} along the leg. */
    public static final class EventMarker {
        public final double at;
        public final Event event;

        public EventMarker(double at, Event event) {
            this.at = share(at, "event marker");
            if (event == null) {
                throw new IllegalArgumentException("an event marker needs an event");
            }
            this.event = event;
        }
    }

    private final List<RotationTarget> rotationTargets;
    private final List<PointTowardsZone> pointTowardsZones;
    private final List<SpeedZone> speedZones;
    private final List<EventMarker> eventMarkers;

    private PathPlan(List<RotationTarget> rotationTargets, List<PointTowardsZone> pointTowardsZones, List<SpeedZone> speedZones,
                     List<EventMarker> eventMarkers) {
        List<RotationTarget> r = new ArrayList<RotationTarget>(rotationTargets);
        Collections.sort(r, new Comparator<RotationTarget>() {
            @Override
            public int compare(RotationTarget a, RotationTarget b) {
                return Double.compare(a.at, b.at);
            }
        });
        for (int i = 1; i < r.size(); i++) {
            if (r.get(i).at - r.get(i - 1).at < 1e-6) {
                throw new IllegalArgumentException("two rotation targets at the same place (" + r.get(i).at + ")");
            }
        }
        List<PointTowardsZone> p = new ArrayList<PointTowardsZone>(pointTowardsZones);
        Collections.sort(p, new Comparator<PointTowardsZone>() {
            @Override
            public int compare(PointTowardsZone a, PointTowardsZone b) {
                return Double.compare(a.from, b.from);
            }
        });
        for (int i = 1; i < p.size(); i++) {
            if (p.get(i).from < p.get(i - 1).to - 1e-9) {
                throw new IllegalArgumentException("two point-towards zones overlap");
            }
        }
        for (RotationTarget t : r) {
            for (PointTowardsZone z : p) {
                if (t.at > z.from + 1e-9 && t.at < z.to - 1e-9) {
                    throw new IllegalArgumentException("a rotation target (" + t.at + ") inside a point-towards zone");
                }
            }
        }
        List<EventMarker> e = new ArrayList<EventMarker>(eventMarkers);
        Collections.sort(e, new Comparator<EventMarker>() {
            @Override
            public int compare(EventMarker a, EventMarker b) {
                return Double.compare(a.at, b.at);
            }
        });
        this.rotationTargets = Collections.unmodifiableList(r);
        this.pointTowardsZones = Collections.unmodifiableList(p);
        this.speedZones = Collections.unmodifiableList(new ArrayList<SpeedZone>(speedZones));
        this.eventMarkers = Collections.unmodifiableList(e);
    }

    private static double share(double at, String what) {
        if (!(at >= 0.0 && at <= 1.0)) {
            throw new IllegalArgumentException("a " + what + " must be between 0 (leg start) and 1 (leg end), got " + at);
        }
        return at;
    }

    /** Rotation targets, in order along the leg. */
    public List<RotationTarget> rotationTargets() {
        return rotationTargets;
    }

    /** Point-towards zones, in order along the leg, never overlapping. */
    public List<PointTowardsZone> pointTowardsZones() {
        return pointTowardsZones;
    }

    public List<SpeedZone> speedZones() {
        return speedZones;
    }

    /** Event markers, in order along the leg. */
    public List<EventMarker> eventMarkers() {
        return eventMarkers;
    }

    /** True if the plan changes the heading (rotation targets or point-towards zones). */
    public boolean steersHeading() {
        return !rotationTargets.isEmpty() || !pointTowardsZones.isEmpty();
    }

    /** The point-towards zone at {@code at} (0..1), or null. */
    public PointTowardsZone zoneAt(double at) {
        for (PointTowardsZone z : pointTowardsZones) {
            if (at >= z.from - 1e-9 && at <= z.to + 1e-9) {
                return z;
            }
        }
        return null;
    }

    /** The lowest speed fraction of the speed zones at {@code at} (0..1); 1 if none covers it. */
    public double speedCapAt(double at) {
        double cap = 1.0;
        for (SpeedZone z : speedZones) {
            if (at >= z.from - 1e-9 && at <= z.to + 1e-9) {
                cap = Math.min(cap, z.speedFraction);
            }
        }
        return cap;
    }

    public PathPlan withRotationTarget(double at, double headingDeg) {
        List<RotationTarget> r = new ArrayList<RotationTarget>(rotationTargets);
        r.add(new RotationTarget(at, Math.toRadians(headingDeg)));
        return new PathPlan(r, pointTowardsZones, speedZones, eventMarkers);
    }

    public PathPlan withPointTowards(double from, double to, Point2 point, boolean withBack) {
        List<PointTowardsZone> p = new ArrayList<PointTowardsZone>(pointTowardsZones);
        p.add(new PointTowardsZone(from, to, point, withBack));
        return new PathPlan(rotationTargets, p, speedZones, eventMarkers);
    }

    public PathPlan withSpeedZone(double from, double to, double speedFraction) {
        List<SpeedZone> z = new ArrayList<SpeedZone>(speedZones);
        z.add(new SpeedZone(from, to, speedFraction));
        return new PathPlan(rotationTargets, pointTowardsZones, z, eventMarkers);
    }

    public PathPlan withEvent(double at, Event event) {
        List<EventMarker> e = new ArrayList<EventMarker>(eventMarkers);
        e.add(new EventMarker(at, event));
        return new PathPlan(rotationTargets, pointTowardsZones, speedZones, e);
    }

    /**
     * The same plan for the other alliance (the field turned half way round): headings turn by 180 deg, points move to the
     * opposite side; places along the leg stay.
     */
    public PathPlan halfTurn(double fieldSize) {
        List<RotationTarget> r = new ArrayList<RotationTarget>();
        for (RotationTarget t : rotationTargets) {
            r.add(new RotationTarget(t.at, t.headingRad + Math.PI));
        }
        List<PointTowardsZone> p = new ArrayList<PointTowardsZone>();
        for (PointTowardsZone z : pointTowardsZones) {
            p.add(new PointTowardsZone(z.from, z.to, z.point.fromRed(Alliance.BLUE, fieldSize), z.withBack));
        }
        return new PathPlan(r, p, speedZones, eventMarkers);
    }

    /** A short text for the step list, like "[turn to 90 deg at 40%, slow 50% 20-60%, SPIN_UP at 70%]". */
    public String describe() {
        List<String> parts = new ArrayList<String>();
        for (RotationTarget t : rotationTargets) {
            parts.add(String.format(java.util.Locale.ROOT, "turn to %.0f deg at %.0f%%", Math.toDegrees(t.headingRad), t.at * 100.0));
        }
        for (PointTowardsZone z : pointTowardsZones) {
            parts.add(String.format(java.util.Locale.ROOT, "%s faces (%.0f, %.0f) %.0f-%.0f%%", z.withBack ? "back" : "front",
                    z.point.x, z.point.y, z.from * 100.0, z.to * 100.0));
        }
        for (SpeedZone z : speedZones) {
            parts.add(String.format(java.util.Locale.ROOT, "slow %.0f%% %.0f-%.0f%%", z.speedFraction * 100.0, z.from * 100.0, z.to * 100.0));
        }
        for (EventMarker e : eventMarkers) {
            parts.add(String.format(java.util.Locale.ROOT, "%s at %.0f%%", e.event.name(), e.at * 100.0));
        }
        StringBuilder b = new StringBuilder();
        for (String part : parts) {
            b.append(b.length() == 0 ? "[" : ", ").append(part);
        }
        return parts.isEmpty() ? "" : b.append(']').toString();
    }

    /** True if there is nothing in the plan. */
    public boolean isEmpty() {
        return rotationTargets.isEmpty() && pointTowardsZones.isEmpty() && speedZones.isEmpty() && eventMarkers.isEmpty();
    }
}
