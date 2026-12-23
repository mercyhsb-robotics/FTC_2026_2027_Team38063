package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;

import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.HeadingMode;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * AUTO park guard (pure, no state): can the robot still reach PARK before the clock stops? If not, the runner cuts the steps that may be
 * cut and drives on to PARK. Cut: volleys that do not tip the HIVE, tipping volleys the robot cannot load any more, pick-ups, tip waits,
 * and the DRIVE legs that only lead to those (only where a straight move past them is clear). Never cut: a wait until a clock time,
 * which keeps a partner safe. Times come from the plan ({@link TimingModel}).
 */
public final class ParkGuard {
    private ParkGuard() {
    }

    /** Is a move from {@code from} to {@code to} clear of the walls, the HIVE and the FLOWERs? */
    public interface Clearance {
        /** The straight move (it may turn on the spot first). */
        boolean clear(Pose2 from, Pose2 to);

        /** A straight DRIVE leg: LINEAR turns evenly as it drives, CONSTANT may turn on the spot first. */
        default boolean legClear(Pose2 from, Pose2 to, boolean constant) {
            return clear(from, to);
        }
    }

    /** True if step {@code s} is not run on this branch anyway: skipped in the plan, full plan only, or it needs a tip never seen. */
    public static boolean leftOut(RouteAnalysis.StepInfo s, boolean lateBranch, boolean tipFailed, AutoRoute route) {
        return s.skipped || (lateBranch && route.fullPlanOnly(s.index)) || (tipFailed && (s.tipDependent || route.skippedOnGiveUp(s.index)));
    }

    /** True if step {@code s} is a volley the plan says tips the HIVE (not the bonus volley for "no tip seen"). */
    public static boolean tipping(RouteAnalysis.StepInfo s, AutoRoute route) {
        return s.step.kind() == StepKind.SHOOT && s.tipped && s.tipNeeded > 0 && !route.giveUpOnly(s.index);
    }

    /** True if a late robot may always cut step {@code s}. A tipping volley is cut only if the robot cannot load it ({@link Tail}). */
    public static boolean cuttable(RouteAnalysis.StepInfo s, AutoRoute route) {
        switch (s.step.kind()) {
            case SHOOT:
                return !tipping(s, route);
            case INTAKE:
            case WAIT_FOR_TIP:
                return true;
            default:
                return false;                                // START, DRIVE, WAIT, PARK
        }
    }

    /** True if step {@code s} is a DRIVE leg with a CONSTANT heading. */
    static boolean constantHeading(RouteAnalysis.StepInfo s) {
        return s.step instanceof Step.Drive && ((Step.Drive) s.step).mode() == HeadingMode.CONSTANT;
    }

    /** True for a wait until a route clock time. */
    static boolean holdsUntil(RouteAnalysis.StepInfo s) {
        return s.step instanceof Step.Wait && ((Step.Wait) s.step).isUntil();
    }

    /**
     * True if kept step {@code s} may drive from {@code from} instead of its planned start: a straight DRIVE leg with a CONSTANT heading,
     * or LINEAR and turning the short way from there.
     */
    public static boolean legFromHere(Pose2 from, RouteAnalysis.StepInfo s) {
        if (!(s.step instanceof Step.Drive) || !((Step.Drive) s.step).via().isEmpty()) {
            return false;
        }
        HeadingMode mode = ((Step.Drive) s.step).mode();
        if (mode != HeadingMode.LINEAR) {
            return mode == HeadingMode.CONSTANT;
        }
        double turn = Angles.error(from.heading, s.to.heading);
        double planned = s.path != null ? s.path.linearTurnRadians() : Double.NaN;
        return Double.isNaN(planned) || (Math.abs(turn - planned) <= Math.abs(turn + 2.0 * Math.PI - planned)
                && Math.abs(turn - planned) <= Math.abs(turn - 2.0 * Math.PI - planned));
    }

    /**
     * Seconds (s) left of a kept step that runs now: its planned time minus {@code elapsedSec}, but at least the straight move from
     * {@code pose} to its end.
     */
    public static double runningKeptSec(RouteAnalysis.StepInfo s, Pose2 pose, double elapsedSec, TimingModel timing, boolean pollenHeld) {
        return Math.max(s.durationSec - Math.max(0.0, elapsedSec), timing.moveSeconds(pose, s.to, pollenHeld));
    }

    /**
     * Seconds (s) to reach PARK while step {@code s} runs. {@code next}: the kept steps after it. A kept step ({@code keptRunning})
     * finishes first; a cut one backs out first ({@code backOutSec} > 0 s), runs on (a DRIVE leg), or ends now.
     */
    public static double needSecNow(Tail next, RouteAnalysis.StepInfo s, boolean keptRunning, Pose2 pose, double elapsedSec, double nowSec,
                                    double backOutSec, Clearance clear) {
        if (keptRunning) {
            if (holdsUntil(s)) {
                double t = Math.max(nowSec, ((Step.Wait) s.step).untilSec());
                return t - nowSec + next.afterSec(s.index, t);
            }
            double rest = runningKeptSec(s, pose, elapsedSec, next.timing, next.pollenHeld) * next.factor;
            return rest + next.afterSec(s.index, nowSec + rest);
        }
        if (backOutSec > 0.0) {
            double back = backOutSec * next.factor;
            return back + next.afterSec(s.index, nowSec + back);
        }
        if (s.step.kind() == StepKind.DRIVE) {
            return next.cutLegSec(s, pose, elapsedSec, nowSec);
        }
        return next.fromPose(s.index + 1, pose, nowSec, clear);
    }

    /** True if the robot must leave for PARK now (all s). Exactly on the clock still fits. */
    public static boolean due(double nowSec, double needSec, double clockStopSec, double marginSec) {
        return nowSec + needSec + marginSec > clockStopSec;
    }

    /** Saved straight-move times and clear checks between plan poses (they never change), so the guard stays quick every loop. */
    public static final class Memo {
        private final Map<Object, Double> moves = new HashMap<Object, Double>();
        private final Map<Object, Boolean> clear = new HashMap<Object, Boolean>();
        private final Map<Object, Boolean> legClear = new HashMap<Object, Boolean>();

        private static Object key(Pose2 a, Pose2 b, boolean flag) {
            return Arrays.<Object>asList(a.x, a.y, a.heading, b.x, b.y, b.heading, flag);
        }
    }

    /**
     * What a late robot runs from step {@code from} on, for one state of the run: which steps it keeps, and the time to PARK from each
     * step's planned end, worked out once. A time to PARK is "finish at max(t + addSec, bySec)": {@code addSec} (s) of driving and
     * steps, {@code bySec} (route s) the soonest finish a clock hold allows.
     */
    public static final class Tail {
        final RouteAnalysis plan;
        final TimingModel timing;
        final int from;
        final int held;
        final Side upSide;
        final int upNeeded;
        final boolean lateBranch;
        final boolean tipFailed;
        final boolean pollenHeld;
        final double factor;
        private final int n;
        // per step: its info (from the no-tip plan after a cut tip wait), left out, kept, the next kept step
        private final RouteAnalysis.StepInfo[] info;
        private final boolean[] out;
        private final boolean[] kept;
        final int[] nextKept;
        private final int last;
        private final double[] addSec;
        private final double[] bySec;
        private final Memo memo;

        private Tail(RouteAnalysis plan, int from, int held, Side upSide, int upNeeded, boolean lateBranch, boolean tipFailed, RouteAnalysis giveUp,
                     boolean giveUpLate, Memo memo, double factor) {
            this.plan = plan;
            this.timing = plan.timing();
            this.from = Math.max(1, from);
            this.held = held;
            this.upSide = upSide;
            this.upNeeded = upNeeded;
            this.lateBranch = lateBranch;
            this.tipFailed = tipFailed;
            this.pollenHeld = held > 0;
            this.factor = factor;
            this.n = plan.steps().size();
            this.info = new RouteAnalysis.StepInfo[n];
            this.out = new boolean[n];
            this.kept = new boolean[n];
            this.nextKept = new int[n + 1];
            this.addSec = new double[n];
            this.bySec = new double[n];
            this.memo = memo;
            this.last = keptSteps(giveUp, giveUpLate);
        }

        /**
         * The tail from step {@code from}, holding {@code held} POLLEN there.
         *
         * @param upSide     the UP cell by our count, and {@code upNeeded} the POLLEN it still needs to tip (null, -1 = the plan's numbers)
         * @param giveUp     the plan the run follows once a tip wait gives up (null = none); {@code giveUpLate}: it also takes the late branch
         * @param factor     driving and steps take this many times the planned time (a clock hold does not)
         */
        public static Tail of(RouteAnalysis plan, int from, int held, Side upSide, int upNeeded, boolean lateBranch, boolean tipFailed,
                              RouteAnalysis giveUp, boolean giveUpLate, Clearance clear, Memo memo, double factor) {
            Tail t = new Tail(plan, from, held, upSide, upNeeded, lateBranch, tipFailed, giveUp, giveUpLate, memo, factor);
            t.times(clear);
            return t;
        }

        /** True if this tail is for that state of the run. */
        public boolean isFor(RouteAnalysis plan, int from, int held, Side upSide, int upNeeded, boolean lateBranch, boolean tipFailed) {
            return this.plan == plan && this.from == Math.max(1, from) && this.held == held && this.upSide == upSide && this.upNeeded == upNeeded
                    && this.lateBranch == lateBranch && this.tipFailed == tipFailed;
        }

        /**
         * Marks the kept steps; returns the last step that is run and cut (-1 if none). A tipping volley is cut if the robot gets there
         * with fewer POLLEN than its tip needs. A tip wait is cut, so the steps after it follow the no-tip rules.
         */
        private int keptSteps(RouteAnalysis giveUp, boolean giveUpLate) {
            boolean[] cut = new boolean[n];
            RouteAnalysis p = plan;
            boolean lb = lateBranch;
            boolean tf = tipFailed;
            int h = held;
            Side cell = upSide;
            int cellNeeded = upNeeded;
            // POLLEN the plan puts into each cell (by Side) that a cut volley does not
            int[] missing = new int[Side.values().length];
            int lastCut = -1;
            for (int j = from - 1; j < n; j++) {
                RouteAnalysis.StepInfo s = p.step(j);
                info[j] = s;
                if (j < from) {
                    continue;              // only its end pose is used
                }
                out[j] = ParkGuard.leftOut(s, lb, tf, p.route());
                if (out[j]) {
                    continue;
                }
                if (tipping(s, p.route())) {
                    boolean counted = s.targetSide == cell && cellNeeded >= 0;
                    int need = counted ? Math.max(1, cellNeeded) : s.tipNeeded + missing[s.targetSide.ordinal()];
                    cut[j] = h < need;
                    if (!cut[j]) {
                        h -= need;               // it fires them and tips: the other cell comes up, empty (the plan's numbers)
                        cell = s.targetSide.opposite();
                        cellNeeded = -1;
                        missing[cell.ordinal()] = 0;
                    }
                } else {
                    cut[j] = cuttable(s, p.route());
                }
                if (cut[j] && s.step.kind() == StepKind.SHOOT && s.targetSide != null && !(s.targetSide == cell && cellNeeded >= 0)) {
                    missing[s.targetSide.ordinal()] += Math.max(0, s.pollenBefore - s.pollenAfter);    // the plan's shots, not fired
                }
                if (s.step.kind() == StepKind.WAIT_FOR_TIP) {
                    // it gives up: the same as TipWaitRunner and RouteExecutor.markTipFailed
                    lb |= !Double.isNaN(p.lateAfterSec(s));
                    if (!tf && giveUp != null) {
                        p = giveUp;
                        lb |= giveUpLate;
                    }
                    tf = true;
                }
                lastCut = cut[j] ? j : lastCut;
            }
            for (int j = from; j < n; j++) {
                StepKind k = info[j].step.kind();
                kept[j] = !out[j] && !cut[j] && k != StepKind.START && (k != StepKind.DRIVE || j > lastCut);
            }
            nextKept[n] = n;
            for (int j = n - 1; j >= 0; j--) {
                nextKept[j] = j + 1 < n && kept[j + 1] ? j + 1 : nextKept[j + 1];
            }
            return lastCut;
        }

        /** The time to PARK after each step from {@code from - 1} on, from its planned end (last step first). */
        private void times(Clearance clear) {
            double[] seg = new double[2];
            for (int j = n - 1; j >= from - 1; j--) {
                chain(j + 1, info[j].to, clear, true, seg);
                addSec[j] = seg[0];
                bySec[j] = seg[1];
            }
        }

        /** True if step {@code j} is not run on its branch anyway ({@link #leftOut}; false before {@code from}). */
        boolean leftOut(int j) {
            return j >= from && j < n && out[j];
        }

        /** True if a late robot still runs step {@code j} (false before {@code from}). */
        public boolean kept(int j) {
            return j >= from && j < n && kept[j];
        }

        /** The last step that is run and may be cut (-1 if none): DRIVE legs after it lead to PARK. */
        public int lastCuttable() {
            return last;
        }

        /** Seconds (s) to PARK from the planned end of step {@code j}, reached at route time {@code atSec} (s). */
        public double afterSec(int j, double atSec) {
            return Math.max(atSec + addSec[j], bySec[j]) - atSec;
        }

        /** Seconds (s) to PARK from {@code at} at route time {@code atSec} (s), the robot starting at step {@code m}. */
        double fromPose(int m, Pose2 at, double atSec, Clearance clear) {
            double[] seg = new double[2];
            chain(m, at, clear, false, seg);
            return Math.max(atSec + seg[0], seg[1]) - atSec;
        }

        /**
         * Seconds (s) to PARK while the cut DRIVE leg {@code s} runs, counting that it runs to its end: a straight move that is clear now
         * may not be clear a little further on.
         */
        double cutLegSec(RouteAnalysis.StepInfo s, Pose2 at, double elapsedSec, double atSec) {
            double rest = runningKeptSec(s, at, elapsedSec, timing, pollenHeld) * factor;
            return rest + afterSec(s.index, atSec + rest);
        }

        /**
         * What a cut leg does instead, from {@code here} (into {@code seg}): kept step {@code k} drives from here, or a straight move to
         * where step {@code k} starts. False if there is no such step or neither is clear.
         */
        private boolean shortcut(int k, Pose2 here, Clearance clear, boolean planned, double[] seg) {
            if (k >= n) {
                return false;
            }
            RouteAnalysis.StepInfo s = info[k];
            if (legFromHere(here, s) && isLegClear(here, s.to, constantHeading(s), clear, planned)) {
                plus(Math.max(s.durationSec, move(here, s.to, planned)), k, seg);
                return true;
            }
            if (isClear(here, s.from, clear, planned)) {
                viaShortcut(k, move(here, s.from, planned), seg);
                return true;
            }
            return false;
        }

        /**
         * The time to PARK (into {@code seg}: addSec, bySec) with the robot at {@code here}, starting at step {@code m}.
         * {@code planned}: {@code here} is a plan pose, so the checks are saved in the memo.
         */
        private void chain(int m, Pose2 here, Clearance clear, boolean planned, double[] seg) {
            for (int j = Math.max(from, m); j < n; j++) {
                if (out[j]) {
                    continue;
                }
                RouteAnalysis.StepInfo s = info[j];
                if (kept[j]) {
                    if (s.step.kind() == StepKind.DRIVE) {
                        // a kept leg starts where the robot is: its planned time, or the straight move to its end if longer
                        plus(Math.max(s.durationSec, move(here, s.to, planned)), j, seg);
                    } else if (holdsUntil(s)) {
                        hold(move(here, s.from, planned), j, seg);
                    } else {
                        plus(move(here, s.from, planned) + s.durationSec, j, seg);
                    }
                    return;
                }
                if (s.step.kind() != StepKind.DRIVE) {
                    continue;                // a cut step ends at once where the robot is
                }
                if (!shortcut(nextKept[j], here, clear, planned, seg)) {
                    plus(Math.max(s.durationSec, move(here, s.to, planned)), j, seg);       // not clear: the leg runs
                }
                return;
            }
            seg[0] = 0.0;
            seg[1] = Double.NEGATIVE_INFINITY;
        }

        /** The straight move to where kept step {@code k} starts, then step {@code k} and the time after it. */
        private void viaShortcut(int k, double moveSec, double[] seg) {
            RouteAnalysis.StepInfo s = info[k];
            if (holdsUntil(s)) {
                hold(moveSec, k, seg);
            } else {
                plus(moveSec + s.durationSec, k, seg);
            }
        }

        /** {@code sec} (s, times the factor), then the time after step {@code j}. */
        private void plus(double sec, int j, double[] seg) {
            seg[0] = sec * factor + addSec[j];
            seg[1] = bySec[j];
        }

        /** {@code moveSec} (s, times the factor), then the clock hold of step {@code j} (not scaled), then the time after it. */
        private void hold(double moveSec, int j, double[] seg) {
            double until = ((Step.Wait) info[j].step).untilSec();
            seg[0] = moveSec * factor + addSec[j];
            seg[1] = Math.max(until + addSec[j], bySec[j]);
        }

        private double move(final Pose2 a, final Pose2 b, boolean planned) {
            return planned ? memo.moves.computeIfAbsent(Memo.key(a, b, pollenHeld), k -> timing.moveSeconds(a, b, pollenHeld))
                    : timing.moveSeconds(a, b, pollenHeld);
        }

        private boolean isClear(Pose2 a, Pose2 b, Clearance clear, boolean planned) {
            return planned ? memo.clear.computeIfAbsent(Memo.key(a, b, false), k -> clear.clear(a, b)) : clear.clear(a, b);
        }

        private boolean isLegClear(Pose2 a, Pose2 b, boolean constant, Clearance clear, boolean planned) {
            return planned ? memo.legClear.computeIfAbsent(Memo.key(a, b, constant), k -> clear.legClear(a, b, constant))
                    : clear.legClear(a, b, constant);
        }
    }
}
