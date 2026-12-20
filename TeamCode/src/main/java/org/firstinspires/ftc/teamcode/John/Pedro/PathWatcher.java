package org.firstinspires.ftc.teamcode.John.Pedro;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayDeque;
import java.util.Locale;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * Watches the follower while it drives a path, for another robot (or a wall) in the way. John has no
 * distance sensors, so it goes by what the odometry says:
 *  - BLOCKED: moved less than BLOCKED_MOVE_IN and turned less than BLOCKED_TURN_DEG over the last
 *    BLOCKED_MS while more than MIN_REMAINING_IN of the path is left (Pedro's remainingDistance:
 *    of the current leg, so not near a leg's end): something stops it. By the pose, not the speed:
 *    the Pinpoint speed comes in ~0.7 in/s steps and jitters between -2.1 and +2.1 in/s while John
 *    pushes against a robot, which kept restarting a speed timer (Interleague Q3 Auto: pushed a parked
 *    robot from 20.8 s, BLOCKED only at 24.2 s; the pose rule trips at 21.2 s, and in 15 Autos it
 *    trips nowhere the robot was not really stuck);
 *  - PUSHED: more than PUSHED_IN to the side of the path for PUSHED_MS: something shoves it aside.
 *    Only the distance across the path counts (along Pedro's normal at the closest point): at full
 *    speed John runs a few inches past the end of a leg before Pedro moves on to the next one, and
 *    the plain distance to that end point tripped PUSHED in every v2 Auto (r1063, r1070, r1072, r1076:
 *    9-12" at 70 in/s, about 1.6" from the next leg), stopping him dead from full speed.
 * Not in the first START_GRACE_MS of a path (it is still speeding up).
 *
 * follow(): drives a path and, when it trips, stops pushing (zero power, braking), waits
 * RETRY_WAIT_MS (the other robot may just be passing), plans the path again from where the robot
 * is and retries, up to RETRIES times; then gives up, with the robot stopped (gaveUp() is true
 * until the next follow()). The caller decides what to do then.
 *
 * Every trip, retry and give-up goes to the log callback.
 */
@Config("JohnPathWatcher")
public class PathWatcher {

    public static boolean ENABLED = true;
    /** Below this speed near a path's end the robot counts as stalled there ("as far as it goes"). */
    public static double BLOCKED_SPEED_IPS = 2.0;
    public static double BLOCKED_MOVE_IN = 0.5;
    public static double BLOCKED_TURN_DEG = 7.5;
    public static double BLOCKED_MS = 500;
    public static double MIN_REMAINING_IN = 3.0;
    public static double PUSHED_IN = 5.0;
    public static double PUSHED_MS = 200;
    /**
     * Above this speed the PUSHED limit is PUSHED_FAST_IN: at 70 in/s John drifts ~5" across a path
     * corner while turning onto the next leg (Auto r1085: 5.2" with the cross-track measure, stopped
     * dead from full speed); another robot does not shove him aside at that speed.
     */
    public static double PUSHED_FAST_IPS = 40.0;
    public static double PUSHED_FAST_IN = 12.0;
    public static double START_GRACE_MS = 400;
    public static int RETRIES = 2;
    /** A follow() that has not reached its end after this long gives up (it must never hang). */
    public static double FOLLOW_TIMEOUT_MS = 8000;
    /**
     * Stalled within this of the end (a follow or a creep) counts as arrived, "as far as it goes":
     * the blocked check does not look at the last MIN_REMAINING_IN, and r0186 sat 0.8" short of the
     * park approach (a ball against the wall) until the autonomous ended.
     */
    public static double ARRIVE_WITHIN_IN = 4.0;
    public static double RETRY_WAIT_MS = 1000;

    public enum Trip { NONE, BLOCKED, PUSHED }

    private final Follower follower;
    private final Consumer<String> log;
    private final ElapsedTime timer = new ElapsedTime();
    /** Poses since the start grace ended: {ms, x, y, heading rad}, oldest first, BLOCKED_MS back at most. */
    private final ArrayDeque<double[]> recent = new ArrayDeque<>();
    private double offSinceMs = -1;
    private String reason = "";
    private int trips;
    private Pose lastTripPose;
    private boolean gaveUp;
    /** The last check()'s {inches moved, degrees turned} over BLOCKED_MS, or null if not known yet. */
    private double[] lastMoved;

    public PathWatcher(Follower follower, Consumer<String> log) {
        this.follower = follower;
        this.log = log;
    }

    /** Starts watching a new path. */
    public void start() {
        timer.reset();
        recent.clear();
        offSinceMs = -1;
        lastMoved = null;
    }

    /**
     * True when the last check() found the robot still (moved less than BLOCKED_MOVE_IN, turned less
     * than BLOCKED_TURN_DEG over BLOCKED_MS) however much of the path is left: also in the last
     * MIN_REMAINING_IN, which BLOCKED leaves out (a wall or a robot right at the end of the path).
     */
    public boolean stalled() {
        return lastMoved != null && lastMoved[0] < BLOCKED_MOVE_IN && lastMoved[1] < BLOCKED_TURN_DEG;
    }

    /**
     * Adds this loop's pose and returns how far the robot moved and turned since BLOCKED_MS ago, as
     * {inches, degrees}, or null if the samples do not reach back that far yet.
     */
    private double[] movedOverWindow(double now, Pose pose) {
        recent.addLast(new double[]{now, pose.x(), pose.y(), pose.heading()});
        // Keep the newest sample that is at least BLOCKED_MS old as the reference
        while (recent.size() > 1) {
            double[] first = recent.pollFirst();
            if (now - recent.peekFirst()[0] < BLOCKED_MS) {
                recent.addFirst(first);
                break;
            }
        }
        double[] ref = recent.peekFirst();
        if (now - ref[0] < BLOCKED_MS) {
            return null;
        }
        double dh = pose.heading() - ref[3];
        return new double[]{Math.hypot(pose.x() - ref[1], pose.y() - ref[2]),
                Math.abs(Math.toDegrees(Math.atan2(Math.sin(dh), Math.cos(dh))))};
    }

    /** Call every loop while a path is followed (after follower.update()). */
    public Trip check() {
        if (!ENABLED || !follower.following()) {
            return Trip.NONE;
        }
        double now = timer.milliseconds();
        if (now < START_GRACE_MS) {
            return Trip.NONE;
        }
        Pose pose = follower.pose();
        Velocity v = follower.velocity();
        double speed = Math.hypot(v.vx, v.vy);
        double remaining = follower.remainingDistance();

        double[] moved = movedOverWindow(now, pose);
        lastMoved = moved;
        if (moved != null && remaining > MIN_REMAINING_IN
                && moved[0] < BLOCKED_MOVE_IN && moved[1] < BLOCKED_TURN_DEG) {
            reason = String.format(Locale.US,
                    "BLOCKED at (%.1f, %.1f): moved %.2f in, turned %.1f deg in %.0f ms (%.1f in/s), %.1f in of the path left",
                    pose.x(), pose.y(), moved[0], moved[1], BLOCKED_MS, speed, remaining);
            return Trip.BLOCKED;
        }

        double off = crossTrack(pose);
        if (off <= (speed > PUSHED_FAST_IPS ? PUSHED_FAST_IN : PUSHED_IN)) {
            offSinceMs = -1;
        } else if (offSinceMs < 0) {
            offSinceMs = now;
        } else if (now - offSinceMs >= PUSHED_MS) {
            reason = String.format(Locale.US, "PUSHED at (%.1f, %.1f): %.1f in off the path", pose.x(), pose.y(), off);
            return Trip.PUSHED;
        }
        return Trip.NONE;
    }

    /** Distance from the path, across it (Pedro's normal at the closest point); 0 without a path. */
    private double crossTrack(Pose pose) {
        Pose closest = follower.closestPose();
        if (closest == null) {
            return 0.0;
        }
        double dx = pose.x() - closest.x(), dy = pose.y() - closest.y();
        com.pedropathing.math.Vector2D n = follower.closestNormal();
        if (n == null || Math.hypot(n.x(), n.y()) < 0.5) {
            return Math.hypot(dx, dy);
        }
        return Math.abs(dx * n.x() + dy * n.y()) / Math.hypot(n.x(), n.y());
    }

    /**
     * Follows the path {@code plan} gives (asked again from the current pose for each retry); ends
     * at the path's end, or stopped after RETRIES + 1 trips (gaveUp()).
     */
    public Command follow(String name, Supplier<Path> plan) {
        return follow(name, plan, RETRIES, null);
    }

    /**
     * The same, with {@code retries} instead of RETRIES (0: give up at the first trip, e.g. to try
     * another way at once), and on a trip, if {@code goodHere} (may be null) says where the robot
     * is will do, it stops and holds there instead (not given up).
     */
    public Command follow(String name, Supplier<Path> plan, int retries, BooleanSupplier goodHere) {
        return follow(name, plan, retries, goodHere, null);
    }

    /**
     * The same, and it ends early, holding where the robot is, as soon as {@code doneWhen} (may be
     * null) is true (e.g. a park drive that is already in the zone on its way).
     */
    public Command follow(String name, Supplier<Path> plan, int retries, BooleanSupplier goodHere,
                          BooleanSupplier doneWhen) {
        final int[] attempt = {0};
        final boolean[] waiting = {false};
        final boolean[] finished = {false};
        final ElapsedTime wait = new ElapsedTime();
        final ElapsedTime running = new ElapsedTime();
        final double[] stallNearEndMs = {-1.0};
        return new CommandBuilder()
                .setStart(() -> {
                    attempt[0] = 0;
                    waiting[0] = false;
                    finished[0] = false;
                    gaveUp = false;
                    stallNearEndMs[0] = -1.0;
                    follower.follow(plan.get());
                    running.reset();
                    start();
                })
                .setExecute(() -> {
                    if (finished[0]) {
                        return;
                    }
                    if (waiting[0]) {
                        if (wait.milliseconds() >= RETRY_WAIT_MS) {
                            waiting[0] = false;
                            log.accept(String.format(Locale.US, "%s: retry %d", name, attempt[0]));
                            follower.follow(plan.get());
                            start();
                        }
                        return;
                    }
                    if (follower.atParametricEnd()) {
                        finished[0] = true;
                        return;
                    }
                    if (doneWhen != null && doneWhen.getAsBoolean()) {
                        follower.hold(follower.pose());
                        finished[0] = true;
                        log.accept(String.format(Locale.US, "%s: done early at (%.1f, %.1f), %.1f in of the path left", name,
                                follower.pose().x(), follower.pose().y(), follower.remainingDistance()));
                        return;
                    }
                    // Stalled close to the end: as far as it goes (Pedro would never call it done)
                    Velocity vNow = follower.velocity();
                    double nowMs = timer.milliseconds();
                    if (nowMs >= START_GRACE_MS && follower.remainingDistance() <= ARRIVE_WITHIN_IN
                            && Math.hypot(vNow.vx, vNow.vy) < BLOCKED_SPEED_IPS) {
                        if (stallNearEndMs[0] < 0) {
                            stallNearEndMs[0] = nowMs;
                        } else if (nowMs - stallNearEndMs[0] >= BLOCKED_MS) {
                            follower.hold(follower.pose());
                            finished[0] = true;
                            log.accept(String.format(Locale.US, "%s: as far as it goes, %.1f in short of the end", name,
                                    follower.remainingDistance()));
                            return;
                        }
                    } else {
                        stallNearEndMs[0] = -1.0;
                    }
                    if (running.milliseconds() > FOLLOW_TIMEOUT_MS) {
                        follower.hold(follower.pose());
                        gaveUp = true;
                        finished[0] = true;
                        log.accept(String.format(Locale.US, "%s: timed out after %.1f s at (%.1f, %.1f)", name,
                                running.seconds(), follower.pose().x(), follower.pose().y()));
                        return;
                    }
                    if (check() != Trip.NONE) {
                        trips++;
                        lastTripPose = follower.pose();
                        follower.manual(DrivePowers.zero());   // stop pushing
                        if (goodHere != null && goodHere.getAsBoolean()) {
                            follower.hold(follower.pose());
                            finished[0] = true;
                            log.accept(name + ": " + reason + "; good enough here: stopping");
                        } else if (attempt[0] >= retries) {
                            gaveUp = true;
                            finished[0] = true;
                            log.accept(name + ": " + reason + "; gave up after " + (attempt[0] + 1) + " tries");
                        } else {
                            attempt[0]++;
                            waiting[0] = true;
                            wait.reset();
                            log.accept(name + ": " + reason + "; waiting " + (int) RETRY_WAIT_MS + " ms");
                        }
                    }
                })
                .setDone(() -> finished[0]);
    }

    // =========================================================================
    // Creep: slow straight drives without a Pedro path
    // =========================================================================

    /**
     * Creep (slow straight drives). A Pedro path with a speed cap (maxVelocityConstraint) is driven
     * by Pedro's coast feedforward alone, about 0.0102 power per in/s: at 12-15 in/s that is too
     * little to get John moving from a stop (r0109 / r0111: FOLLOW, 0.0 in/s, every time). Here the
     * speed is CREEP_*_IPS_PER_POWER feedforward plus the static friction push (JohnTuning KS) plus
     * CREEP_BREAKAWAY while nearly still, a pull back onto the line, and the end heading.
     */
    public static double CREEP_FORWARD_IPS_PER_POWER = 88.6;
    public static double CREEP_STRAFE_IPS_PER_POWER = 69.6;
    public static double CREEP_BREAKAWAY = 0.08;
    /** Pull back onto the line: in/s per inch off it. */
    public static double CREEP_CROSS_GAIN = 3.0;
    public static double CREEP_HEADING_P = 1.5;
    /** Done (and holding the end) this close to it. */
    public static double CREEP_END_IN = 0.75;
    /**
     * Speed feedback: in/s added to the command per in/s it is slower than asked (r0122: the
     * feedforward alone made 3 in/s of the 12 asked).
     */
    public static double CREEP_SPEED_GAIN = 1.0;   // 2.0 until 2026-12-04 (see CREEP_MIN_POWER)
    /**
     * Stalled within MIN_REMAINING_IN of the end counts as arrived ("as far as it goes", e.g. a ball
     * pinned against the wall: r0122 stopped 1.4" short and pushed there for 15 s).
     */
    public static boolean CREEP_STALL_NEAR_END_IS_ARRIVED = true;
    /** Give up a creep after (length / speed) x this + 2 s. */
    public static double CREEP_TIMEOUT_FACTOR = 3.0;
    /** Never push along the line with less than this (until the last MIN_REMAINING_IN). */
    public static double CREEP_MIN_POWER = 0.22;

    /**
     * Drives straight from wherever the robot is to {@code end} (field frame, asked again for each
     * retry) at about {@code speedIps}, then holds it. BLOCKED / PUSHED, retries and give-up as
     * follow() (gaveUp()).
     */
    public Command creep(String name, Supplier<Pose> end, double speedIps) {
        return creep(name, end, speedIps, Double.NaN);
    }

    /**
     * The same, but the heading turns gradually from the start heading to the end heading along the
     * line, complete {@code turnDoneBeforeIn} before the end (NaN: aims at the end heading at once).
     */
    public Command creep(String name, Supplier<Pose> end, double speedIps, double turnDoneBeforeIn) {
        return creep(name, end, speedIps, turnDoneBeforeIn, ARRIVE_WITHIN_IN, 0);
    }

    /** Backing off before one more push at the end (creep endRetries): this far, at this speed, then a pause. */
    public static double CREEP_BACKOFF_IN = 2.0;
    public static double CREEP_BACKOFF_IPS = 6.0;
    public static double CREEP_BACKOFF_PAUSE_MS = 300;

    /**
     * The same, and a stall within {@code nearEndIn} of the end (e.g. balls pinned against the wall at
     * the end of the GARDEN) is "as far as it goes" rather than BLOCKED; before giving in, up to
     * {@code endRetries} times it backs off CREEP_BACKOFF_IN, pauses (the intake gets another grab at
     * the balls) and pushes again.
     */
    public Command creep(String name, Supplier<Pose> end, double speedIps, double turnDoneBeforeIn,
                         double nearEndIn, int endRetries) {
        return creep(name, end, speedIps, turnDoneBeforeIn, nearEndIn, endRetries, -1);
    }

    /** The same, with {@code retries} BLOCKED / PUSHED retries instead of RETRIES (negative: RETRIES). */
    public Command creep(String name, Supplier<Pose> end, double speedIps, double turnDoneBeforeIn,
                         double nearEndIn, int endRetries, int retries) {
        final int[] attempt = {0};
        final int[] endTries = {0};
        final int[] backoff = {0};   // 0 creeping, 1 backing off, 2 pausing
        final double[] backoffFrom = {0.0};
        final ElapsedTime backoffTimer = new ElapsedTime();
        final boolean[] waiting = {false};
        final boolean[] finished = {false};
        final Pose[] from = {null};
        final Pose[] to = {null};
        final ElapsedTime wait = new ElapsedTime();
        final ElapsedTime running = new ElapsedTime();
        // Measured speed along the line (from the pose), and the stall timer near the end
        final double[] prevAlong = {0.0};
        final double[] prevMs = {-1.0};
        final double[] speedAlong = {0.0};
        final double[] stallNearEndMs = {-1.0};
        return new CommandBuilder()
                .setStart(() -> {
                    attempt[0] = 0;
                    endTries[0] = 0;
                    backoff[0] = 0;
                    waiting[0] = false;
                    finished[0] = false;
                    gaveUp = false;
                    from[0] = follower.pose();
                    to[0] = end.get();
                    prevMs[0] = -1.0;
                    speedAlong[0] = 0.0;
                    stallNearEndMs[0] = -1.0;
                    running.reset();
                    start();
                })
                .setExecute(() -> {
                    if (finished[0]) {
                        return;
                    }
                    if (waiting[0]) {
                        if (wait.milliseconds() >= RETRY_WAIT_MS) {
                            waiting[0] = false;
                            log.accept(String.format(Locale.US, "%s: retry %d", name, attempt[0]));
                            from[0] = follower.pose();
                            to[0] = end.get();
                            prevMs[0] = -1.0;
                            speedAlong[0] = 0.0;
                            stallNearEndMs[0] = -1.0;
                            running.reset();
                            start();
                        }
                        return;
                    }
                    Pose p = follower.pose();
                    Pose e = to[0];
                    double lx = e.x() - from[0].x();
                    double ly = e.y() - from[0].y();
                    double length = Math.hypot(lx, ly);
                    double ux = length < 1e-6 ? 1.0 : lx / length;
                    double uy = length < 1e-6 ? 0.0 : ly / length;
                    double rx = p.x() - from[0].x();
                    double ry = p.y() - from[0].y();
                    double remaining = length - (rx * ux + ry * uy);
                    double cross = rx * -uy + ry * ux;   // + = left of the line
                    if (remaining <= CREEP_END_IN) {
                        follower.hold(e);
                        finished[0] = true;
                        return;
                    }
                    // Speed along the line, from the pose
                    double nowMs = timer.milliseconds();
                    double along = length - remaining;
                    if (prevMs[0] >= 0 && nowMs > prevMs[0]) {
                        double inst = (along - prevAlong[0]) / ((nowMs - prevMs[0]) / 1000.0);
                        speedAlong[0] = 0.7 * speedAlong[0] + 0.3 * inst;
                    }
                    prevAlong[0] = along;
                    prevMs[0] = nowMs;
                    // Backing off for one more push at the end, then a pause
                    if (backoff[0] == 1) {
                        if (backoffFrom[0] - along >= CREEP_BACKOFF_IN || backoffTimer.milliseconds() > 1500) {
                            backoff[0] = 2;
                            backoffTimer.reset();
                            follower.hold(p);
                        } else {
                            double bh = p.heading();
                            double bvx = -CREEP_BACKOFF_IPS * ux, bvy = -CREEP_BACKOFF_IPS * uy;
                            double bf = (bvx * Math.cos(bh) + bvy * Math.sin(bh)) / CREEP_FORWARD_IPS_PER_POWER;
                            double bl = (-bvx * Math.sin(bh) + bvy * Math.cos(bh)) / CREEP_STRAFE_IPS_PER_POWER;
                            double bm = Math.hypot(bf, bl);
                            if (bm > 1e-6 && bm < CREEP_MIN_POWER) {
                                bf *= CREEP_MIN_POWER / bm;
                                bl *= CREEP_MIN_POWER / bm;
                            }
                            follower.manual(new DrivePowers(bf, bl, 0.0));
                        }
                        return;
                    }
                    if (backoff[0] == 2) {
                        if (backoffTimer.milliseconds() >= CREEP_BACKOFF_PAUSE_MS) {
                            backoff[0] = 0;
                            stallNearEndMs[0] = -1.0;
                            prevMs[0] = -1.0;
                            speedAlong[0] = 0.0;
                            running.reset();
                            start();
                        }
                        return;
                    }
                    // Stalled close to the end: one more push (endRetries), else as far as it goes
                    if (CREEP_STALL_NEAR_END_IS_ARRIVED && remaining <= nearEndIn && nowMs >= START_GRACE_MS
                            && Math.abs(speedAlong[0]) < BLOCKED_SPEED_IPS) {
                        if (stallNearEndMs[0] < 0) {
                            stallNearEndMs[0] = nowMs;
                        } else if (nowMs - stallNearEndMs[0] >= BLOCKED_MS && endTries[0] < endRetries) {
                            endTries[0]++;
                            backoff[0] = 1;
                            backoffFrom[0] = along;
                            backoffTimer.reset();
                            log.accept(String.format(Locale.US, "%s: stalled %.1f in short of the end: backing off %.0f in, "
                                    + "one more push", name, remaining, CREEP_BACKOFF_IN));
                            return;
                        } else if (nowMs - stallNearEndMs[0] >= BLOCKED_MS) {
                            follower.hold(p);
                            finished[0] = true;
                            log.accept(String.format(Locale.US, "%s: as far as it goes, %.1f in short of the end", name,
                                    remaining));
                            return;
                        }
                    } else {
                        stallNearEndMs[0] = -1.0;
                    }
                    // Taking far too long: give up
                    double maxMs = (length / Math.max(1.0, speedIps)) * CREEP_TIMEOUT_FACTOR * 1000.0 + 2000.0;
                    if (running.milliseconds() > maxMs) {
                        follower.manual(DrivePowers.zero());
                        gaveUp = true;
                        finished[0] = true;
                        log.accept(String.format(Locale.US, "%s: timed out after %.1f s, %.1f in short", name,
                                running.seconds(), remaining));
                        return;
                    }
                    // Field velocity: along the line (faster when slower than asked), and back onto it.
                    // 2026-12-04 (the GARDEN creep hesitated, Autos r3100 / r3368 / r3377): the minimum power
                    // and the friction push used to apply to the sum, so whenever the speed feedback cut the
                    // push along the line to 0 the small "back onto the line" correction was blown up to a
                    // full CREEP_MIN_POWER sideways push, and with CREEP_SPEED_GAIN 2 the push along the line
                    // switched between 0 and 3x: the wheels alternated between pushing along the wall and
                    // pushing sideways, and the speed swung 3-8 in/s. Now the minimum power and the friction
                    // push are for the push along the line only; the correction keeps its own size.
                    double vAlong = Math.min(speedIps, Math.max(4.0, remaining * 4.0));
                    double vCmd = Math.max(0.0, Math.min(3.0 * vAlong, vAlong + CREEP_SPEED_GAIN * (vAlong - speedAlong[0])));
                    double h = p.heading();
                    double cos = Math.cos(h), sin = Math.sin(h);
                    // Along the line (robot frame)
                    double af = vCmd * (ux * cos + uy * sin);
                    double al = vCmd * (-ux * sin + uy * cos);
                    Velocity v = follower.velocity();
                    double kick = Math.hypot(v.vx, v.vy) < 3.0 ? CREEP_BREAKAWAY : 0.0;
                    double fwd = af / CREEP_FORWARD_IPS_PER_POWER + push(af, JohnTuning.FORWARD_KS + kick);
                    double left = al / CREEP_STRAFE_IPS_PER_POWER + push(al, JohnTuning.STRAFE_KS + kick);
                    double magnitude = Math.hypot(fwd, left);
                    if (remaining > MIN_REMAINING_IN && magnitude > 1e-6 && magnitude < CREEP_MIN_POWER) {
                        fwd *= CREEP_MIN_POWER / magnitude;
                        left *= CREEP_MIN_POWER / magnitude;
                    }
                    // Back onto the line (robot frame), feedforward only
                    double cx = CREEP_CROSS_GAIN * cross * uy, cy = -CREEP_CROSS_GAIN * cross * ux;
                    fwd += (cx * cos + cy * sin) / CREEP_FORWARD_IPS_PER_POWER;
                    left += (-cx * sin + cy * cos) / CREEP_STRAFE_IPS_PER_POWER;
                    double goal = e.heading();
                    if (!Double.isNaN(turnDoneBeforeIn)) {
                        double rampLength = Math.max(1.0, length - turnDoneBeforeIn);
                        double f = Math.max(0.0, Math.min(1.0, along / rampLength));
                        double total = Math.atan2(Math.sin(e.heading() - from[0].heading()), Math.cos(e.heading() - from[0].heading()));
                        goal = from[0].heading() + f * total;
                    }
                    double turn = CREEP_HEADING_P * Math.atan2(Math.sin(goal - h), Math.cos(goal - h));
                    follower.manual(new DrivePowers(fwd, left, Math.max(-0.4, Math.min(0.4, turn))));

                    Trip trip = creepCheck(remaining, cross, nearEndIn);
                    if (trip != Trip.NONE) {
                        trips++;
                        lastTripPose = follower.pose();
                        follower.manual(DrivePowers.zero());
                        if (attempt[0] >= (retries < 0 ? RETRIES : retries)) {
                            gaveUp = true;
                            finished[0] = true;
                            log.accept(name + ": " + reason + "; gave up after " + (attempt[0] + 1) + " tries");
                        } else {
                            attempt[0]++;
                            waiting[0] = true;
                            wait.reset();
                            log.accept(name + ": " + reason + "; waiting " + (int) RETRY_WAIT_MS + " ms");
                        }
                    }
                })
                .setDone(() -> finished[0]);
    }

    /** Static friction push in the direction of {@code velocity} (none for a tiny component). */
    private static double push(double velocity, double ks) {
        return Math.abs(velocity) < 0.5 ? 0.0 : Math.signum(velocity) * ks;
    }

    /** BLOCKED / PUSHED for a creep (its own remaining distance and offset from the line). */
    private Trip creepCheck(double remaining, double cross, double nearEndIn) {
        if (!ENABLED) {
            return Trip.NONE;
        }
        double now = timer.milliseconds();
        if (now < START_GRACE_MS) {
            return Trip.NONE;
        }
        Pose pose = follower.pose();
        Velocity v = follower.velocity();
        double speed = Math.hypot(v.vx, v.vy);
        // Near the end a stall is the creep's own business ("as far as it goes" / one more push), not BLOCKED
        double[] moved = movedOverWindow(now, pose);
        if (moved != null && remaining > Math.max(MIN_REMAINING_IN, nearEndIn)
                && moved[0] < BLOCKED_MOVE_IN && moved[1] < BLOCKED_TURN_DEG) {
            reason = String.format(Locale.US,
                    "BLOCKED at (%.1f, %.1f): moved %.2f in, turned %.1f deg in %.0f ms (%.1f in/s), %.1f in left",
                    pose.x(), pose.y(), moved[0], moved[1], BLOCKED_MS, speed, remaining);
            return Trip.BLOCKED;
        }
        if (Math.abs(cross) <= PUSHED_IN) {
            offSinceMs = -1;
        } else if (offSinceMs < 0) {
            offSinceMs = now;
        } else if (now - offSinceMs >= PUSHED_MS) {
            reason = String.format(Locale.US, "PUSHED at (%.1f, %.1f): %.1f in off the line", pose.x(), pose.y(),
                    Math.abs(cross));
            return Trip.PUSHED;
        }
        return Trip.NONE;
    }

    /** The last follow() gave up (the robot is stopped short of the path's end). */
    public boolean gaveUp() {
        return gaveUp;
    }

    /** Trips since the start. */
    /** Where the robot was (field frame) at the last BLOCKED / PUSHED, or null. */
    public Pose lastTripPose() {
        return lastTripPose;
    }

    public int trips() {
        return trips;
    }

    /** What the last trip was. */
    public String reason() {
        return reason;
    }
}
