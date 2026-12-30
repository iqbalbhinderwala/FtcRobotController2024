package org.firstinspires.ftc.teamcode.John;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Vision.CellTracker;

import java.util.Locale;
import java.util.function.BiPredicate;

/**
 * Turns John in place so the shooter points at the up CELL (CellTracker), used by the autonomous
 * and the TeleOp. start(), then update() every loop until it says AIMED or FAILED.
 *
 * It holds the current position at the aim heading; begun while still moving, the place where John stops
 * (holdWhereStopped(), TeleOp only). Once aligned (within AIM_TOLERANCE_DEG and
 * standing still for AIM_SETTLE_MS) the camera, which looks out of the shooter side, sees the CELL:
 * if that moves the target, it re-aims (up to MAX_REFINES times). Aimed at the nominal CELL with no
 * sighting yet, it waits up to VISION_WAIT_MS for one. After AIM_TIMEOUT_MS, or stuck just short of
 * the aim (STUCK_MS): AIMED if within AIM_MAX_ERROR_DEG; else FAILED at the timeout.
 *
 * facingTarget(): a heading function for the drive to the shooting spot, so John turns toward the
 * CELL along the way and arrives aimed (the Aimer then only refines).
 *
 * keepAim(), every loop of a volley: feed only while the shooter is within FIRE_TOLERANCE_DEG of
 * the aim from where John really is. A bump is recovered by the hold (Pedro drives back to the
 * held pose); pushed more than HOLD_SHIFT_IN (another robot leaning on him), it aims again from
 * where he is instead of fighting back.
 */
@Config("JohnAimer")
public class Aimer {

    public static double AIM_TOLERANCE_DEG = 1.5;
    public static double AIM_SETTLE_MS = 150;
    public static double AIM_TIMEOUT_MS = 2500;
    public static double AIM_MAX_ERROR_DEG = 4.0;
    /**
     * Stopped (turning slower than STUCK_TURN_DPS) for this long within AIM_MAX_ERROR_DEG but not within
     * AIM_TOLERANCE_DEG: good enough now, as at the timeout. The motors push too weakly to finish the last
     * 2 deg. 2026-12-30, 4 TeleOp logs: 6 of 101 aims sat 1.6-2.4 deg off like this, 0.7-2.1 s each, and then
     * fired at the same error; no other aim met the rule. 0 = off (wait for the timeout).
     */
    public static double STUCK_MS = 300;
    public static double STUCK_TURN_DPS = 2.0;
    public static int MAX_REFINES = 3;
    /**
     * While still turning, follow a camera target that moved by more than half AIM_TOLERANCE_DEG
     * (up to MAX_RETARGETS times), so the turn ends at the right heading instead of refining after
     * it (2026-12-17 replay: 22 of 46 re-aimed Interleague aims had such frames, all within 1.5 deg).
     */
    public static boolean MID_TURN_RETARGET = true;
    public static int MAX_RETARGETS = 5;
    /** Added to the aim heading (counter-clockwise), if the shots pull to one side. */
    public static double AIM_TRIM_DEG = 0.0;
    public static double VISION_WAIT_MS = 400;
    /** facingTarget(): on the first leg, blend from the start heading over this distance. */
    public static double BLEND_IN = 12.0;
    /**
     * ... but over at most this part of the leg, so a short drive finishes the turn too. 2026-12-30: with
     * 12" always, a 4" drive did a third of its turn; 10 of 61 drives arrived up to 16 deg off for this.
     */
    public static double BLEND_MAX_PART = 0.5;
    /** keepAim(): feed only within this of the aim. */
    public static double FIRE_TOLERANCE_DEG = 2.0;
    /**
     * keepAim() after an aim that ended "good enough" (timeout, up to AIM_MAX_ERROR_DEG off): feed
     * within the error it accepted plus this (never more than AIM_MAX_ERROR_DEG). Match 4 of
     * 2026-11-15 (r1173): pinned against a partner robot, the aim timed out 2.8 deg off and was
     * accepted, then the volley held fire for 2 s (2.7 deg off, over FIRE_TOLERANCE_DEG) until the
     * park, with five balls loaded.
     */
    public static double FIRE_MARGIN_AFTER_TIMEOUT_DEG = 0.5;
    /** keepAim(): pushed farther than this from the held spot, aim again from there. */
    public static double HOLD_SHIFT_IN = 2.0;

    /**
     * holdWhereStopped(): an aim begun at this speed or faster holds the place where John STOPS, not where the
     * aim began. 2026-12-30, 4 TeleOp logs: 31 of 101 aims began at 10-45 in/s; he slid 1-12 in past the held
     * spot, stopped, and drove back to it before firing (about 0.6 s each). 0 or less = off.
     */
    public static double SLIDE_MIN_IPS = 10.0;
    /** The slide is over once slower than this in the direction he was going... */
    public static double SLIDE_DONE_IPS = 2.0;
    /** ... or after this long (pushed by a robot, not sliding: hold then). The slides took 0.10-0.62 s. */
    public static double SLIDE_MAX_MS = 800;

    public enum Result { AIMING, AIMED, FAILED }

    private final Follower follower;
    private final CellTracker tracker;
    private final boolean camera;
    private final ElapsedTime timer = new ElapsedTime();
    private Pose aimPose;
    private int refines;
    private int retargets;
    private double alignedSinceMs = -1;
    /** Since when he has stood still short of the aim (STUCK_MS); -1: not. */
    private double stuckSinceMs = -1;
    /** Where the held spot may follow the slide (field x, y); null: hold where the aim began. */
    private BiPredicate<Double, Double> slideZone;
    /** The slide still going on: its direction (unit vector), and where the aim began. */
    private boolean sliding;
    private double slideX, slideY, slideFromX, slideFromY;
    private String status = "";
    private String event;
    private boolean onAim = true;
    /** The fire tolerance of the current volley (radians): FIRE_TOLERANCE_DEG, or wider after a timeout. */
    private double fireToleranceRad = Math.toRadians(FIRE_TOLERANCE_DEG);

    /** {@code camera}: a camera is there (worth waiting for a sighting). */
    public Aimer(Follower follower, CellTracker tracker, boolean camera) {
        this.follower = follower;
        this.tracker = tracker;
        this.camera = camera;
    }

    /**
     * From now on, an aim begun while moving (SLIDE_MIN_IPS) holds the place where John stops, as long as
     * {@code inZone} accepts it; outside, the last accepted place (at first where the aim began).
     */
    public void holdWhereStopped(BiPredicate<Double, Double> inZone) {
        slideZone = inZone;
    }

    /** Robot heading that points the shooter from {@code from} at the target (plus the trim). */
    public double aimHeading(Pose from) {
        return aimHeading(from.x(), from.y());
    }

    /** Robot heading that points the shooter from (x, y) at the target (plus the trim). */
    public double aimHeading(double x, double y) {
        double[] t = tracker.target();
        return normalize(ShootingZone.shootingHeading(x, y, t[0], t[1]) + Math.toRadians(AIM_TRIM_DEG));
    }

    /**
     * Heading function for a path leg: at each point the shooter points at the target (live, from
     * the tracker). With {@code blendFrom} (the first leg), it turns from that heading over the
     * first BLEND_IN inches (at most BLEND_MAX_PART of the leg) instead of snapping.
     */
    public Interpolator facingTarget(Double blendFrom) {
        return (curve, t) -> {
            Vector2D p = curve.get(t);
            double h = aimHeading(p.x(), p.y());
            double blendIn = Math.min(BLEND_IN, BLEND_MAX_PART * curve.length());
            if (blendFrom != null && blendIn > 0) {
                double w = Math.min(1.0, Math.max(0.0, t) * curve.length() / blendIn);
                h = normalize(blendFrom + w * normalize(h - blendFrom));
            }
            return h;
        };
    }

    /**
     * During a volley, every loop: true while the shooter is on aim (within FIRE_TOLERANCE_DEG of
     * the aim from where the robot is), so the caller feeds only then. Pushed more than
     * HOLD_SHIFT_IN from the held spot, it holds the new spot at the aim from there; a newer
     * camera sighting that moves the aim updates the hold too.
     */
    public boolean keepAim() {
        event = null;
        if (aimPose == null) {
            return false;
        }
        Pose p = follower.pose();
        double shift = Math.hypot(p.x() - aimPose.x(), p.y() - aimPose.y());
        double needed = aimHeading(p);
        if (shift > HOLD_SHIFT_IN) {
            aimPose = new Pose(p.x(), p.y(), needed);
            follower.hold(aimPose);
            event = String.format(Locale.US, "pushed %.1f in: aiming again from (%.1f, %.1f)", shift, p.x(), p.y());
        } else if (Math.abs(normalize(needed - aimPose.heading())) > Math.toRadians(AIM_TOLERANCE_DEG) / 2.0) {
            aimPose = aimPose.withHeading(needed);
            follower.hold(aimPose);
        }
        double error = Math.abs(normalize(needed - p.heading()));
        boolean ok = error <= fireToleranceRad;
        if (ok != onAim && event == null) {
            event = ok ? "back on aim: feeding again"
                    : String.format(Locale.US, "off aim (%.1f deg): holding fire", Math.toDegrees(error));
        }
        onAim = ok;
        status = ok ? "on aim" : String.format(Locale.US, "off aim %.1f deg, holding fire", Math.toDegrees(error));
        return ok;
    }

    /** Starts turning (holding the current position). Returns a description. */
    public String start() {
        Pose here = follower.pose();
        aimPose = new Pose(here.x(), here.y(), aimHeading(here));
        follower.hold(aimPose);
        onAim = true;
        fireToleranceRad = Math.toRadians(FIRE_TOLERANCE_DEG);
        refines = 0;
        retargets = 0;
        alignedSinceMs = -1;
        stuckSinceMs = -1;
        timer.reset();
        double vx = follower.velocity().vx, vy = follower.velocity().vy;
        double speed = Math.hypot(vx, vy);
        sliding = slideZone != null && SLIDE_MIN_IPS > 0 && speed >= SLIDE_MIN_IPS;
        if (sliding) {
            slideX = vx / speed;
            slideY = vy / speed;
            slideFromX = here.x();
            slideFromY = here.y();
        }
        status = "turning";
        return String.format(Locale.US, "aim at the %s CELL: %.1f deg (%s)", tracker.upCellName(),
                Math.toDegrees(aimPose.heading()), tracker.source());
    }

    /** Call every loop after start() (after follower.update() and the tracker's update()). */
    public Result update() {
        event = null;
        if (aimPose == null) {
            return Result.FAILED;
        }
        Pose pose = follower.pose();
        if (sliding) {
            followSlide(pose);
        }
        double error = Math.abs(normalize(aimPose.heading() - pose.heading()));
        boolean aligned = error <= Math.toRadians(AIM_TOLERANCE_DEG) && tracker.still();
        double now = timer.milliseconds();
        if (!aligned) {
            alignedSinceMs = -1;
            if (MID_TURN_RETARGET && retargets < MAX_RETARGETS) {
                double newAim = aimHeading(aimPose);
                double change = Math.abs(normalize(newAim - aimPose.heading()));
                if (change > Math.toRadians(AIM_TOLERANCE_DEG) / 2.0) {
                    retargets++;
                    stuckSinceMs = -1;
                    aimPose = aimPose.withHeading(newAim);
                    follower.hold(aimPose);
                    event = String.format(Locale.US, "retarget %d mid-turn: aim %.1f deg (%.1f deg change, %s)",
                            retargets, Math.toDegrees(newAim), Math.toDegrees(change), tracker.source());
                }
            }
        } else if (alignedSinceMs < 0) {
            alignedSinceMs = now;
        }
        if (aligned && now - alignedSinceMs >= AIM_SETTLE_MS) {
            if (camera && tracker.recentSightings() == 0 && now - alignedSinceMs < AIM_SETTLE_MS + VISION_WAIT_MS) {
                status = "aimed at the nominal CELL, waiting for the camera";
                return Result.AIMING;
            }
            double newAim = aimHeading(aimPose);
            double change = Math.abs(normalize(newAim - aimPose.heading()));
            if (change > Math.toRadians(AIM_TOLERANCE_DEG) / 2.0 && refines < MAX_REFINES) {
                refines++;
                aimPose = aimPose.withHeading(newAim);
                follower.hold(aimPose);
                alignedSinceMs = -1;
                status = "refining (" + tracker.source() + ")";
                event = String.format(Locale.US, "refine %d: aim %.1f deg (%.1f deg change)", refines,
                        Math.toDegrees(newAim), Math.toDegrees(change));
                return Result.AIMING;
            }
            status = String.format(Locale.US, "aimed (%.1f deg off, %s)", Math.toDegrees(error), tracker.source());
            event = status;
            return Result.AIMED;
        }
        boolean stopped = !aligned && error <= Math.toRadians(AIM_MAX_ERROR_DEG) && tracker.still()
                && Math.abs(follower.velocity().omega) < Math.toRadians(STUCK_TURN_DPS);
        if (!stopped) {
            stuckSinceMs = -1;
        } else if (stuckSinceMs < 0) {
            stuckSinceMs = now;
        }
        boolean stuck = STUCK_MS > 0 && stopped && now - stuckSinceMs >= STUCK_MS;
        if (stuck || now >= AIM_TIMEOUT_MS) {
            if (error <= Math.toRadians(AIM_MAX_ERROR_DEG)) {
                fireToleranceRad = Math.max(Math.toRadians(FIRE_TOLERANCE_DEG),
                        Math.min(Math.toRadians(AIM_MAX_ERROR_DEG), error + Math.toRadians(FIRE_MARGIN_AFTER_TIMEOUT_DEG)));
                status = String.format(Locale.US, "aim %s, %.1f deg off: good enough (fires within %.1f)",
                        stuck ? "stuck" : "timeout",
                        Math.toDegrees(error), Math.toDegrees(fireToleranceRad));
                event = status;
                return Result.AIMED;
            }
            status = String.format(Locale.US, "could not aim (%.1f deg off)", Math.toDegrees(error));
            event = status;
            return Result.FAILED;
        }
        return Result.AIMING;
    }

    /** Still sliding: hold where he is now (if in the zone), so he does not drive back once stopped. */
    private void followSlide(Pose pose) {
        if (slideZone.test(pose.x(), pose.y())) {
            aimPose = new Pose(pose.x(), pose.y(), aimHeading(pose));
            follower.hold(aimPose);
        }
        double along = follower.velocity().vx * slideX + follower.velocity().vy * slideY;
        if (along <= SLIDE_DONE_IPS || timer.milliseconds() >= SLIDE_MAX_MS) {
            sliding = false;
            event = String.format(Locale.US, "slid %.1f in in %.0f ms: holding %.1f in from where the aim began",
                    Math.hypot(pose.x() - slideFromX, pose.y() - slideFromY), timer.milliseconds(),
                    Math.hypot(aimPose.x() - slideFromX, aimPose.y() - slideFromY));
        }
    }

    /** The pose being held (null before start()). */
    public Pose aimPose() {
        return aimPose;
    }

    public String status() {
        return status;
    }

    /** What happened in the last update() (refine, aimed, failed), or null. */
    public String event() {
        return event;
    }

    private static double normalize(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}
