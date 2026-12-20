package org.firstinspires.ftc.teamcode.John.TeleOp;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.John.FieldGeometry;
import org.firstinspires.ftc.teamcode.John.RobotGeometry;
import org.firstinspires.ftc.teamcode.John.ShootingZone;

import java.util.Locale;

/**
 * TeleOp approach limit (2026-12-17): the driver may drive into a wall, a FLOWER or the HIVE frame
 * at most at the HIT speed for it. From John's stopping distance (slide = a v + b v^2) the fastest
 * speed toward an obstacle that can still slow to the HIT speed by contact is worked out for the
 * gap, every loop:  a v + b v^2 = gap - MARGIN_IN - v LATENCY_S + slide(HIT speed).
 * The slide is the TeleOp one: the stick let go (brake mode / the hold), fitted on 12 Interleague
 * stops from 16-34 in/s (0.161 v + 0.00085 v^2: 5.6" from 30 in/s). Not the Brake Calibration's
 * (motors floating, 8.2" from 30 in/s forward): cutting the command here brakes the same way as
 * letting go of the stick. Too few sideways stops to fit them apart: the same values for now.
 * Only the part of the command toward the obstacle is cut (to the power for that speed); along it and away
 * stay as the stick says, and turning is never touched. While faster than allowed it pushes back, away from
 * the obstacle (BRAKE_*), instead of only cutting to zero (2026-12-20, Friday 12-18 logs: cut to "zero", the
 * heading / straight hold still left about +-0.03 on the wheels, so the motors did not brake and John slowed
 * at 50-60 in/s^2 instead of the ~80 the slide fit assumes, arriving 5-10 in/s over the limit).
 *
 * The HIVE at floor level is only its frame's two triangular legs (manual 9.6.1: two triangles, 38.95" deep at
 * the base, 49.46" apart, joined by a crossbar 44" up): robots drive under it between them, along X. Until
 * 2026-12-20 it was a solid 40" x 50" box, so 73% of the HIVE slowdowns on 12-18 were John driving under it.
 * The triangles lean inward, so the clearance is not symmetric: from under the HIVE the leg is met further in
 * (ShootingZone.HIVE_LEG_LEAN_IN) than from outside, where the base bar on the floor is met first.
 *
 * It limits the SPEED, not the force: at contact (gap under CONTACT_IN) and nearly stopped, the stick
 * is not limited, so John can still push (a robot, a wall touch for the wall re-position).
 *
 * Off while the start pose is unknown (the obstacles would be in the
 * wrong place). FTC field frame, inches.
 */
@Config("JohnApproachLimit")
public class ApproachLimiter {

    public static boolean ENABLED = true;
    /**
     * Highest speed (in/s) at contact with each kind of obstacle: no faster than John already hit
     * things at Interleague (2026-12-13, 10 TeleOps, no damage; contacts = within 3" and the speed
     * toward it dropping by 60% within 0.15 s): walls 183 contacts, median 17, 90% 30, max 42 in/s;
     * HIVE frame 39, median 20, 90% 28; FLOWERs 43, median 18, 90% 33. Walls at their 90%; FLOWERs a
     * bit under theirs (positions from the drawing); the HIVE at its median (moving it is a foul).
     * Drive scale 1.0 only adds speed above these.
     */
    public static double HIT_WALL_IPS = 30.0;
    public static double HIT_FLOWER_IPS = 25.0;
    public static double HIT_HIVE_IPS = 20.0;
    /**
     * Faster than allowed: push away from the obstacle with BRAKE_KP power per in/s over, at most
     * BRAKE_MAX_POWER (0 = only cut, as before 2026-12-20). It stops once the speed is down to the allowed
     * speed, which is never below the HIT speed, so it cannot back John away.
     */
    public static double BRAKE_KP = 0.03;
    public static double BRAKE_MAX_POWER = 0.3;
    /** Odometry error allowance: the obstacle is taken this much nearer. */
    public static double MARGIN_IN = 1.0;
    /** Loop + motor response: the robot keeps going this long before a cut takes effect. */
    public static double LATENCY_S = 0.04;
    /** Pushing allowed: closer than this and slower than half the HIT speed, no limit. */
    public static double CONTACT_IN = 1.5;
    /** Obstacles farther than this are ignored (beyond it nothing is limited anyway at John's speeds). */
    public static double LOOK_IN = 40.0;
    /** Stopping slide (in) = a v + b v^2, v in in/s: TeleOp stick-release stops (see above). */
    public static double SLIDE_FWD_A = 0.161, SLIDE_FWD_B = 0.00085;
    public static double SLIDE_STRAFE_A = 0.161, SLIDE_STRAFE_B = 0.00085;
    /** Steady speed per unit of power (in/s) and the strafe dead zone (Brake Calibration, r3316). */
    public static double IPS_PER_POWER_FWD = 92.0, IPS_PER_POWER_STRAFE = 76.0;
    public static double STRAFE_DEADBAND = 0.23;

    private static final double HALF_L = RobotGeometry.LENGTH_IN / 2.0;   // along the robot's forward axis
    private static final double HALF_W = RobotGeometry.WIDTH_IN / 2.0;
    private static final double WALL = FieldGeometry.WALL;

    private String what = null;   // the obstacle limiting this loop, or null
    private double gapIn, allowedIps, speedIps;

    /**
     * The drive command with its part toward any near obstacle limited. {@code powers}: robot frame;
     * {@code fieldVel}: the field-frame velocity {vx, vy} (in/s).
     */
    public DrivePowers limit(DrivePowers powers, Pose pose, double[] fieldVel) {
        what = null;
        if (!ENABLED || pose == null) {
            return powers;
        }
        double h = pose.heading();
        double cos = Math.cos(h), sin = Math.sin(h);
        // robot -> field
        double cx = powers.forward() * cos - powers.strafe() * sin;
        double cy = powers.forward() * sin + powers.strafe() * cos;
        double x = pose.x(), y = pose.y();
        double tightest = Double.POSITIVE_INFINITY;

        // Walls: the nearest point is straight out
        double[][] walls = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
        for (double[] n : walls) {
            double center = WALL - (x * n[0] + y * n[1]);
            double[] r = apply(cx, cy, n[0], n[1], center, h, fieldVel, HIT_WALL_IPS);
            if (r != null) {
                cx = r[0];
                cy = r[1];
                if (r[2] < tightest) { tightest = r[2]; note("wall", r); }
            }
        }
        // HIVE frame: its two legs (open between them: robots drive under the HIVE)
        double[] r;
        for (int side = -1; side <= 1; side += 2) {
            // from the outer face of the base bar to the leaning legs at John's top, seen from under the HIVE
            double[] leg = ShootingZone.hiveLeg(side);
            r = box(cx, cy, x, y, leg[0], leg[1], leg[2], leg[3],
                    h, fieldVel, HIT_HIVE_IPS);
            if (r != null) {
                cx = r[0];
                cy = r[1];
                if (r[2] < tightest) { tightest = r[2]; note("HIVE leg", r); }
            }
        }
        // FLOWERs: {wall axis (0: X = +-WALL, 1: Y = +-WALL), side, center along the wall}
        for (double[] f : ShootingZone.flowers()) {
            double half = ShootingZone.FLOWER_HALF_WIDTH_IN, depth = ShootingZone.FLOWER_DEPTH_IN;
            double inner = f[1] * (WALL - depth), outer = f[1] * WALL;
            double lo = Math.min(inner, outer), hi = Math.max(inner, outer);
            r = f[0] == 0
                    ? box(cx, cy, x, y, lo, hi, f[2] - half, f[2] + half, h, fieldVel, HIT_FLOWER_IPS)
                    : box(cx, cy, x, y, f[2] - half, f[2] + half, lo, hi, h, fieldVel, HIT_FLOWER_IPS);
            if (r != null) {
                cx = r[0];
                cy = r[1];
                if (r[2] < tightest) { tightest = r[2]; note("FLOWER", r); }
            }
        }
        // field -> robot
        return new DrivePowers(cx * cos + cy * sin, -cx * sin + cy * cos, powers.turn());
    }

    /** Toward an axis-aligned box from the robot center: the nearest point gives the direction. */
    private double[] box(double cx, double cy, double x, double y, double x0, double x1, double y0, double y1,
                         double h, double[] fieldVel, double hitIps) {
        double px = Math.max(x0, Math.min(x1, x)), py = Math.max(y0, Math.min(y1, y));
        double dx = px - x, dy = py - y;
        double d = Math.hypot(dx, dy);
        if (d < 1e-6) {
            return null;   // inside (the pose is off): no direction
        }
        return apply(cx, cy, dx / d, dy / d, d, h, fieldVel, hitIps);
    }

    /**
     * Limits the field command (cx, cy) along the unit direction n toward an obstacle whose nearest
     * point is {@code centerDist} from the robot center. Returns {cx, cy, allowed in/s, gap, speed} or
     * null when nothing applies.
     */
    private double[] apply(double cx, double cy, double nx, double ny, double centerDist, double h,
                           double[] fieldVel, double hitIps) {
        // Approach direction in the robot frame: cos^2 forward, sin^2 sideways
        double c = nx * Math.cos(h) + ny * Math.sin(h);
        double c2 = c * c, s2 = 1.0 - c2;
        double gap = centerDist - (Math.abs(c) * HALF_L + Math.sqrt(s2) * HALF_W);
        if (gap > LOOK_IN) {
            return null;
        }
        double toward = cx * nx + cy * ny;   // command toward it (power)
        if (toward <= 0) {
            return null;
        }
        double speed = fieldVel[0] * nx + fieldVel[1] * ny;
        if (gap < CONTACT_IN && speed < hitIps / 2.0) {
            return null;   // at contact, nearly stopped: pushing is allowed
        }
        double a = SLIDE_FWD_A * c2 + SLIDE_STRAFE_A * s2;
        double b = SLIDE_FWD_B * c2 + SLIDE_STRAFE_B * s2;
        double room = Math.max(0.0, gap - MARGIN_IN - Math.max(0.0, speed) * LATENCY_S) + a * hitIps + b * hitIps * hitIps;
        double allowed = (-a + Math.sqrt(a * a + 4.0 * b * room)) / (2.0 * b);
        double maxPower;
        if (speed > allowed) {
            // too fast: push back, away from it (a power of exactly zero toward it is not enough: see above)
            maxPower = -Math.min(BRAKE_MAX_POWER, BRAKE_KP * (speed - allowed));
        } else {
            double ipsPerPower = IPS_PER_POWER_FWD * c2 + IPS_PER_POWER_STRAFE * s2;
            maxPower = allowed / ipsPerPower + STRAFE_DEADBAND * s2;
        }
        if (toward <= maxPower) {
            return null;
        }
        double cut = toward - maxPower;
        return new double[]{cx - cut * nx, cy - cut * ny, allowed, gap, speed};
    }

    private void note(String name, double[] r) {
        what = name;
        allowedIps = r[2];
        gapIn = r[3];
        speedIps = r[4];
    }

    /** True when the last limit() cut the command. */
    public boolean limiting() {
        return what != null;
    }

    /** For the log / telemetry: what limited and how, or "" when nothing did. */
    public String status() {
        return what == null ? "" : String.format(Locale.US, "approach limit: %s %.1f in away, %.0f in/s toward it, max %.0f",
                what, gapIn, speedIps, allowedIps);
    }
}
