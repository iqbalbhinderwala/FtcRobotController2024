package org.firstinspires.ftc.teamcode.John.Pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;

/**
 * What the drive was told to do, for the match logs (no hub reads: Pedro keeps the last powers it sent).
 * 2026-11-30: Auto shakes at 8-11 Hz on the fast legs (GARDEN -> look spot, look spot -> park), most
 * while braking, and TeleOp's A auto-drive turns 2-3x jerkier than the driver does. If the wheel powers
 * swing at that rate just before the speed does, the controller causes it; if they are smooth, it is
 * mechanical (rollers, seams, a pod).
 */
public final class DriveLog {

    /** Wheel powers as sent (after Pedro's scaling), the distance off the path and the heading error. */
    public static final String HEADER = "drv_fl,drv_fr,drv_bl,drv_br,path_err_in,head_err_deg";

    private DriveLog() {
    }

    /**
     * {front-left, front-right, back-left, back-right power, distance off the path (in, + = the path's
     * normal side), heading minus the path's heading at the closest point (deg)}; the last two only while
     * following a path, else null.
     */
    public static Object[] readings(Follower follower) {
        Object[] out = new Object[6];
        if (follower.drivetrain instanceof Mecanum) {
            double[] w = ((Mecanum) follower.drivetrain).wheelPowers;
            for (int i = 0; i < 4 && i < w.length; i++) {
                out[i] = Math.round(w[i] * 1000.0) / 1000.0;
            }
        }
        if (follower.following()) {
            try {
                Pose p = follower.pose();
                Pose c = follower.closestPose();
                Vector2D n = follower.closestNormal();
                out[4] = Math.round(((p.x() - c.x()) * n.x() + (p.y() - c.y()) * n.y()) * 100.0) / 100.0;
                double e = p.heading() - c.heading();
                e = Math.atan2(Math.sin(e), Math.cos(e));
                out[5] = Math.round(Math.toDegrees(e) * 10.0) / 10.0;
            } catch (RuntimeException ignored) {
                // between paths: nothing to compare with
            }
        }
        return out;
    }
}
