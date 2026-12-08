package org.firstinspires.ftc.teamcode.John.Pedro;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Map;

/**
 * Pedro's ManualDrive.driveOrHold, without the hum: once John has stood still for STILL_MS while holding,
 * and Pedro's own hold error is already small (under POSITION_IN and HEADING_DEG), the hold point moves to
 * where John is. A real push (more than POSITION_IN) is still corrected.
 *
 * Why (2026-12-06, Shot Calibration r3591): after a drive, Pedro holds the path's END point. At spots
 * where John stopped ~0.45 in short, mostly sideways (#1, #3, #12, #13: facing 215-232 deg), the hold kept
 * a sideways command of 0.10-0.16 (wheels at 0.15-0.2) for seconds, far under the 0.3-0.4 John needs to
 * strafe at all: the motors hummed ("kept ringing") and the error stayed at 0.44-0.46 in. Where it stopped
 * within ~0.2 in, or the error was mostly forward (which moves from zero power), it was quiet.
 * driveOrHold only re-anchors from manual or idle, never from a path's hold, so it never let go.
 */
@Config("JohnQuietHold")
public final class QuietHold {

    public static boolean ENABLED = true;
    /** Re-anchor the hold when its error is under this (in) ... */
    public static double POSITION_IN = 0.6;
    /** ... and under this (deg) ... */
    public static double HEADING_DEG = 1.5;
    /** ... after John has been slower than STILL_IPS for STILL_MS. */
    public static double STILL_IPS = 0.5;
    public static double STILL_MS = 300;
    /** Not for errors this small: nothing to quiet. */
    public static double MIN_IN = 0.1;

    private static final ElapsedTime still = new ElapsedTime();

    private QuietHold() {
    }

    /** Use in place of ManualDrive.driveOrHold(follower, powers). */
    public static void driveOrHold(Follower follower, DrivePowers powers) {
        ManualDrive.driveOrHold(follower, powers);
        if (!ENABLED || !follower.holding() || follower.velocity().toVector2D().magnitude() >= STILL_IPS) {
            still.reset();
            return;
        }
        if (still.milliseconds() < STILL_MS) {
            return;
        }
        double[] err = holdError(follower);
        if (err != null && err[0] >= MIN_IN && err[0] < POSITION_IN && Math.abs(err[1]) < HEADING_DEG) {
            follower.hold(follower.pose());
            still.reset();
        }
    }

    /** {position error (in), heading error (deg)} of Pedro's hold, or null when it doesn't say. */
    private static double[] holdError(Follower follower) {
        Algorithm a = follower.algorithm();
        if (!(a instanceof Foresight)) {
            return null;
        }
        try {
            Map<String, Object> d = ((Foresight) a).debugData();
            Object t = d.get("translationalError");
            Object h = d.get("headingError");
            if (t instanceof Double && h instanceof Double) {
                return new double[]{(Double) t, Math.toDegrees((Double) h)};
            }
        } catch (RuntimeException ignored) {
            // nothing reported yet
        }
        return null;
    }
}
