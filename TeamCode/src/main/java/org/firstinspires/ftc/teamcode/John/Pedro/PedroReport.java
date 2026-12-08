package org.firstinspires.ftc.teamcode.John.Pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;

import java.util.Map;

/**
 * Pedro's own per-loop report for the logs, to tell what the controller is doing while driving or holding
 * still: braking = Foresight's brake mode; trans_err / head_err_pp its position (in) / heading error;
 * head_pwr its turn power; cmd_fwd / cmd_strafe / cmd_turn the robot-frame command before the wheel mix;
 * power_scale how much the mix was scaled down to keep every wheel within 1.
 *
 * 2026-12-06 (Shot Calibration r3589): at spot #1 (50 in, 45 deg; the robot facing 225 deg) the hold
 * "kept ringing" while odometry stayed within 0.1 in, so the chatter is in the commands, not the pose.
 * Log this next to DriveLog's wheel powers to see it.
 */
public final class PedroReport {

    public static final String HEADER = "braking,trans_err,head_err_pp,head_pwr,cmd_fwd,cmd_strafe,cmd_turn,power_scale";

    private PedroReport() {
    }

    /** The HEADER values for this loop (nulls where Pedro has nothing yet). */
    public static Object[] readings(Follower follower, Foresight algo) {
        Object[] out = new Object[8];
        try {
            if (algo != null) {
                Map<String, Object> d = algo.debugData();
                out[0] = algo.isBraking() ? 1 : 0;
                out[1] = d.get("translationalError");
                out[2] = d.get("headingError");
                out[3] = d.get("headingPower");
            }
        } catch (RuntimeException ignored) {
            // before the first update some of it is not there yet
        }
        if (follower.drivetrain instanceof Mecanum) {
            Map<String, Object> m = ((Mecanum) follower.drivetrain).debug();
            out[4] = m.get("forward");
            out[5] = m.get("strafe");
            out[6] = m.get("turn");
            out[7] = m.get("powerScale");
        }
        for (int i = 0; i < out.length; i++) {
            if (out[i] instanceof Double) {
                out[i] = Math.round((Double) out[i] * 10000.0) / 10000.0;
            }
        }
        return out;
    }
}
