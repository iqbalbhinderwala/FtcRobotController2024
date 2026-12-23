package org.firstinspires.ftc.teamcode.John.Util;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.John.Vision.HiveCamera;

import java.util.Locale;

/**
 * The camera's raw input and the vision correction's decisions, one CSV per run
 * (r<run>_john_vision_<phase>_<time>.csv), so a replay can show exactly what the robot thought and try
 * other ways of filtering the vision pose (2026-12-15).
 *
 * kind = tag: one row per tag of every new camera frame (frame = its number in this run; age_ms its
 *   latency; fwd_in / left_in / up_in the tag's position from the robot center, robot frame, as
 *   TagLocalizer gets it), with the robot's pose and speed at that loop, still (CellTracker.still()),
 *   used (the tracker took the frame: taken standing still) and the correction's switches.
 * kind = none: a new frame with no HIVE tag (only its number, age and the robot's state).
 * kind = corr: every time the vision correction ran (JohnTeleOp): the window it used (win_n samples,
 *   their median win_x / win_y; win_h_n headings within the reject angle and their median offset
 *   win_dh_deg from the robot's heading), err_in its distance from the pose, the step applied
 *   (step_x / step_y / step_h_deg, 0 when none) and result: applied / small (under 0.02 in and no
 *   heading step) / rejected (err over CORRECT_REJECT_IN).
 * kind = kalman: the Kalman correction (DriftKalman, JohnTeleOp.KALMAN_CORRECTION, 2026-12-20), once per
 *   step period while it runs: win_n / win_h_n the frames accepted / rejected since the last row, win_x /
 *   win_y the position it estimates now, win_dh_deg its uncertainty (one sigma, in), err_in how far the pose
 *   was from the estimate, the step applied (step_h_deg always 0) and result: applied / small / waiting (a
 *   shot running, or odometry not OK: no step) plus the filter's last frame decision.
 * kind = mount: the camera values in use (JohnCamera), written before the first frame and again
 *   whenever they change (a Dashboard edit), in result as
 *   "fwd=..;left=..;height=..;yaw=..;pitch=..;roll=..;scale=.." (2026-12-18). The tag rows' fwd / left /
 *   up came through these values, so undoing them gives the camera's raw reading and other values can
 *   be tried offline, tag by tag.
 */
public final class VisionLog {

    public static final String HEADER = "t_s,kind,frame,age_ms,id,fwd_in,left_in,up_in,x,y,h_deg,vx,vy,w_dps,"
            + "still,used,auto_correct,relocalizing,shot,win_n,win_x,win_y,win_h_n,win_dh_deg,err_in,"
            + "step_x,step_y,step_h_deg,result";

    private final CsvLog log;
    private int frames;
    /** The camera values last written (NaN: none yet). */
    private final double[] mount = {Double.NaN, 0, 0, 0, 0, 0, 0};

    public VisionLog(String phase) {
        log = new CsvLog("john_vision_" + phase, HEADER);
    }

    /** A new camera frame (null: none this loop, nothing written). */
    public void frame(double t, HiveCamera.Frame f, Pose pose, Velocity v, boolean still, boolean used,
                      boolean autoCorrect, boolean relocalizing, String shot) {
        if (f == null) {
            return;
        }
        frames++;
        writeMountIfChanged(t);
        Double x = pose == null ? null : pose.x(), y = pose == null ? null : pose.y();
        Double h = pose == null ? null : Math.toDegrees(pose.heading());
        Double vx = v == null ? null : v.vx, vy = v == null ? null : v.vy;
        Double w = v == null ? null : Math.toDegrees(v.omega);
        if (f.tags.isEmpty()) {
            log.row(t, "none", frames, f.ageMs, null, null, null, null, x, y, h, vx, vy, w,
                    still ? 1 : 0, used ? 1 : 0, autoCorrect ? 1 : 0, relocalizing ? 1 : 0, shot);
            return;
        }
        for (HiveCamera.Tag tag : f.tags) {
            log.row(t, "tag", frames, f.ageMs, tag.id, tag.forward, tag.left, tag.up, x, y, h, vx, vy, w,
                    still ? 1 : 0, used ? 1 : 0, autoCorrect ? 1 : 0, relocalizing ? 1 : 0, shot);
        }
    }

    /** One run of the vision correction (see the class comment). */
    public void correction(double t, Pose now, int n, double winX, double winY, int headings, double dhDeg,
                           double errIn, double stepX, double stepY, double stepHDeg, String result) {
        log.row(t, "corr", null, null, null, null, null, null, now.x(), now.y(), Math.toDegrees(now.heading()),
                null, null, null, null, null, 1, 0, null, n, winX, winY, headings,
                Double.isNaN(dhDeg) ? null : dhDeg, errIn, stepX, stepY, stepHDeg, result);
    }

    /** One Kalman row (see the class comment). */
    public void kalman(double t, Pose now, int accepted, int rejected, double estX, double estY, double sigmaIn,
                       double errIn, double stepX, double stepY, String result) {
        log.row(t, "kalman", null, null, null, null, null, null, now.x(), now.y(), Math.toDegrees(now.heading()),
                null, null, null, null, null, 1, 0, null, accepted, estX, estY, rejected, sigmaIn, errIn,
                stepX, stepY, 0.0, result);
    }

    /** A mount row if the camera values differ from the last ones written (7 compares per frame; formats only on a change). */
    private void writeMountIfChanged(double t) {
        double[] now = {HiveCamera.FORWARD_IN, HiveCamera.LEFT_IN, HiveCamera.HEIGHT_IN, HiveCamera.YAW_DEG,
                HiveCamera.PITCH_DEG, HiveCamera.ROLL_DEG, HiveCamera.DISTANCE_SCALE};
        if (java.util.Arrays.equals(now, mount)) {
            return;
        }
        System.arraycopy(now, 0, mount, 0, now.length);
        String m = String.format(Locale.US, "fwd=%.3f;left=%.3f;height=%.3f;yaw=%.3f;pitch=%.3f;roll=%.3f;scale=%.4f",
                now[0], now[1], now[2], now[3], now[4], now[5], now[6]);
        log.row(t, "mount", null, null, null, null, null, null, null, null, null, null, null, null,
                null, null, null, null, null, null, null, null, null, null, null, null, null, null, m);
    }

    public void close() {
        log.close();
    }
}
