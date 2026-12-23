package org.firstinspires.ftc.teamcode.John.Vision;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Iterator;
import java.util.List;

/**
 * The vision correction as a small Kalman filter on the odometry's drift (2026-12-20; F4 in VISION_FUSION.md,
 * a port of john_v3_logs/analysis/fusion_runner.py f4). Best offline on both recorded days: arrival error
 * 0.31 / 0.89 in (median / 90%, 12-17) and 0.50 / 1.51 in (12-18, full field), vs 0.62 / 1.75 and 1.73 / 3.67
 * for the window-median correction, and it is barely pulled by bad readings.
 *
 * State: the drift (dx, dy) = where the camera says John is minus the raw odometry (the pose without the
 * corrections applied so far), with one variance P for both. Position only: the heading is never changed.
 *  - P grows with how far the odometry moved: K_DIST per inch driven, K_TURN per degree turned, K_TIME per s.
 *  - Each camera frame is one measurement: the median over its tags of the robot position they imply, seen
 *    from the pose at CAPTURE time (now minus the frame's age; the Limelight is 60-80 ms behind), so frames
 *    taken while driving count as well as still ones. Its noise grows with range, speed and turn rate
 *    (SIG_*). Moving frames only while turning under TURN_MAX_DPS and with the tags under VIEW_MAX_DEG
 *    from face-on.
 *  - Tags more than HEIGHT_GATE_IN off both CELL heights are dropped (caught mid-tip), and frames are
 *    ignored while a HIVE is DISTURBED (its up CELL's height wobbles: someone at it, a tip, a push).
 *  - A frame whose disagreement is beyond GATE times its expected variance (P plus ONE frame's noise) is
 *    rejected. The weight of an accepted frame uses its noise times CORR_FRAMES, since consecutive frames
 *    share their error. (12-18: the outlier test with the inflated noise let a 12 in burst through while
 *    driving fast.)
 *  - A consistent disagreement (RECOVER_MIN_FRAMES rejected frames within RECOVER_SPREAD_IN of each other
 *    over RECOVER_S) is trusted again only after John drove RECOVER_DRIVE_IN or turned RECOVER_TURN_DEG
 *    (standing still the odometry cannot drift, so a jump then is the HIVE, not John).
 *  - The pose follows the estimate in steps of at most APPLY_MAX_IN every APPLY_PERIOD_MS (step(), the caller
 *    keeps the period).
 *
 * Use: reset() when the correction starts (from a fresh pose); update() every loop while it runs, with
 * the loop's pose and the camera frame (null when none); step() when a step may be applied (the caller moves
 * the pose by it, and must, since the filter counts it as applied).
 */
@Config("JohnDriftKalman")
public class DriftKalman {

    /** One frame's position noise (in): SIG0 + per inch of range, per in/s of speed, per deg/s of turning. */
    public static double SIG0 = 0.35;
    public static double SIG_PER_IN = 0.008;
    public static double SIG_PER_IPS = 0.03;
    public static double SIG_PER_DPS = 0.01;
    /** Consecutive frames share their error: an accepted frame weighs as 1 / (noise^2 * CORR_FRAMES). */
    public static double CORR_FRAMES = 6.0;
    public static double TURN_MAX_DPS = 90.0;
    public static double VIEW_MAX_DEG = 55.0;
    /** Drift variance growth (in^2) per inch driven, per degree turned, per second. */
    public static double K_DIST = 0.009;
    public static double K_TURN = 0.0005;
    public static double K_TIME = 0.0002;
    /** Variance at the start (in^2): 3 in. */
    public static double P0 = 9.0;
    /** Rejected when (disagreement^2 / (P + one frame's noise^2)) is over this. */
    public static double GATE = 9.0;
    public static double RECOVER_S = 2.0;
    public static int RECOVER_MIN_FRAMES = 10;
    public static double RECOVER_SPREAD_IN = 2.0;
    public static double RECOVER_DRIVE_IN = 12.0;
    public static double RECOVER_TURN_DEG = 45.0;
    public static double APPLY_MAX_IN = 0.5;
    public static double APPLY_PERIOD_MS = 300.0;
    /** A step under this is not applied. */
    public static double APPLY_MIN_IN = 0.02;
    public static double HEIGHT_GATE_IN = 3.0;
    /** HIVE disturbed: its up CELL's height spans more than STILL / MOVE in within WIN_S; held HOLD_S after. */
    public static double DISTURBED_WIN_S = 0.5;
    public static double DISTURBED_STILL_IN = 2.5;
    public static double DISTURBED_MOVE_IN = 3.5;
    public static double DISTURBED_HOLD_S = 1.0;
    /** A tag counts toward its HIVE's up-CELL height when within this of the up height. */
    public static double DISTURBED_NEAR_UP_IN = 4.0;

    private static final double HISTORY_S = 1.0;

    private double ox, oy;          // estimated drift (camera - raw odometry)
    private double ax, ay;          // corrections applied so far (pose = raw odometry + applied)
    private double p = P0;
    private double lastT = Double.NaN, prevRawX, prevRawY, prevH;
    private double movedIn, turnedDeg;   // since the last accepted frame
    private double rejectSinceS = Double.NaN;
    private final List<double[]> rejected = new ArrayList<>();   // {t, zx, zy}
    private final ArrayDeque<double[]> history = new ArrayDeque<>();   // {t, x, y, h, ax, ay}
    private final List<List<double[]>> upHeights = new ArrayList<>();   // per HIVE: {t, height}
    private double disturbedUntilS = -1e9;
    private int acceptedCount, rejectedCount, recoveries;
    private String lastResult = "";

    public DriftKalman() {
        upHeights.add(new ArrayList<>());
        upHeights.add(new ArrayList<>());
    }

    /** Start over from the current pose (drift 0, variance P0). */
    public void reset() {
        ox = oy = ax = ay = 0.0;
        p = P0;
        lastT = Double.NaN;
        movedIn = turnedDeg = 0.0;
        rejectSinceS = Double.NaN;
        rejected.clear();
        history.clear();
        upHeights.get(0).clear();
        upHeights.get(1).clear();
        disturbedUntilS = -1e9;
        acceptedCount = rejectedCount = 0;
        lastResult = "reset";
    }

    /**
     * One loop: {@code pose} the pose now (with the corrections applied), {@code vel} the follower's velocity,
     * {@code still} CellTracker.still(), {@code frame} the new camera frame or null.
     */
    public void update(double tS, Pose pose, Velocity vel, boolean still, HiveCamera.Frame frame) {
        if (pose == null) {
            return;
        }
        double rawX = pose.x() - ax, rawY = pose.y() - ay, h = pose.heading();
        if (!Double.isNaN(lastT)) {   // process noise: how far the odometry itself moved
            double ds = Math.hypot(rawX - prevRawX, rawY - prevRawY);
            double dh = Math.abs(Math.toDegrees(normalize(h - prevH)));
            p += K_DIST * ds + K_TURN * dh + K_TIME * Math.max(0.0, tS - lastT);
            movedIn += ds;
            turnedDeg += dh;
        }
        lastT = tS;
        prevRawX = rawX;
        prevRawY = rawY;
        prevH = h;
        history.addLast(new double[]{tS, pose.x(), pose.y(), h, ax, ay});
        while (history.size() > 2 && tS - history.peekFirst()[0] > HISTORY_S) {
            history.removeFirst();
        }
        if (frame == null || frame.tags.isEmpty()) {
            return;
        }
        double v = vel == null ? 0.0 : Math.hypot(vel.vx, vel.vy);
        double w = vel == null ? 0.0 : Math.abs(Math.toDegrees(vel.omega));
        boolean disturbed = updateDisturbed(tS, frame, still);

        // The frame against the pose when it was taken
        double[] cap = poseAt(tS - frame.ageMs / 1000.0);
        List<Double> xs = new ArrayList<>(), ys = new ArrayList<>(), dists = new ArrayList<>(), views = new ArrayList<>();
        double zUp = HiveTags.cellZ(true), zDown = HiveTags.cellZ(false);
        for (HiveCamera.Tag tag : frame.tags) {
            if (Math.min(Math.abs(tag.up - zUp), Math.abs(tag.up - zDown)) > HEIGHT_GATE_IN) {
                continue;   // mid-tip
            }
            double[] xy = TagLocalizer.robotPosition(tag, cap[2]);
            xs.add(xy[0]);
            ys.add(xy[1]);
            dists.add(Math.hypot(tag.forward, tag.left));
            views.add(viewAngleDeg(tag, cap[0], cap[1], cap[2]));
        }
        if (xs.isEmpty() || disturbed) {
            lastResult = disturbed ? "HIVE disturbed" : "tags mid-tip";
            return;
        }
        boolean okMove = w < TURN_MAX_DPS && median(views) < VIEW_MAX_DEG;
        if (!(still || okMove)) {
            lastResult = "moving frame not used";
            return;
        }
        double sig = SIG0 + SIG_PER_IN * median(dists) + SIG_PER_IPS * v + SIG_PER_DPS * w;
        // The drift this frame measures, against the raw odometry at capture
        double zx = median(xs) - cap[0] + cap[3], zy = median(ys) - cap[1] + cap[4];
        double ex = zx - ox, ey = zy - oy;
        if ((ex * ex + ey * ey) / (p + sig * sig) > GATE) {
            rejectedCount++;
            lastResult = String.format(java.util.Locale.US, "rejected (%.1f in off)", Math.hypot(ex, ey));
            rejected.add(new double[]{tS, zx, zy});
            if (Double.isNaN(rejectSinceS)) {
                rejectSinceS = tS;
            }
            Iterator<double[]> it = rejected.iterator();
            while (it.hasNext()) {
                if (tS - it.next()[0] > RECOVER_S) {
                    it.remove();
                }
            }
            if (tS - rejectSinceS >= RECOVER_S && rejected.size() >= RECOVER_MIN_FRAMES && consistent()
                    && (movedIn >= RECOVER_DRIVE_IN || turnedDeg >= RECOVER_TURN_DEG)) {
                p = P0;   // trust the camera again: the next frames pull the estimate there
                rejectSinceS = Double.NaN;
                rejected.clear();
                recoveries++;
                lastResult = "re-trusting the camera";
            }
            return;
        }
        rejectSinceS = Double.NaN;
        rejected.clear();
        movedIn = turnedDeg = 0.0;
        double r = sig * sig * CORR_FRAMES;
        double k = p / (p + r);
        ox += k * ex;
        oy += k * ey;
        p *= 1.0 - k;
        acceptedCount++;
        lastResult = "accepted";
    }

    /**
     * The step to apply now ({dx, dy}; the caller moves the pose by it, calling this at most every
     * APPLY_PERIOD_MS), or null when under APPLY_MIN_IN: at most APPLY_MAX_IN toward the estimate.
     */
    public double[] step() {
        double ex = ox - ax, ey = oy - ay, m = Math.hypot(ex, ey);
        if (m < APPLY_MIN_IN) {
            return null;
        }
        double k = Math.min(1.0, APPLY_MAX_IN / m);
        double[] s = {ex * k, ey * k};
        ax += s[0];
        ay += s[1];
        return s;
    }

    /** The position the filter estimates for a robot at {@code pose} now: {x, y}. */
    public double[] estimate(Pose pose) {
        return new double[]{pose.x() + ox - ax, pose.y() + oy - ay};
    }

    /** How far the pose still is from the estimate (in). */
    public double remainingIn() {
        return Math.hypot(ox - ax, oy - ay);
    }

    /** The estimate's uncertainty, one sigma (in). */
    public double sigmaIn() {
        return Math.sqrt(Math.max(0.0, p));
    }

    /** Frames accepted / rejected since the last call, then zeroed (for the log). */
    public int[] takeCounts() {
        int[] c = {acceptedCount, rejectedCount};
        acceptedCount = rejectedCount = 0;
        return c;
    }

    public int recoveries() {
        return recoveries;
    }

    public String lastResult() {
        return lastResult;
    }

    // ---- helpers -----------------------------------------------------------------------------------------

    private boolean consistent() {
        double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
        for (double[] r : rejected) {
            minX = Math.min(minX, r[1]);
            maxX = Math.max(maxX, r[1]);
            minY = Math.min(minY, r[2]);
            maxY = Math.max(maxY, r[2]);
        }
        return maxX - minX < RECOVER_SPREAD_IN && maxY - minY < RECOVER_SPREAD_IN;
    }

    /** Per HIVE, the up CELL's height (median of its tags near the up height) over DISTURBED_WIN_S. */
    private boolean updateDisturbed(double tS, HiveCamera.Frame frame, boolean still) {
        double zUp = HiveTags.cellZ(true);
        for (int hive = 0; hive < 2; hive++) {
            boolean red = hive == 0;
            List<Double> hs = new ArrayList<>();
            for (HiveCamera.Tag tag : frame.tags) {
                if (HiveTags.red(tag.id) == red && Math.abs(tag.up - zUp) < DISTURBED_NEAR_UP_IN) {
                    hs.add(tag.up);
                }
            }
            List<double[]> hist = upHeights.get(hive);
            if (!hs.isEmpty()) {
                hist.add(new double[]{tS, median(hs)});
            }
            Iterator<double[]> it = hist.iterator();
            while (it.hasNext()) {
                if (tS - it.next()[0] > DISTURBED_WIN_S) {
                    it.remove();
                }
            }
            if (hist.size() >= 4) {
                double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
                for (double[] e : hist) {
                    lo = Math.min(lo, e[1]);
                    hi = Math.max(hi, e[1]);
                }
                if (hi - lo > (still ? DISTURBED_STILL_IN : DISTURBED_MOVE_IN)) {
                    disturbedUntilS = tS + DISTURBED_HOLD_S;
                }
            }
        }
        return tS <= disturbedUntilS;
    }

    /** The logged pose at time t (interpolated): {x, y, heading, appliedX, appliedY}. */
    private double[] poseAt(double t) {
        double[] prev = null;
        for (double[] e : history) {
            if (e[0] >= t) {
                if (prev == null) {
                    return new double[]{e[1], e[2], e[3], e[4], e[5]};
                }
                double f = (t - prev[0]) / Math.max(1e-9, e[0] - prev[0]);
                return new double[]{prev[1] + (e[1] - prev[1]) * f, prev[2] + (e[2] - prev[2]) * f,
                        prev[3] + normalize(e[3] - prev[3]) * f, prev[4], prev[5]};
            }
            prev = e;
        }
        double[] e = history.peekLast();
        return new double[]{e[1], e[2], e[3], e[4], e[5]};
    }

    /** Degrees between the tag's face normal and the tag -> lens line (0 = face-on). */
    private static double viewAngleDeg(HiveCamera.Tag tag, double x, double y, double h) {
        boolean audience = HiveTags.audience(tag.id), up = HiveTags.isUp(tag.up);
        double tx = HiveTags.cellX(audience, up), ty = HiveTags.tagY(tag.id), tz = HiveTags.cellZ(up);
        double lx = x + HiveCamera.FORWARD_IN * Math.cos(h) - HiveCamera.LEFT_IN * Math.sin(h);
        double ly = y + HiveCamera.FORWARD_IN * Math.sin(h) + HiveCamera.LEFT_IN * Math.cos(h);
        double lz = HiveCamera.HEIGHT_IN;
        double tilt = Math.toRadians(HiveTags.TILT_DEG), s = audience ? 1.0 : -1.0;
        double nx = (up ? s : -s) * Math.sin(tilt), nz = -Math.cos(tilt);
        double vx = lx - tx, vy = ly - ty, vz = lz - tz, len = Math.sqrt(vx * vx + vy * vy + vz * vz);
        double c = (vx * nx + vz * nz) / Math.max(1e-9, len);
        return Math.toDegrees(Math.acos(Math.max(-1.0, Math.min(1.0, c))));
    }

    private static double median(List<Double> v) {
        List<Double> s = new ArrayList<>(v);
        Collections.sort(s);
        int n = s.size();
        return n % 2 == 1 ? s.get(n / 2) : (s.get(n / 2 - 1) + s.get(n / 2)) / 2.0;
    }

    private static double normalize(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }
}
