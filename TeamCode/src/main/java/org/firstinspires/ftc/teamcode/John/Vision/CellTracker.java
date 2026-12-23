package org.firstinspires.ftc.teamcode.John.Vision;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayDeque;
import java.util.Locale;

/**
 * Our HIVE's up CELL: which one it is (audience or far) and where it is, from the camera. FTC field
 * coordinates.
 *
 * Only frames taken while the robot stands still are used (slower than STILL_SPEED_IPS /
 * STILL_TURN_DPS, for longer than the frame's age), so the pose the camera saw from is right.
 *  - Which CELL is up: from the tag heights (TagLocalizer.upCell); it changes after UP_CELL_FRAMES
 *    frames in a row agree. At the match start: the red audience / blue far CELL.
 *  - Where: the up CELL's tag cluster center as seen from the robot's odometry pose, averaged over
 *    the sightings of the last VISION_MAX_AGE_MS; seen from the same pose that is used to aim, a
 *    small odometry drift cancels out. Without a recent sighting: the nominal place (HiveTags).
 *  - Moving frames (MOVING_FRAMES, 2026-12-17): without a recent still sighting, frames taken on the
 *    move also place the CELL: seen from the odometry pose at the frame's capture time (the pose
 *    history, ageMs back), only while turning slower than MOVING_TURN_DPS and with the tags seen
 *    within MOVING_VIEW_DEG of face-on; the median of the last VISION_MAX_AGE_MS. They never change
 *    which CELL is up. Replay of the Interleague TeleOps (aim_moving_replay.py): 42 of 63 aims start
 *    within 1.5 deg of the final heading instead of 29, none worse; still frames win when present
 *    (the survey: 0.4" off standing still, 1.3-1.6" on the move).
 *  - Confirmed: the last time a frame agreed with the current up CELL (msSinceConfirmed()).
 *  - Tipping: the up CELL's tags measured TIP_DROP_IN lower than a baseline (its height when a
 *    volley started) in TIP_FRAMES frames in a row: the HIVE has started to tip (tipping()). Or
 *    TIP_LOST_DROP_IN lower in TIP_FRAMES frames in a row and then out of sight: the falling CELL
 *    leaves the camera's view before it is 3" down.
 *  - The HIVE state: STEADY (one CELL up, the camera keeps it current) or TIPPING (startTip(): the
 *    swing is under way, the other CELL is taken as up and the camera may not change that for
 *    TIP_SWING_MS; then STEADY again). Mid-swing the camera's up / down call is not reliable: a
 *    CELL reads up until it has dropped halfway (about 7"), while the tip alarm fires at 3".
 *
 * Seeing the tags at all: all 4 tags of a HIVE face the same way, down and toward the end that is
 * up. From the side of the up end they are easy to read; from the side of the down end they are
 * edge-on or facing away. Beside the HIVE, between its CELLS, they can be read either way.
 */
@Config("JohnCellTracker")
public class CellTracker {

    public static double STILL_SPEED_IPS = 2.0;
    public static double STILL_TURN_DPS = 10.0;
    public static double VISION_MAX_AGE_MS = 1500;
    public static int UP_CELL_FRAMES = 3;
    public static double TIP_DROP_IN = 3.0;
    public static int TIP_FRAMES = 2;
    /**
     * Tipping also when the up CELL read this much below the baseline in TIP_FRAMES frames in a row and
     * then went out of sight (no frame for HEIGHT_MAX_AGE_MS); 0 = off. 2026-12-22, r4134 (Tip Detector
     * Calibration, 6 tips): the camera lost the falling CELL 2.0-2.7" down, before TIP_DROP_IN, so the
     * 3" rule fired on none. This rule: all 4 tips by shooting, no false alarm (single-frame dips of
     * 1.5-2.2" with the HIVE still, balls hiding the tags up to 1.9 s). The 2 tips by hand were lost
     * only 1.1-1.3" down (missed).
     */
    public static double TIP_LOST_DROP_IN = 1.5;
    /**
     * How long a tip takes (TIPPING): the camera may not change the up CELL meanwhile (2026-10-31,
     * r0240: 0.06 s after the tipping alarm it switched back, and the last 2 balls went into the
     * tipping CELL).
     */
    public static double TIP_SWING_MS = 2500;

    /** STEADY: one CELL up, kept current by the camera. TIPPING: swinging over (startTip()). */
    public enum HiveState { STEADY, TIPPING }
    /** Use frames taken on the move when there is no recent still sighting (see the class notes). */
    public static boolean MOVING_FRAMES = true;
    /** Moving frames: only while turning slower than this. */
    public static double MOVING_TURN_DPS = 90.0;
    /** Moving frames: the tags' median view angle (0 = face-on) must be under this. */
    public static double MOVING_VIEW_DEG = 55.0;
    /** Moving frames: at least this many in the last VISION_MAX_AGE_MS to be used. */
    public static int MOVING_MIN_FRAMES = 3;
    /** Moving frames: added to the frame's own age when looking up the capture pose. */
    public static double MOVING_EXTRA_AGE_MS = 0.0;

    /** An up CELL height older than this is not used. */
    public static double HEIGHT_MAX_AGE_MS = 300;

    private final boolean red;
    private boolean upAudience;
    private int disagreeFrames;
    private HiveState hiveState = HiveState.STEADY;
    private double tipStartMs;
    private final ArrayDeque<double[]> sightings = new ArrayDeque<>();   // {time ms, x, y}
    private final ArrayDeque<double[]> movingSightings = new ArrayDeque<>();   // {time ms, x, y}
    private final ArrayDeque<double[]> poseHistory = new ArrayDeque<>();   // {time ms, x, y, heading}
    private static final double POSE_HISTORY_MS = 500;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime stillFor = new ElapsedTime();
    private boolean still;
    private double lastSeenMs = Double.NEGATIVE_INFINITY;
    private double lastConfirmedMs = Double.NEGATIVE_INFINITY;
    /** Where the robot was at the last camera confirmation (null: none yet). */
    private Pose lastConfirmedPose;
    private double upHeight = Double.NaN;
    private double upHeightMs = Double.NEGATIVE_INFINITY;
    private int lowFrames;
    private int sinkFrames;
    private boolean tipLost;
    private double lastCountedMs = Double.NEGATIVE_INFINITY;
    private String event;
    /**
     * HIVE tips seen this OpMode (2026-12-08): the up CELL changed because the camera saw it (tag
     * heights, UP_CELL_FRAMES) or saw the HIVE start to tip (startTip). Assumptions (setUpAudience) do
     * not count. Tips while the camera looks away are missed: a lower bound. The League Meet logs had
     * only tag IDs (no heights), and counting from those overcounted.
     */
    private int tipsSeen;

    /** For our HIVE (red or blue), starting with the match-start up CELL. */
    public CellTracker(boolean red) {
        this.red = red;
        this.upAudience = red;
    }

    /**
     * Call every loop with this loop's camera frame (or null). Returns true when the frame was
     * taken standing still (and so was used).
     */
    public boolean update(HiveCamera.Frame frame, Follower follower) {
        Velocity v = follower.velocity();
        boolean nowStill = Math.hypot(v.vx, v.vy) < STILL_SPEED_IPS && Math.abs(v.omega) < Math.toRadians(STILL_TURN_DPS);
        Pose pose = follower.pose();
        double now = clock.milliseconds();
        poseHistory.addLast(new double[]{now, pose.x(), pose.y(), pose.heading()});
        while (poseHistory.size() > 2 && now - poseHistory.peekFirst()[0] > POSE_HISTORY_MS) {
            poseHistory.removeFirst();
        }
        boolean used = update(frame, pose, nowStill);
        if (!used && frame != null && !nowStill && MOVING_FRAMES) {
            useMovingFrame(frame, Math.abs(Math.toDegrees(v.omega)));
        }
        return used;
    }

    /** A frame taken on the move: a moving sighting if it passes the gates (see the class notes). */
    private void useMovingFrame(HiveCamera.Frame frame, double turnDps) {
        if (hiveState != HiveState.STEADY || turnDps > MOVING_TURN_DPS || frame.tags.isEmpty()) {
            return;
        }
        Pose at = poseAt(clock.milliseconds() - frame.ageMs - MOVING_EXTRA_AGE_MS);
        if (at == null) {
            return;
        }
        TagLocalizer.UpCell cell = TagLocalizer.upCell(frame, at, red);
        if (cell == null || cell.tags == 0 || cell.audience != upAudience) {
            return;
        }
        if (medianViewDeg(frame, at) >= MOVING_VIEW_DEG) {
            return;
        }
        movingSightings.addLast(new double[]{clock.milliseconds(), cell.x, cell.y});
        while (movingSightings.size() > 60) {
            movingSightings.removeFirst();
        }
    }

    /** The odometry pose at time {@code t} (ms on this tracker's clock), interpolated; null if not covered. */
    private Pose poseAt(double t) {
        double[] before = null;
        for (double[] p : poseHistory) {
            if (p[0] <= t) {
                before = p;
            } else if (before == null) {
                return null;   // older than the history
            } else {
                double k = (t - before[0]) / (p[0] - before[0]);
                double dh = Math.atan2(Math.sin(p[3] - before[3]), Math.cos(p[3] - before[3]));
                return new Pose(before[1] + (p[1] - before[1]) * k, before[2] + (p[2] - before[2]) * k,
                        before[3] + dh * k);
            }
        }
        return before == null ? null : new Pose(before[1], before[2], before[3]);
    }

    /**
     * Median angle (degrees) between our HIVE's tags' faces and the line to the lens, from the
     * nominal tag places: the tags face down, tipped TILT_DEG toward the up end.
     */
    private double medianViewDeg(HiveCamera.Frame frame, Pose robot) {
        double cos = Math.cos(robot.heading()), sin = Math.sin(robot.heading());
        double lx = robot.x() + HiveCamera.FORWARD_IN * cos - HiveCamera.LEFT_IN * sin;
        double ly = robot.y() + HiveCamera.FORWARD_IN * sin + HiveCamera.LEFT_IN * cos;
        double lz = HiveCamera.HEIGHT_IN;
        double tilt = Math.toRadians(HiveTags.TILT_DEG);
        java.util.List<Double> angles = new java.util.ArrayList<>();
        for (HiveCamera.Tag tag : frame.tags) {
            if (HiveTags.red(tag.id) != red) {
                continue;
            }
            boolean audience = HiveTags.audience(tag.id);
            boolean up = audience == upAudience;
            double vx = lx - HiveTags.cellX(audience, up);
            double vy = ly - HiveTags.tagY(tag.id);
            double vz = lz - HiveTags.cellZ(up);
            double nx = (audience == up ? 1.0 : -1.0) * Math.sin(tilt);
            double nz = -Math.cos(tilt);
            double c = (vx * nx + vz * nz) / Math.sqrt(vx * vx + vy * vy + vz * vz);
            angles.add(Math.toDegrees(Math.acos(Math.max(-1.0, Math.min(1.0, c)))));
        }
        if (angles.isEmpty()) {
            return Double.POSITIVE_INFINITY;
        }
        java.util.Collections.sort(angles);
        int n = angles.size();
        return n % 2 == 1 ? angles.get(n / 2) : (angles.get(n / 2 - 1) + angles.get(n / 2)) / 2.0;
    }

    /**
     * The same with the pose and "standing still" given (e.g. without odometry: the IMU heading, and
     * still = not turning and the sticks released). Which CELL is up and the heights do not depend on
     * the pose; the sightings' positions do.
     */
    public boolean update(HiveCamera.Frame frame, Pose pose, boolean nowStill) {
        event = null;
        if (hiveState == HiveState.TIPPING && clock.milliseconds() - tipStartMs >= TIP_SWING_MS) {
            hiveState = HiveState.STEADY;
            disagreeFrames = 0;
            event = "the HIVE has tipped: the " + upCellName() + " CELL is up";
        }
        if (nowStill && !still) {
            stillFor.reset();
        }
        still = nowStill;
        if (frame == null || !still || stillFor.milliseconds() <= frame.ageMs + 30) {
            return false;
        }
        measureUpHeight(frame);
        TagLocalizer.UpCell cell = TagLocalizer.upCell(frame, pose, red);
        if (cell == null) {
            return true;
        }
        lastSeenMs = clock.milliseconds();
        if (cell.audience != upAudience) {
            if (hiveState == HiveState.TIPPING) {
                return true;   // still swinging over: the camera's up / down call is not reliable yet
            }
            if (++disagreeFrames < UP_CELL_FRAMES) {
                return true;
            }
            upAudience = cell.audience;
            sightings.clear();
            movingSightings.clear();
            disagreeFrames = 0;
            tipsSeen++;
            event = String.format(java.util.Locale.US, "HIVE tip %d seen: the camera sees the %s CELL up (tags at %.1f in)",
                    tipsSeen, upCellName(), upHeight);
        } else {
            disagreeFrames = 0;
        }
        lastConfirmedMs = clock.milliseconds();
        lastConfirmedPose = pose;
        if (cell.tags > 0) {
            sightings.addLast(new double[]{clock.milliseconds(), cell.x, cell.y});
            while (sightings.size() > 20) {
                sightings.removeFirst();
            }
        }
        return true;
    }

    /** Mean height of the current up CELL's tags in this frame (whatever their height). */
    private void measureUpHeight(HiveCamera.Frame frame) {
        double sum = 0;
        int n = 0;
        for (HiveCamera.Tag tag : frame.tags) {
            if (HiveTags.red(tag.id) == red && HiveTags.audience(tag.id) == upAudience) {
                sum += tag.up;
                n++;
            }
        }
        if (n > 0) {
            upHeight = sum / n;
            upHeightMs = clock.milliseconds();
        }
    }

    /** The up CELL's measured tag height if fresh (HEIGHT_MAX_AGE_MS), else NaN. */
    public double upHeight() {
        return clock.milliseconds() - upHeightMs <= HEIGHT_MAX_AGE_MS ? upHeight : Double.NaN;
    }

    /**
     * True once the up CELL has measured TIP_DROP_IN below {@code baseline} (an earlier upHeight())
     * in TIP_FRAMES camera frames in a row (each frame counted once, however often this is called),
     * or TIP_LOST_DROP_IN below in TIP_FRAMES frames in a row and then not seen for HEIGHT_MAX_AGE_MS:
     * the HIVE is tipping. False without a baseline; tipping(NaN) clears the count.
     */
    public boolean tipping(double baseline) {
        double h = upHeight();
        if (Double.isNaN(baseline)) {
            lowFrames = 0;
            sinkFrames = 0;
            tipLost = false;
            return false;
        }
        if (!Double.isNaN(h) && upHeightMs > lastCountedMs) {
            lastCountedMs = upHeightMs;
            lowFrames = h < baseline - TIP_DROP_IN ? lowFrames + 1 : 0;
            sinkFrames = h < baseline - TIP_LOST_DROP_IN ? sinkFrames + 1 : 0;
        }
        if (lowFrames >= TIP_FRAMES) {
            tipLost = false;
            return true;
        }
        tipLost = TIP_LOST_DROP_IN > 0 && Double.isNaN(h) && sinkFrames >= TIP_FRAMES;
        return tipLost;
    }

    /** For the log, when tipping() is true: the up CELL's tags now, or that they were lost lower. */
    public String tipNote() {
        double h = upHeight();
        return tipLost || Double.isNaN(h)
                ? String.format(Locale.US, "tags lost after %.1f in", upHeight)
                : String.format(Locale.US, "tags at %.1f in", h);
    }

    /** Low frames in a row so far (tipping()). */
    public int lowFrames() {
        return lowFrames;
    }

    /** Milliseconds since a frame agreed with the current up CELL (infinite if never). */
    public double msSinceConfirmed() {
        return clock.milliseconds() - lastConfirmedMs;
    }

    /** How far (inches) the robot is from where the camera last confirmed the up CELL (infinite: never). */
    public double inchesSinceConfirmed(Pose now) {
        return lastConfirmedPose == null ? Double.POSITIVE_INFINITY
                : Math.hypot(now.x() - lastConfirmedPose.x(), now.y() - lastConfirmedPose.y());
    }

    /**
     * Target {x, y}: the mean of the recent still sightings, else the median of the recent moving
     * ones (MOVING_FRAMES), else the up CELL's nominal place.
     */
    public double[] target() {
        double now = clock.milliseconds();
        double sx = 0, sy = 0;
        int n = 0;
        for (double[] s : sightings) {
            if (now - s[0] <= VISION_MAX_AGE_MS) {
                sx += s[1];
                sy += s[2];
                n++;
            }
        }
        if (n > 0) {
            return new double[]{sx / n, sy / n};
        }
        double[] moving = movingTarget();
        if (moving != null) {
            return moving;
        }
        return new double[]{HiveTags.cellX(upAudience, true), HiveTags.hiveY(red)};
    }

    /** Median of the recent moving sightings, or null with fewer than MOVING_MIN_FRAMES (or switched off). */
    private double[] movingTarget() {
        if (!MOVING_FRAMES) {
            return null;
        }
        double now = clock.milliseconds();
        java.util.List<Double> xs = new java.util.ArrayList<>(), ys = new java.util.ArrayList<>();
        for (double[] s : movingSightings) {
            if (now - s[0] <= VISION_MAX_AGE_MS) {
                xs.add(s[1]);
                ys.add(s[2]);
            }
        }
        if (xs.size() < Math.max(1, MOVING_MIN_FRAMES)) {
            return null;
        }
        return new double[]{median(xs), median(ys)};
    }

    private static double median(java.util.List<Double> v) {
        java.util.Collections.sort(v);
        int n = v.size();
        return n % 2 == 1 ? v.get(n / 2) : (v.get(n / 2 - 1) + v.get(n / 2)) / 2.0;
    }

    /** Moving sightings in the last VISION_MAX_AGE_MS (counted even when too few to be used). */
    public int recentMovingSightings() {
        double now = clock.milliseconds();
        int n = 0;
        for (double[] s : movingSightings) {
            if (now - s[0] <= VISION_MAX_AGE_MS) n++;
        }
        return n;
    }

    public int recentSightings() {
        double now = clock.milliseconds();
        int n = 0;
        for (double[] s : sightings) {
            if (now - s[0] <= VISION_MAX_AGE_MS) n++;
        }
        return n;
    }

    public String source() {
        int n = recentSightings();
        if (n > 0) {
            return "camera, " + n + " frames";
        }
        return movingTarget() != null ? "moving camera, " + recentMovingSightings() + " frames" : "nominal";
    }

    /** The up CELL is the audience one (else the far one). */
    public boolean upAudience() {
        return upAudience;
    }

    /** Drops the CELL sightings: their positions came from a pose that has since been corrected. */
    public void forgetSightings() {
        sightings.clear();
        movingSightings.clear();
    }

    /** Sets the up CELL by hand (or from an assumption), STEADY; the camera still corrects it. */
    public void setUpAudience(boolean audience) {
        hiveState = HiveState.STEADY;
        if (audience != upAudience) {
            sightings.clear();
            movingSightings.clear();
            upHeight = Double.NaN;
            lastConfirmedMs = Double.NEGATIVE_INFINITY;
        }
        upAudience = audience;
        disagreeFrames = 0;
        lowFrames = 0;
        sinkFrames = 0;
        tipLost = false;
    }

    /** HIVE tips seen this OpMode (a lower bound: tips while the camera looked away are missed). */
    public int tipsSeen() {
        return tipsSeen;
    }

    /** The HIVE was seen tipping: TIPPING, the {@code audience} CELL ends up, for TIP_SWING_MS. */
    public void startTip(boolean audience) {
        if (audience != upAudience) {
            tipsSeen++;
            event = String.format(java.util.Locale.US, "HIVE tip %d seen: tipping, the %s CELL comes up", tipsSeen,
                    audience ? "audience" : "far");
        }
        setUpAudience(audience);
        hiveState = HiveState.TIPPING;
        tipStartMs = clock.milliseconds();
    }

    public HiveState hiveState() {
        return hiveState;
    }

    /** For logs and telemetry: "STEADY" or "TIPPING 1.2 s". */
    public String hiveStateName() {
        return hiveState == HiveState.TIPPING
                ? String.format(Locale.US, "TIPPING %.1f s", (clock.milliseconds() - tipStartMs) / 1000.0)
                : "STEADY";
    }

    public String upCellName() {
        return upAudience ? "audience" : "far";
    }

    public boolean red() {
        return red;
    }

    /** The robot stands still (as of the last update). */
    public boolean still() {
        return still;
    }

    /** Milliseconds since a still frame last showed any tag of our HIVE (infinite if never). */
    public double msSinceSeen() {
        return clock.milliseconds() - lastSeenMs;
    }

    /** What changed in the last update() (the up CELL), or null. */
    public String event() {
        return event;
    }
}
