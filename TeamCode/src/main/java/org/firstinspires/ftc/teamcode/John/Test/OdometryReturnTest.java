package org.firstinspires.ftc.teamcode.John.Test;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Auto.AutoSettings;
import org.firstinspires.ftc.teamcode.John.Pedro.Constants;
import org.firstinspires.ftc.teamcode.John.Pedro.DriveLog;
import org.firstinspires.ftc.teamcode.John.Pedro.OdometryWatchdog;
import org.firstinspires.ftc.teamcode.John.ShootingZone;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;
import org.firstinspires.ftc.teamcode.John.Util.HubReads;
import org.firstinspires.ftc.teamcode.John.Vision.HiveCamera;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Odometry Return Test (drivetrain rethink doc; no balls): which maneuvers make the odometry slip.
 *
 * John starts at C1 like the autonomous (Game Setup's alliance and C1; camera on the HIVE). Standing
 * there, the camera's view of the HIVE tags is the reference. Then, MANEUVERS x REPEATS times: a
 * maneuver on our half of the field (around the HIVE by ShootingZone.route, never through it), the drive
 * back to where the odometry thinks the start is, a short settle, and MEASURE_MS of camera frames. The
 * tags' positions (robot frame, averaged per tag) are matched to the reference ones (a 2D rigid fit over
 * all tags seen in both, at least 2): that gives where John really is relative to the start, in x, y and
 * heading. The odometry's own pose is compared with it: the difference is the slip so far; what it grew
 * by during one maneuver is that maneuver's slip.
 *
 * The camera is only compared with itself from the same spot, so its angle / calibration errors cancel
 * (the HIVE must not move or tip: no balls). BASELINE_MEASURES standing still first show how precise
 * this is. Every loop logs the pose, the raw pods, the Pinpoint velocities and the wheel powers.
 *
 * Maneuvers (blue coordinates, mirrored for red): wall run (out along the wall and back) at 20 / 40 in/s
 * and full speed; diagonal into the field at full speed; the autonomous legs (GARDEN, look spot, park,
 * at full speed); two spins in place; a hard brake straight and one sideways (full power then zero
 * power with the motors braking).
 *
 * gamepad1: A start / pause between maneuvers, B stop. Logs: r<run>_john_odo_return_<time>.csv (every
 * loop), r<run>_john_odo_return_results_<time>.csv (one row per measurement).
 */
@Config("JohnOdometryReturn")
@TeleOp(name = "[John] Odometry Return Test", group = "JohnTest")
public class OdometryReturnTest extends LinearOpMode {

    public static String MANEUVERS = "wall20,wall40,wallfull,diagonal,autolegs,spin,brake,strafebrake";
    public static int REPEATS = 3;
    public static int BASELINE_MEASURES = 3;
    public static double MEASURE_MS = 2000;
    public static double SETTLE_MS = 600;
    public static double RETURN_IPS = 30;
    public static double PATH_TIMEOUT_S = 10;
    public static double BRAKE_POWER = 0.8;
    public static double BRAKE_DRIVE_MS = 450;
    public static double STRAFE_POWER = 0.7;
    public static double STRAFE_DRIVE_MS = 350;
    /** A measurement needs a tag in at least this share of its frames. */
    public static double MIN_TAG_SHARE = 0.5;

    // Blue-side waypoints (FTC field coordinates; red = reflected through the field center)
    private static final double[] WALL_END = {-62.4, 48.0};
    private static final double[] DIAGONAL = {-40.0, 40.0};
    private static final double[] GARDEN = {-58.0, 56.0};
    private static final double[] LOOK = {-56.0, 36.0};
    private static final double[] PARK = {23.7, 59.5};

    private Follower follower;
    private ForesightConfig foresight;
    private OdometryWatchdog watchdog;
    private HiveCamera camera;
    private HubReads hubs;
    private CsvLog log;
    private boolean red;
    private Pose start;
    private String maneuver = "init";
    private String phase = "init";
    private final ElapsedTime clock = new ElapsedTime();

    /** A measurement: John relative to the start (start's robot frame: x forward, y left, heading). */
    private static final class Measure {
        double camX, camY, camH, odoX, odoY, odoH;
        int tags;
        boolean ok;
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubs = new HubReads(hardwareMap);
        foresight = Constants.foresightConfig();
        follower = Constants.create(hardwareMap, foresight);
        watchdog = new OdometryWatchdog(hardwareMap, "odo_return");
        camera = new HiveCamera(hardwareMap);
        AutoSettings settings = AutoSettings.loadFile();
        red = settings != null && settings.alliance() == AutoSettings.Alliance.RED;
        start = AutoSettings.startPose(red ? AutoSettings.Alliance.RED : AutoSettings.Alliance.BLUE,
                AutoSettings.StartTile.C1);

        while (opModeInInit()) {
            hubs.clear();
            HiveCamera.Frame f = camera.poll();
            telemetry.addLine("Odometry Return Test: place John at C1 as in the autonomous (" + (red ? "RED" : "BLUE")
                    + " from Game Setup), camera on the HIVE. No balls; the HIVE must not move.");
            telemetry.addLine("Tags now: " + (f == null ? "(no new frame)" : f.ids()) + "  " + camera.status());
            telemetry.addLine("A start / pause between maneuvers, B stop.");
            telemetry.update();
        }
        if (isStopRequested()) {
            camera.stop();
            return;
        }
        log = new CsvLog("john_odo_return", "t_s,maneuver,phase,x,y,h_deg,pod_x,pod_y,pp_vx,pp_vy,pp_w_dps,pp_loop_us,"
                + DriveLog.HEADER + ",tags");
        CsvLog results = new CsvLog("john_odo_return_results", "n,maneuver,repeat,tags,cam_x,cam_y,cam_h_deg,odo_x,odo_y,"
                + "odo_h_deg,slip_x,slip_y,slip_h_deg,added_x,added_y,added_h_deg,ok");
        follower.setPose(start);
        watchdog.poseSet();
        follower.update();
        follower.hold(start);
        gamepad1.resetEdgeDetection();

        // Reference: where the tags are from the start
        phase = "reference";
        Map<Integer, double[]> reference = tagAverage();
        if (reference.size() < 2) {
            telemetry.addLine("Fewer than 2 HIVE tags seen at the start (" + reference.size() + "): cannot measure. "
                    + "Check the camera / lighting (dark field: the dim pipeline).");
            telemetry.update();
            finish(results);
            sleepWhileActive();
            return;
        }

        Map<String, double[]> added = new LinkedHashMap<>();   // per maneuver: sum |x|, |y|, |h|, count
        double[] lastSlip = {0, 0, 0};
        int n = 0;
        List<String[]> plan = new ArrayList<>();
        for (int b = 1; b <= BASELINE_MEASURES; b++) {
            plan.add(new String[]{"baseline", String.valueOf(b)});
        }
        for (int r = 1; r <= REPEATS; r++) {
            for (String m : MANEUVERS.split(",")) {
                plan.add(new String[]{m.trim(), String.valueOf(r)});
            }
        }
        boolean running = false;
        for (String[] step : plan) {
            // Pause between maneuvers
            while (opModeIsActive() && !running) {
                hubs.clear();
                if (gamepad1.aWasPressed()) running = true;
                if (gamepad1.bWasPressed()) break;
                follower.update();
                watchdog.check(follower);
                telemetry.addLine("Paused before " + step[0] + " #" + step[1] + ". A: go, B: stop.");
                showSummary(added);
                telemetry.update();
            }
            if (!opModeIsActive() || !running) break;
            maneuver = step[0];
            boolean done = runManeuver(step[0]) && driveBack();
            if (!done || !opModeIsActive()) {
                follower.manual(DrivePowers.zero());
                break;
            }
            phase = "settle";
            hold(SETTLE_MS);
            phase = "measure";
            Measure m = measure(reference);
            n++;
            double sx = m.camX - m.odoX, sy = m.camY - m.odoY, sh = wrapDeg(m.camH - m.odoH);
            double ax = sx - lastSlip[0], ay = sy - lastSlip[1], ah = wrapDeg(sh - lastSlip[2]);
            if (m.ok) {
                lastSlip = new double[]{sx, sy, sh};
                double[] a = added.computeIfAbsent(step[0], k -> new double[4]);
                a[0] += Math.abs(ax);
                a[1] += Math.abs(ay);
                a[2] += Math.abs(ah);
                a[3]++;
            }
            results.row(n, step[0], step[1], m.tags, m.camX, m.camY, m.camH, m.odoX, m.odoY, m.odoH,
                    m.ok ? sx : null, m.ok ? sy : null, m.ok ? sh : null, m.ok ? ax : null, m.ok ? ay : null,
                    m.ok ? ah : null, m.ok ? 1 : 0);
            results.flush();
            if (gamepad1.aWasPressed()) running = false;   // pause after this one
        }
        finish(results);
        while (opModeIsActive()) {
            hubs.clear();
            follower.update();
            telemetry.addLine("Done. Results: " + results.fileName());
            showSummary(added);
            telemetry.update();
        }
    }

    // ---- Maneuvers ------------------------------------------------------------------------------

    private boolean runManeuver(String name) {
        phase = "maneuver";
        Pose here = follower.pose();
        switch (name) {
            case "baseline":
                return true;
            case "wall20":
                return follow(route(here, at(WALL_END), 20)) && follow(route(follower.pose(), start, 20));
            case "wall40":
                return follow(route(here, at(WALL_END), 40)) && follow(route(follower.pose(), start, 40));
            case "wallfull":
                return follow(route(here, at(WALL_END), 0)) && follow(route(follower.pose(), start, 0));
            case "diagonal":
                return follow(route(here, at(DIAGONAL), 0)) && follow(route(follower.pose(), start, 0));
            case "autolegs":
                return follow(route(here, at(GARDEN), 0)) && follow(route(follower.pose(), at(LOOK), 0))
                        && follow(route(follower.pose(), at(PARK), 0));
            case "spin":
                for (int k = 1; k <= 8 && opModeIsActive(); k++) {
                    Pose p = new Pose(start.x(), start.y(), start.heading() + k * Math.PI / 2.0);
                    if (!holdUntil(p, 2.0)) return false;
                }
                return true;
            case "brake":
                // Backward = along the wall toward our half (forward points out of it at C1)
                return punch(new DrivePowers(-BRAKE_POWER, 0.0, 0.0), BRAKE_DRIVE_MS);
            case "strafebrake":
                // Left = into the field, away from the wall
                return punch(new DrivePowers(0.0, STRAFE_POWER, 0.0), STRAFE_DRIVE_MS);
            default:
                return true;
        }
    }

    /** Back to where the odometry thinks the start is, at RETURN_IPS, then hold it. */
    private boolean driveBack() {
        phase = "return";
        Pose here = follower.pose();
        boolean ok = Math.hypot(here.x() - start.x(), here.y() - start.y()) < 1.0
                || follow(route(here, start, RETURN_IPS));   // already there (baseline, wall runs, spins)
        follower.hold(start);
        return ok;
    }

    /** Full power for ms, then zero power with the motors braking; settles before the return. */
    private boolean punch(DrivePowers powers, double ms) {
        Mecanum drive = follower.drivetrain instanceof Mecanum ? (Mecanum) follower.drivetrain : null;
        if (drive != null) drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < ms) {
            loopOnce();
            follower.manual(powers);
        }
        follower.manual(DrivePowers.zero());
        t.reset();
        while (opModeIsActive() && t.milliseconds() < 600) {
            loopOnce();
        }
        if (drive != null) drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return opModeIsActive() && watchdog.ok();
    }

    private boolean follow(Path p) {
        follower.follow(p);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive()) {
            loopOnce();
            if (gamepad1.bWasPressed() || !watchdog.ok() || t.seconds() > PATH_TIMEOUT_S) {
                follower.manual(DrivePowers.zero());
                return false;
            }
            if (t.milliseconds() > 100 && !follower.following()) return true;
        }
        return false;
    }

    private boolean holdUntil(Pose p, double maxS) {
        follower.hold(p);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < maxS) {
            loopOnce();
            if (Math.abs(wrapDeg(Math.toDegrees(follower.pose().heading() - p.heading()))) < 3.0 && t.seconds() > 0.3) {
                return true;
            }
        }
        return opModeIsActive();
    }

    private void hold(double ms) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < ms) {
            loopOnce();
        }
    }

    /** One path along a HIVE-clear route, constant start heading (the camera ends up facing the HIVE). */
    private Path route(Pose from, Pose to, double ips) {
        List<double[]> pts = ShootingZone.route(from, to, red);
        Path[] legs = new Path[pts.size() - 1];
        for (int i = 0; i < legs.length; i++) {
            Pose a = new Pose(pts.get(i)[0], pts.get(i)[1], start.heading());
            Pose b = new Pose(pts.get(i + 1)[0], pts.get(i + 1)[1], start.heading());
            legs[i] = line(a, b).constant(b);
        }
        Path p = legs.length == 1 ? legs[0] : path(legs);
        return ips > 0 ? p.with(foresight.maxVelocityConstraint.at(ips)) : p;
    }

    /** A blue-side point on our side (reflected for red), at the start heading. */
    private Pose at(double[] blue) {
        return red ? new Pose(-blue[0], -blue[1], start.heading()) : new Pose(blue[0], blue[1], start.heading());
    }

    // ---- Measuring ------------------------------------------------------------------------------

    /** Each HIVE tag's average position (robot frame) over MEASURE_MS, tags seen in enough frames. */
    private Map<Integer, double[]> tagAverage() {
        Map<Integer, double[]> sum = new HashMap<>();
        int frames = 0;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < MEASURE_MS) {
            HiveCamera.Frame f = loopOnce();
            if (f == null) continue;
            frames++;
            for (HiveCamera.Tag tag : f.tags) {
                double[] s = sum.computeIfAbsent(tag.id, k -> new double[3]);
                s[0] += tag.forward;
                s[1] += tag.left;
                s[2]++;
            }
        }
        Map<Integer, double[]> avg = new HashMap<>();
        for (Map.Entry<Integer, double[]> e : sum.entrySet()) {
            double[] s = e.getValue();
            if (frames > 0 && s[2] >= MIN_TAG_SHARE * frames) {
                avg.put(e.getKey(), new double[]{s[0] / s[2], s[1] / s[2]});
            }
        }
        return avg;
    }

    /**
     * Where John is relative to the start: a 2D rigid fit of now's tag positions onto the reference
     * ones (tags are fixed in the field), and the odometry's pose in the same frame.
     */
    private Measure measure(Map<Integer, double[]> reference) {
        Map<Integer, double[]> now = tagAverage();
        Measure m = new Measure();
        List<double[]> ref = new ArrayList<>(), cur = new ArrayList<>();
        for (Map.Entry<Integer, double[]> e : now.entrySet()) {
            double[] r = reference.get(e.getKey());
            if (r != null) {
                ref.add(r);
                cur.add(e.getValue());
            }
        }
        m.tags = ref.size();
        Pose p = follower.pose();
        double dx = p.x() - start.x(), dy = p.y() - start.y(), c = Math.cos(-start.heading()), s = Math.sin(-start.heading());
        m.odoX = dx * c - dy * s;
        m.odoY = dx * s + dy * c;
        m.odoH = wrapDeg(Math.toDegrees(p.heading() - start.heading()));
        if (m.tags < 2) {
            return m;
        }
        double rcx = 0, rcy = 0, ccx = 0, ccy = 0;
        for (int i = 0; i < m.tags; i++) {
            rcx += ref.get(i)[0];
            rcy += ref.get(i)[1];
            ccx += cur.get(i)[0];
            ccy += cur.get(i)[1];
        }
        rcx /= m.tags;
        rcy /= m.tags;
        ccx /= m.tags;
        ccy /= m.tags;
        double sxx = 0, sxy = 0;   // rotation that takes the current tag positions onto the reference ones
        for (int i = 0; i < m.tags; i++) {
            double ax = cur.get(i)[0] - ccx, ay = cur.get(i)[1] - ccy;
            double bx = ref.get(i)[0] - rcx, by = ref.get(i)[1] - rcy;
            sxx += ax * bx + ay * by;
            sxy += ax * by - ay * bx;
        }
        double th = Math.atan2(sxy, sxx);
        // John now, in the start's robot frame: rotation th, origin at ref centroid - R(th) * current centroid
        m.camH = Math.toDegrees(th);
        m.camX = rcx - (Math.cos(th) * ccx - Math.sin(th) * ccy);
        m.camY = rcy - (Math.sin(th) * ccx + Math.cos(th) * ccy);
        m.ok = true;
        return m;
    }

    // ---- Loop -----------------------------------------------------------------------------------

    private HiveCamera.Frame loopOnce() {
        hubs.clear();
        follower.update();
        watchdog.check(follower);
        HiveCamera.Frame f = camera.poll();
        Pose p = follower.pose();
        Object[] pods = watchdog.podReadings();
        Object[] drv = DriveLog.readings(follower);
        log.row(clock.seconds(), maneuver, phase, p.x(), p.y(), Math.toDegrees(p.heading()), pods[0], pods[1], pods[2],
                pods[3], pods[4], pods[5], drv[0], drv[1], drv[2], drv[3], drv[4], drv[5], f == null ? null : f.ids());
        if (clock.milliseconds() % 250 < 25) {
            telemetry.addLine(String.format(Locale.US, "%s: %s", maneuver, phase));
            telemetry.addLine(String.format(Locale.US, "Pose (%.1f, %.1f) %.0f deg; %s", p.x(), p.y(),
                    Math.toDegrees(p.heading()), watchdog.state()));
            telemetry.update();
        }
        return f;
    }

    private void showSummary(Map<String, double[]> added) {
        telemetry.addLine("maneuver: added slip per run |x| |y| in, |h| deg (n)");
        for (Map.Entry<String, double[]> e : added.entrySet()) {
            double[] a = e.getValue();
            telemetry.addLine(String.format(Locale.US, "%s: %.2f %.2f %.2f (%d)", e.getKey(), a[0] / a[3], a[1] / a[3],
                    a[2] / a[3], (int) a[3]));
        }
    }

    private void finish(CsvLog results) {
        follower.manual(DrivePowers.zero());
        results.close();
        log.close();
        watchdog.close();
        camera.stop();
    }

    private void sleepWhileActive() {
        while (opModeIsActive()) {
            idle();
        }
    }

    private static double wrapDeg(double d) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(d)), Math.cos(Math.toRadians(d))));
    }
}
