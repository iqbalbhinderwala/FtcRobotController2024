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
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Auto.AutoSettings;
import org.firstinspires.ftc.teamcode.John.Hardware.Flywheel;
import org.firstinspires.ftc.teamcode.John.Hardware.Intake;
import org.firstinspires.ftc.teamcode.John.Pedro.Constants;
import org.firstinspires.ftc.teamcode.John.Pedro.DriveLog;
import org.firstinspires.ftc.teamcode.John.Pedro.OdometryWatchdog;
import org.firstinspires.ftc.teamcode.John.ShootingZone;
import org.firstinspires.ftc.teamcode.John.Util.Battery;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;
import org.firstinspires.ftc.teamcode.John.Util.HubReads;
import org.firstinspires.ftc.teamcode.John.Util.VisionLog;
import org.firstinspires.ftc.teamcode.John.Vision.HiveCamera;
import org.firstinspires.ftc.teamcode.John.Vision.TagLocalizer;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Battery Drain Test (2026-12-18): how many matches' worth of driving and shooting a battery gives before its
 * resting voltage falls from ~13 V to STOP_V (12.0 by default).
 *
 * Why not the Brake Map: it drives short bursts with long pauses, about 20 minutes per axis, on a fresh battery
 * each time, so its voltages say little about a match. A match is ~2.5 min of near-constant driving with the
 * intakes running and the flywheel spinning up for each volley, so this test repeats that load in ROUNDS
 * (ROUND_S of driving = one match) and, between rounds, stops every motor for REST_S and reads the battery
 * at rest (the median of the last REST_MEDIAN_S). The resting voltage is the one the Driver Station shows
 * before a match and the one Battery.LOW_V / CHANGE_V (13.2 / 12.8) judge, so the answer comes in the same
 * units: "after N rounds the battery rests at X V".
 *
 * Course (blue frame, the same safe area as the Drive Shake Test): John starts at C1 as in the autonomous
 * (Game Setup's alliance), drives slowly to HOME (-48, 14), then laps the strip above the HIVE (y = 44),
 * LEFT (-46, 44) to RIGHT (46, 44) and back at full speed, stopping at each end: odd laps sideways (facing -y as at C1), even laps
 * forward (turning 90 deg at LEFT first and back after), so the drive load mixes strafing, driving and
 * turning. The same fence as the Drive Shake Test cuts the power if the robot center leaves |x|, |y| <=
 * SAFE_EDGE_IN, y >= MIN_Y_IN or comes within HIVE_CLEAR_IN of a HIVE leg (under the HIVE is fine). Keep the strip above the HIVE clear.
 *
 * Load while driving: the intakes at INTAKE_POWER the whole time (no balls), and the flywheel spun up to
 * SPIN_RPM for SPINUP_S every SPINUP_EVERY_S of driving (one "volley"; with the defaults 7 a round). The
 * flywheel's start-up boost is the big current draw of a volley, so the spin-ups count more than how long
 * it stays on.
 *
 * At each rest, John drives back to HOME, every motor goes off (no hold), and after the rest the camera
 * reads the HIVE tags and resets x / y (the Drive Shake Test's camera fix), so a long run does not drift
 * into the fence. The test stops itself when a resting voltage is under STOP_V, or after MAX_MIN minutes.
 *
 * gamepad1: A start; A while driving = pause at the next rest (A again to go on; the rest before the pause is
 * still measured as usual, but the pause itself lets the battery recover, so it is logged); B stop now.
 *
 * Logs: r<run>_john_drain_<time>.csv (every loop: phase, pose, battery under load, flywheel, intakes,
 * wheel powers) and r<run>_john_drain_rest_<time>.csv (one row per rest: the answer). Telemetry shows each
 * rest and a projection of when the battery will rest at STOP_V.
 *
 * Expect a bigger drop after the first round (surface charge: ~0.5 V in the 12-18 match logs, then ~0.1 V
 * a match), so the projection uses the slope of the later rests.
 */
@Config("JohnBatteryDrain")
@TeleOp(name = "[John] Battery Drain Test", group = "JohnTest")
public class BatteryDrainTest extends LinearOpMode {

    /** The test stops once the battery rests under this. */
    public static double STOP_V = 12.0;
    public static double MAX_MIN = 40;
    /** Driving per round (one match: 30 s Auto + 2 min TeleOp). */
    public static double ROUND_S = 150;
    public static double REST_S = 20;
    /** The resting voltage = the median over the last this-many seconds of the rest. */
    public static double REST_MEDIAN_S = 5;
    /** Lanes: 0 = full speed. */
    public static double LANE_IPS = 0;
    /** To / from HOME (see the Drive Shake Test: 45 in/s keeps the swing inside the fence). */
    public static double RETURN_IPS = 45;
    public static double PATH_TIMEOUT_S = 10;
    /** After each lane: hold the end until slower than this (in/s), at most SETTLE_MAX_S. */
    public static double SETTLED_IPS = 3;
    public static double SETTLE_MAX_S = 1.5;
    public static boolean FORWARD_LAPS = true;
    public static double INTAKE_POWER = 1.0;
    public static double SPIN_RPM = 2300;
    public static double SPINUP_EVERY_S = 20;
    public static double SPINUP_S = 4;
    /** Loops under this (under load) are counted per round: brownout territory (Expansion Hub dropouts). */
    public static double SAG_V = 9.0;

    public static double SAFE_EDGE_IN = 58.0;
    public static double MIN_Y_IN = -15.0;
    public static double HIVE_CLEAR_IN = 10.6;

    public static boolean CAMERA_FIX = true;
    public static double FIX_S = 1.5;
    public static int FIX_READINGS = 30;
    public static int FIX_MIN_READINGS = 6;
    /**
     * A camera fix further than this from the odometry stops the test (2026-12-18 r4018: John drifted into the
     * blue-wall FLOWER while the odometry had him on the lane to 0.5 in).
     */
    public static double FIX_MAX_IN = 6;
    /** A camera check in the middle of every sideways lap (facing the HIVE, 44 in away). */
    public static boolean LAP_FIX = true;

    private static final double[] HOME = {-48.0, 14.0};
    // 2026-12-18 r4016: lanes to x = +-52 tripped the fence (58): Pedro ends a full-speed path ~1 in short while
    // John still moves ~45 in/s, and he coasted 7 in past the end while turning (x -57.5). Ends at +-46 and a
    // settle at the end before any turn leave 12 in.
    private static final double[] LEFT = {-46.0, 44.0};
    private static final double[] RIGHT = {46.0, 44.0};
    private static final double[] MID = {0.0, 44.0};

    private Follower follower;
    private ForesightConfig config;
    private OdometryWatchdog watchdog;
    private HubReads hubs;
    private HiveCamera camera;
    private Flywheel flywheel;
    private Intake intake;
    private CsvLog log, restLog, fixLog;
    /**
     * Every camera frame, moving or not, in the match format (r<run>_john_vision_drain_*.csv, same clock as
     * the drain log): moving frames vs the odometry at capture time, for the vision fusion's experiment 3.
     * Nothing is corrected from moving frames; corr rows are the camera fixes standing still.
     */
    private VisionLog vlog;
    private boolean red, fenced, outside, stopPressed, pauseRequested, odometryLost;
    private Pose start, home;
    private String phase = "init";
    private int round;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    // Driving load bookkeeping
    private boolean driving;          // the phase counts as match driving (lanes, turns, to / from HOME)
    private double driveS, roundDriveS;
    private int spinups, roundSpinups, laps, roundLaps;
    private boolean wasSpinning;
    private double distanceIn, roundDistanceIn;
    private Pose lastPose;
    private double roundVSum, roundVMin = Double.NaN;
    private int roundVCount, roundSagLoops;
    private double lastV = Double.NaN;

    // Rest results
    private final List<double[]> rests = new ArrayList<>();   // {t_min, rest_v, round}
    private String lastFix = "no camera fix yet";
    private String stopReason;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubs = new HubReads(hardwareMap);
        camera = new HiveCamera(hardwareMap);
        config = Constants.foresightConfig();
        follower = Constants.create(hardwareMap, config);
        watchdog = new OdometryWatchdog(hardwareMap, "drain");
        flywheel = new Flywheel(hardwareMap);
        intake = new Intake(hardwareMap);
        AutoSettings settings = AutoSettings.loadFile();
        red = settings != null && settings.alliance() == AutoSettings.Alliance.RED;
        start = AutoSettings.startPose(red ? AutoSettings.Alliance.RED : AutoSettings.Alliance.BLUE,
                AutoSettings.StartTile.C1);

        while (opModeInInit()) {
            double v = Battery.read(hardwareMap);
            telemetry.addLine("Battery Drain Test: place John at C1 as in the autonomous (" + (red ? "RED" : "BLUE")
                    + " from Game Setup). No balls. It laps the strip above the HIVE at full speed with the intakes on "
                    + "and flywheel spin-ups, and stops every " + fmt(ROUND_S) + " s of driving to read the battery "
                    + "at rest. Keep the strip above the HIVE clear; leaving the safe area cuts the power.");
            telemetry.addLine(String.format(Locale.US, "Battery now %.2f V (at rest). Stops at a rest under %.2f V or "
                    + "after %.0f min.", v, STOP_V, MAX_MIN));
            telemetry.addLine("A: start (after PLAY). A while driving: pause at the next rest. B: stop.");
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        log = new CsvLog("john_drain", "t_s,phase,round,x,y,h_deg,battery_v,driving,fly_on,fly_rpm,fly_power,"
                + "intake_power," + DriveLog.HEADER + ",loop_ms");
        restLog = new CsvLog("john_drain_rest", "round,t_min,drive_s,rest_v,drop_v,drop_from_first_v,load_v_mean,"
                + "load_v_min,sag_pct,spinups,laps,distance_in,fix,note");
        vlog = new VisionLog("drain");
        fixLog = new CsvLog("john_drain_fix", "t_s,round,lap,where,odo_x,odo_y,h_deg,cam_x,cam_y,correction_in,"
                + "readings,applied");
        follower.setPose(start);
        watchdog.poseSet();
        follower.update();
        follower.hold(start);
        flywheel.setTargetRpm(SPIN_RPM);
        gamepad1.resetEdgeDetection();
        home = at(HOME);
        lastPose = start;

        // Wait for A
        phase = "waiting";
        while (opModeIsActive() && !gamepad1.aWasPressed()) {
            if (stopPressed) {
                finish("stopped before the start");
                return;
            }
            loopOnce();
            telemetry.addLine("Press A to start.");
            telemetry.update();
        }

        try {
            run();
        } finally {
            follower.manual(DrivePowers.zero());
            flywheel.stop();
            intake.off();
        }
        finish(stopReason);
    }

    private void run() {
        // Slowly off the edge to HOME, then the first rest: the starting voltage
        phase = "to_home";
        driving = false;
        if (!follow(route(follower.pose(), home, RETURN_IPS))) return;
        fenced = true;
        if (!rest()) return;

        double maxS = MAX_MIN * 60.0;
        while (opModeIsActive()) {
            round++;
            roundDriveS = 0;
            roundSpinups = 0;
            roundLaps = 0;
            roundDistanceIn = 0;
            roundVSum = 0;
            roundVCount = 0;
            roundSagLoops = 0;
            roundVMin = Double.NaN;
            driving = true;
            phase = "to_lane";
            if (!follow(route(follower.pose(), at(LEFT), RETURN_IPS))) return;
            while (roundDriveS < ROUND_S) {
                if (!lap(FORWARD_LAPS && (laps % 2 == 1))) return;
                laps++;
                roundLaps++;
            }
            phase = "to_home";
            if (!follow(route(follower.pose(), home, RETURN_IPS))) return;
            driving = false;
            if (!rest()) return;
            double restV = rests.get(rests.size() - 1)[1];
            if (restV < STOP_V) {
                stopReason = String.format(Locale.US, "done: rested at %.2f V, under STOP_V %.2f", restV, STOP_V);
                return;
            }
            if (clock.seconds() > maxS) {
                stopReason = String.format(Locale.US, "done: MAX_MIN %.0f reached", MAX_MIN);
                return;
            }
            if (pauseRequested) {
                pauseRequested = false;
                phase = "paused";
                follower.manual(DrivePowers.zero());
                ElapsedTime paused = new ElapsedTime();
                while (opModeIsActive() && !gamepad1.aWasPressed()) {
                    if (stopPressed) {
                        stopReason = "stopped (B) while paused";
                        return;
                    }
                    loopOnce();
                }
                restLog.row(round, clock.seconds() / 60.0, driveS, null, null, null, null, null, null, null, null,
                        null, null, String.format(Locale.US, "paused %.0f s (the battery recovers a little)",
                                paused.seconds()));
                restLog.flush();
            }
        }
    }

    /** LEFT -> RIGHT -> LEFT, sideways (start heading) or forward (turned 90 deg at LEFT, and back after). */
    private boolean lap(boolean forward) {
        double h = forward ? start.heading() + Math.PI / 2.0 : start.heading();
        Pose left = withH(at(LEFT), h), right = withH(at(RIGHT), h);
        if (forward) {
            phase = "turn";
            if (!turnTo(withH(at(LEFT), h))) return false;
        }
        phase = forward ? "lane_fwd" : "lane_side";
        if (!forward && LAP_FIX) {
            // Stop in the middle, facing the HIVE: the camera checks the odometry every sideways lap
            Pose mid = withH(at(MID), h);
            if (!follow(lane(follower.pose(), mid)) || !settleAt(mid) || !cameraFix("lap")) return false;
            phase = "lane_side";
        }
        if (!follow(lane(follower.pose(), right)) || !settleAt(right)) return false;
        phase = forward ? "lane_fwd" : "lane_side";
        if (!follow(lane(follower.pose(), left)) || !settleAt(left)) return false;
        if (forward) {
            phase = "turn";
            return turnTo(at(LEFT));
        }
        return true;
    }

    /**
     * Holds the lane end until John has stopped (under SETTLED_IPS for 0.2 s, at most SETTLE_MAX_S): a
     * full-speed path ends while he is still moving.
     */
    private boolean settleAt(Pose end) {
        phase = "settle";
        follower.hold(end);
        ElapsedTime t = new ElapsedTime(), still = new ElapsedTime();
        Pose prev = follower.pose();
        ElapsedTime dt = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SETTLE_MAX_S) {
            loopOnce();
            if (halted()) return false;
            Pose p = follower.pose();
            double ips = Math.hypot(p.x() - prev.x(), p.y() - prev.y()) / Math.max(1e-3, dt.seconds());
            prev = p;
            dt.reset();
            if (ips > SETTLED_IPS) still.reset();
            if (still.seconds() > 0.2) return true;
        }
        return opModeIsActive();
    }

    /**
     * Back at HOME: every motor off for REST_S, the median of the last REST_MEDIAN_S is the resting voltage;
     * then the camera fix.
     */
    private boolean rest() {
        phase = "rest";
        follower.manual(DrivePowers.zero());
        List<double[]> readings = new ArrayList<>();   // {t s, v}
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < REST_S) {
            loopOnce();
            if (halted()) return false;
            if (!Double.isNaN(lastV)) readings.add(new double[]{t.seconds(), lastV});
        }
        if (!opModeIsActive()) return false;
        List<Double> tail = new ArrayList<>();
        for (double[] r : readings) {
            if (r[0] >= REST_S - REST_MEDIAN_S) tail.add(r[1]);
        }
        double restV = median(tail);
        double tMin = clock.seconds() / 60.0;
        Double drop = rests.isEmpty() ? null : rests.get(rests.size() - 1)[1] - restV;
        Double dropFirst = rests.isEmpty() ? null : rests.get(0)[1] - restV;
        rests.add(new double[]{tMin, restV, round});
        boolean fixOk = cameraFix("home");
        String fix = lastFix;
        restLog.row(round, tMin, driveS, restV, drop, dropFirst,
                round == 0 || roundVCount == 0 ? null : roundVSum / roundVCount,
                round == 0 ? null : roundVMin,
                round == 0 || roundVCount == 0 ? null : 100.0 * roundSagLoops / roundVCount,
                round == 0 ? null : roundSpinups, round == 0 ? null : roundLaps,
                round == 0 ? null : roundDistanceIn, fix, round == 0 ? "start" : null);
        restLog.flush();
        log.flush();
        return fixOk && opModeIsActive() && !halted();
    }

    /** True (power cut, reason set) once anything has stopped the test: fence, B, the odometry. */
    private boolean halted() {
        if (!outside && !stopPressed && !odometryLost) return false;
        if (stopReason == null) {
            stopReason = odometryLost ? "!!! STOPPED: odometry fault (" + watchdog.state() + "): the pose can't be "
                    + "trusted. Check where John is."
                    : outside ? "!!! STOPPED: John left the safe area (fence). Check where he is."
                    : "stopped (B)";
        }
        follower.manual(DrivePowers.zero());
        return true;
    }

    /**
     * Standing still, facing the HIVE: x / y from the HIVE tags (the Drive Shake Test's camera fix). False (test
     * stopped) if the camera puts John more than FIX_MAX_IN from the odometry, or the test was stopped.
     */
    private boolean cameraFix(String where) {
        if (!CAMERA_FIX || !camera.available()) {
            lastFix = camera.available() ? "off" : "NO CAMERA: " + camera.status();
            return !halted();
        }
        String was = phase;
        phase = "camera_fix";
        TagLocalizer tags = new TagLocalizer(FIX_READINGS);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < FIX_S && tags.count() < FIX_READINGS) {
            loopOnce();
            if (halted()) return false;
            HiveCamera.Frame f = camera.poll();
            if (f != null) {
                tags.add(f, follower.pose().heading());
            }
            vlog.frame(clock.seconds(), f, follower.pose(), follower.velocity(), true, true, false, false, phase);
        }
        phase = was;
        Pose before = follower.pose();
        double hDeg = Math.toDegrees(before.heading());
        if (tags.count() < FIX_MIN_READINGS) {
            lastFix = String.format(Locale.US, "%s: no tag fix (%d readings): odometry kept", where, tags.count());
            fixLog.row(clock.seconds(), round, laps, where, before.x(), before.y(), hDeg, null, null, null,
                    tags.count(), 0);
            vlog.correction(clock.seconds(), before, tags.count(), Double.NaN, Double.NaN, 0, Double.NaN,
                    Double.NaN, 0, 0, 0, "no tags (" + where + ")");
            return true;
        }
        double x = tags.x(), y = tags.y();
        double d = Math.hypot(x - before.x(), y - before.y());
        boolean apply = d <= FIX_MAX_IN;
        fixLog.row(clock.seconds(), round, laps, where, before.x(), before.y(), hDeg, x, y, d, tags.count(),
                apply ? 1 : 0);
        fixLog.flush();
        vlog.correction(clock.seconds(), before, tags.count(), x, y, 0, Double.NaN, d, apply ? x - before.x() : 0,
                apply ? y - before.y() : 0, 0, (apply ? "applied (" : "rejected (") + where + ")");
        if (!apply) {
            lastFix = String.format(Locale.US, "%s: camera (%.1f, %.1f) vs odometry (%.1f, %.1f)", where, x, y,
                    before.x(), before.y());
            stopReason = String.format(Locale.US, "!!! STOPPED: the camera puts John %.1f in from the odometry "
                    + "(over FIX_MAX_IN %.0f): %s. Check where he is.", d, FIX_MAX_IN, lastFix);
            follower.manual(DrivePowers.zero());
            return false;
        }
        Pose fixed = new Pose(x, y, before.heading());
        follower.setPose(fixed);
        watchdog.poseSet();
        lastPose = fixed;
        lastFix = String.format(Locale.US, "%s: moved %.1f in (%+.1f, %+.1f)", where, d, x - before.x(),
                y - before.y());
        return true;
    }

    private boolean follow(Path p) {
        follower.follow(p);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive()) {
            loopOnce();
            if (halted()) return false;
            if (t.seconds() > PATH_TIMEOUT_S) {
                stopReason = "!!! STOPPED: a path timed out (" + phase + ")";
                follower.manual(DrivePowers.zero());
                return false;
            }
            if (t.milliseconds() > 100 && !follower.following()) return true;
        }
        return false;
    }

    private boolean turnTo(Pose p) {
        follower.hold(p);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < 2.5) {
            loopOnce();
            if (halted()) return false;
            double err = Math.toDegrees(Math.atan2(Math.sin(follower.pose().heading() - p.heading()),
                    Math.cos(follower.pose().heading() - p.heading())));
            if (Math.abs(err) < 2.0 && t.seconds() > 0.3) return true;
        }
        return opModeIsActive();
    }

    private void loopOnce() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        hubs.clear();
        follower.update();
        if (watchdog.check(follower) != OdometryWatchdog.State.OK && fenced && !odometryLost) {
            // 2026-12-18 r4018: the Pinpoint reset (NOT_READY) at 39 in/s mid-lane; nothing to steer by
            odometryLost = true;
            follower.manual(DrivePowers.zero());
        }
        Pose p = follower.pose();
        if (vlog != null && camera.available() && !phase.equals("camera_fix")) {
            vlog.frame(clock.seconds(), camera.poll(), p, follower.velocity(), !driving || phase.equals("settle"),
                    false, false, false, phase);
        }

        // Match-like load while driving
        boolean spin = driving && (driveS % SPINUP_EVERY_S) < SPINUP_S;
        if (spin && !wasSpinning) {
            spinups++;
            roundSpinups++;
        }
        wasSpinning = spin;
        flywheel.setOn(spin);
        flywheel.update();
        double intakePower = driving ? INTAKE_POWER : 0.0;
        intake.set(intakePower);
        intake.update();
        double v = Battery.read(hardwareMap);
        lastV = v;

        if (driving) {
            driveS += dt;
            roundDriveS += dt;
            double d = Math.hypot(p.x() - lastPose.x(), p.y() - lastPose.y());
            if (d < 5) {   // not a camera fix / pose reset
                distanceIn += d;
                roundDistanceIn += d;
            }
            if (!Double.isNaN(v)) {
                roundVSum += v;
                roundVCount++;
                roundVMin = Double.isNaN(roundVMin) ? v : Math.min(roundVMin, v);
                if (v < SAG_V) roundSagLoops++;
            }
        }
        lastPose = p;

        // Fence (blue frame): no walls on the practice field
        double by = red ? -p.y() : p.y();
        boolean inHive = ShootingZone.nearHiveLeg(p.x(), p.y(), HIVE_CLEAR_IN);   // under it is fine
        if (fenced && !outside && (Math.abs(p.x()) > SAFE_EDGE_IN || Math.abs(p.y()) > SAFE_EDGE_IN
                || by < MIN_Y_IN || inHive)) {
            outside = true;
            follower.manual(DrivePowers.zero());
        }
        if (gamepad1.bWasPressed()) stopPressed = true;
        if (driving && gamepad1.aWasPressed()) pauseRequested = true;

        Object[] drv = DriveLog.readings(follower);
        Object[] row = {clock.seconds(), phase, round, p.x(), p.y(), Math.toDegrees(p.heading()), v, driving ? 1 : 0,
                flywheel.isOn() ? 1 : 0, flywheel.rpm(), flywheel.power(), intakePower,
                drv[0], drv[1], drv[2], drv[3], drv[4], drv[5], dt * 1000.0};
        log.row(row);

        if (clock.milliseconds() % 250 < 25) {
            show(v);
        }
    }

    private void show(double v) {
        telemetry.addLine(String.format(Locale.US, "Round %d, %s: %.0f / %.0f s driving; %.1f min in all; %d laps, "
                + "%d spin-ups", round, phase, roundDriveS, ROUND_S, clock.seconds() / 60.0, laps, spinups));
        telemetry.addLine(String.format(Locale.US, "Battery now %.2f V%s; %s", v,
                pauseRequested ? " (pause at the next rest)" : "", watchdog.state()));
        telemetry.addLine("Camera fix: " + lastFix);
        showRests();
        telemetry.update();
    }

    private void showRests() {
        if (rests.isEmpty()) {
            telemetry.addLine("At rest: not measured yet");
            return;
        }
        StringBuilder sb = new StringBuilder("At rest (V) by round:");
        for (double[] r : rests) {
            sb.append(String.format(Locale.US, " %d: %.2f", (int) r[2], r[1]));
        }
        telemetry.addLine(sb.toString());
        telemetry.addLine(projection());
    }

    /**
     * Rounds left until a rest under STOP_V, from the average drop per round after the first round (the first
     * round's drop is mostly surface charge).
     */
    private String projection() {
        int n = rests.size();
        if (n < 3) {
            return "Projection: after round 2";
        }
        double perRound = (rests.get(1)[1] - rests.get(n - 1)[1]) / (n - 2);
        double now = rests.get(n - 1)[1];
        if (perRound <= 0.001) {
            return String.format(Locale.US, "Projection: no drop since round 1 (%.3f V a round)", perRound);
        }
        double left = (now - STOP_V) / perRound;
        return String.format(Locale.US, "Projection: %.3f V a round after round 1 (round 1: %.2f V): ~%.1f more "
                + "rounds to %.1f V (~%.0f min)", perRound, rests.get(0)[1] - rests.get(1)[1], left, STOP_V,
                left * (ROUND_S + REST_S + 25) / 60.0);
    }

    private void finish(String reason) {
        if (log != null) log.close();
        if (fixLog != null) fixLog.close();
        if (vlog != null) vlog.close();
        if (restLog != null) {
            restLog.row(round, clock.seconds() / 60.0, driveS, null, null, null, null, null, null, spinups, laps,
                    distanceIn, null, reason);
            restLog.close();
        }
        camera.stop();
        follower.manual(DrivePowers.zero());
        while (opModeIsActive()) {
            hubs.clear();
            follower.update();
            telemetry.addLine(reason == null ? "Done." : reason);
            telemetry.addLine(String.format(Locale.US, "%d rounds, %.1f min driving, %d spin-ups, %.0f in driven",
                    round, driveS / 60.0, spinups, distanceIn));
            if (restLog != null) telemetry.addLine("Results: " + restLog.fileName());
            showRests();
            telemetry.addLine(String.format(Locale.US, "Battery now %.2f V", Battery.read(hardwareMap)));
            telemetry.update();
            sleep(250);
        }
    }

    private Path lane(Pose from, Pose to) {
        Path p = line(from, to).constant(to);
        return LANE_IPS > 0 ? p.with(config.maxVelocityConstraint.at(LANE_IPS)) : p;
    }

    /** One path along a HIVE-clear route, constant start heading. */
    private Path route(Pose from, Pose to, double ips) {
        List<double[]> pts = ShootingZone.route(from, to, red);
        Path[] legs = new Path[pts.size() - 1];
        for (int i = 0; i < legs.length; i++) {
            Pose a = new Pose(pts.get(i)[0], pts.get(i)[1], start.heading());
            Pose b = new Pose(pts.get(i + 1)[0], pts.get(i + 1)[1], start.heading());
            legs[i] = line(a, b).constant(b);
        }
        Path p = legs.length == 1 ? legs[0] : path(legs);
        return ips > 0 ? p.with(config.maxVelocityConstraint.at(ips)) : p;
    }

    private Pose at(double[] blue) {
        return red ? new Pose(-blue[0], -blue[1], start.heading()) : new Pose(blue[0], blue[1], start.heading());
    }

    private static Pose withH(Pose p, double h) {
        return new Pose(p.x(), p.y(), h);
    }

    private static double median(List<Double> v) {
        if (v.isEmpty()) return Double.NaN;
        Double[] a = v.toArray(new Double[0]);
        Arrays.sort(a);
        return a.length % 2 == 1 ? a[a.length / 2] : (a[a.length / 2 - 1] + a[a.length / 2]) / 2.0;
    }

    private static String fmt(double d) {
        return String.format(Locale.US, "%.0f", d);
    }
}
