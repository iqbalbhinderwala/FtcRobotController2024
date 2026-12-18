package org.firstinspires.ftc.teamcode.John.Test;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.teamcode.John.Auto.AutoSettings;
import org.firstinspires.ftc.teamcode.John.Hardware.FallbackDrive;
import org.firstinspires.ftc.teamcode.John.Pedro.Constants;
import org.firstinspires.ftc.teamcode.John.Pedro.OdometryWatchdog;
import org.firstinspires.ftc.teamcode.John.Pedro.QuietHold;
import org.firstinspires.ftc.teamcode.John.ShootingZone;
import org.firstinspires.ftc.teamcode.John.Util.Battery;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;
import org.firstinspires.ftc.teamcode.John.Util.HubReads;
import org.firstinspires.ftc.teamcode.John.Util.VisionLog;
import org.firstinspires.ftc.teamcode.John.Vision.HiveCamera;
import org.firstinspires.ftc.teamcode.John.Vision.HiveTags;
import org.firstinspires.ftc.teamcode.John.Vision.TagLocalizer;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * [John] Brake Map (2026-12-17): how hard John can speed up and brake without odometry slip or
 * shake, for the TeleOp approach limit. Runs on its own (hold Y), the camera is the referee.
 *
 * Practice field, blue half, blue HIVE. Start on the blue C1 mark, as for the Auto (D6). John drives
 * around the HIVE to the CHECK spot (0, LANE_Y) facing 180 deg (the camera then looks at the HIVE
 * from beside it) and runs every trial along the lane y = LANE_Y (the A/B seam in red names), x from
 * -LANE_X_MAX to +LANE_X_MAX: forward runs facing 180 deg, strafe runs facing 90 deg.
 *
 * Every trial: a camera fix at CHECK (odometry minus camera, standing still) -> to the lane end ->
 * run toward the other end at a power -> stop in the trial's stop mode -> back to CHECK -> a camera
 * fix. The change of (odometry - camera) between the two fixes is the trial's drift; above the slip
 * threshold it slipped. The threshold comes from BASELINE_FIXES still fixes (camera noise) and the
 * CONTROL trials (a gentle run: what the trip alone costs), at least SLIP_MIN_IN.
 *
 * Per axis (AXES, dpad in INIT):
 *  1. Speed-up ladder: ACCEL_POWERS from rest, the gentlest stop (float); 2 repeats each (a 3rd when
 *     they disagree). The highest power without slip is the clean power.
 *  2. Brake ladder: from the clean power (and LOW_FRACTION of it), the stop modes STOP_LADDER from
 *     gentle to hard: float (Pedro's coast-down), brake0 (zero power, brake mode), teleop (the hold
 *     when the stick is let go), then reverse powers. 2 repeats (a 3rd when they disagree); the first
 *     mode that slips ends the ladder at that speed.
 * Safety: each run brakes early enough to stop inside the lane (GUARD: the float slide x 1.25 +
 * GUARD_IN); an overrun or leaving the lane sideways brakes hard; B stops everything.
 *
 * Logs (one run number): john_brake_map_trials (one row per trial), john_brake_map_loop (every loop:
 * pose, speeds, commands, wheel encoder speeds, IMU rates, battery), the vision log (fixes).
 * Analysis: john_v3_logs\analysis\brake_map_analysis.py.
 */
@Config("JohnBrakeMap")
@TeleOp(name = "[John] Brake Map", group = "JohnTest")
public class BrakeMap extends LinearOpMode {

    public static String AXES = "forward";
    public static double LANE_Y = 48.0;
    public static double LANE_X_MAX = 55.0;
    public static double CRUISE_IPS = 25.0;
    public static int BASELINE_FIXES = 5;
    public static int CONTROL_TRIALS = 3;
    /** A control trial every this many trials. */
    public static int CONTROL_EVERY = 10;
    public static double CONTROL_POWER_FWD = 0.3, CONTROL_POWER_STRAFE = 0.45;
    public static String ACCEL_POWERS_FWD = "0.5,0.75,1.0";
    public static String ACCEL_POWERS_STRAFE = "0.6,0.8,1.0";
    public static String STOP_LADDER = "float,brake0,teleop,0.15,0.3,0.5,0.75,1.0";
    public static boolean LOW_LEVEL = true;
    public static double LOW_FRACTION = 0.6;
    public static double SLIP_MIN_IN = 0.4;
    /** One drift this many times the threshold ends a ladder at once. */
    public static double SEVERE_FACTOR = 3.0;
    // Camera fix
    public static double SETTLE_MS = 500;
    public static double FIX_MS = 1500;
    public static int FIX_MIN_FRAMES = 10;
    // Runs
    public static double GUARD_IN = 4.0;
    public static double OVERRUN_IN = 3.0;
    public static double LANE_WIDTH_IN = 8.0;
    public static double STOP_IPS = 1.0;
    public static double STOP_TIMEOUT_S = 3.0;
    public static double REVERSE_UNTIL_IPS = 3.0;
    public static double HEADING_KP = 1.5;
    public static double MAX_TURN = 0.3;
    public static double TARGET_SPEED_FRACTION = 0.9;
    /** Coast-down (float) slide for the guard: a v + b v^2 (Brake Calibration, Pedro Constants). */
    public static double FLOAT_FWD_A = 0.211, FLOAT_FWD_B = 0.00203;
    public static double FLOAT_STRAFE_A = 0.08128, FLOAT_STRAFE_B = 0.002844;

    private static final String TRIAL_HEADER = "n,phase,axis,dir,heading_deg,drive_power,mode,v_target,v_brake,peak_ips,"
            + "t_run_s,slide_in,stop_s,x_brake,x_stop,brake_reason,aborted,fix_before_frames,fix_after_frames,"
            + "off_before_x,off_before_y,off_after_x,off_after_y,drift_in,threshold_in,slip,pauses,battery_v,note";
    private static final String LOOP_HEADER = "t_s,trial,phase,mode,x,y,h_deg,vx,vy,w_dps,cmd_fwd,cmd_strafe,cmd_turn,"
            + "whl_fl,whl_fr,whl_bl,whl_br,imu_x_dps,imu_y_dps,imu_z_dps,battery_v,pod_x,pod_y,pp_vx,pp_vy,pp_w_dps,pp_loop_us,"
            + "frame_ids";

    private Follower follower;
    private ForesightConfig foresight;
    private OdometryWatchdog watchdog;
    private HiveCamera camera;
    private HubReads hubs;
    private IMU imu;
    private DcMotorEx fl, fr, bl, br;
    private CsvLog trials, loop;
    private VisionLog vlog;
    private final ElapsedTime clock = new ElapsedTime();
    private Pose check;
    private boolean stopped;
    private String prompt = "";
    private String phaseName = "start";
    private String modeName = "";
    private int trialN;
    private boolean measuring;   // IMU + wheel speeds in the loop log
    private DrivePowers lastCmd = DrivePowers.zero();
    private double battery = Double.NaN;
    private int loops;
    private final List<String> results = new ArrayList<>();
    private final List<Double> noise = new ArrayList<>();
    private final List<Double> controls = new ArrayList<>();
    private double[] lastOff;   // odometry - camera at the last good fix
    private int lastFixFrames;
    private int trialsSinceControl;
    private int noResult;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubs = new HubReads(hardwareMap);
        foresight = Constants.foresightConfig();
        follower = Constants.create(hardwareMap, foresight);
        watchdog = new OdometryWatchdog(hardwareMap, "brake_map");
        camera = new HiveCamera(hardwareMap);
        fl = hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.frontLeftName.get());
        fr = hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.frontRightName.get());
        bl = hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.backLeftName.get());
        br = hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.backRightName.get());
        try {
            imu = hardwareMap.get(IMU.class, "imu");
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(FallbackDrive.LOGO, FallbackDrive.USB)));
        } catch (RuntimeException e) {
            imu = null;
        }
        Pose start = AutoSettings.startPose(AutoSettings.Alliance.BLUE, AutoSettings.StartTile.C1);
        check = new Pose(0.0, LANE_Y, Math.PI);
        String axesChoice = AXES.replace(" ", "");

        while (opModeInInit()) {
            hubs.clear();
            if (gamepad1.dpadUpWasPressed()) axesChoice = "forward";
            if (gamepad1.dpadLeftWasPressed() || gamepad1.dpadRightWasPressed()) axesChoice = "strafe";
            if (gamepad1.dpadDownWasPressed()) axesChoice = "forward,strafe";
            HiveCamera.Frame f = camera.poll();
            telemetry.addLine("BRAKE MAP (no balls). Practice field, blue half, blue HIVE.");
            telemetry.addLine("Place John on the blue C1 start mark, as for the Auto (D6).");
            telemetry.addLine(String.format(Locale.US, "He drives to (0, %.0f) beside the HIVE; runs along y = %.0f, x -%.0f..%.0f: keep it clear.",
                    LANE_Y, LANE_Y, LANE_X_MAX, LANE_X_MAX));
            telemetry.addLine("Axes: " + axesChoice.toUpperCase(Locale.US) + "   (dpad: up forward, left/right strafe, down both)");
            telemetry.addLine("Camera: " + (f == null ? "no new frame" : f.ids()) + "   " + camera.status());
            telemetry.addLine(Battery.text(Battery.read(hardwareMap)));
            telemetry.addLine("Hold Y = John moves (let go: he stops). B = stop.");
            telemetry.update();
        }
        if (isStopRequested()) {
            camera.stop();
            watchdog.close();
            return;
        }
        int run = CsvLog.nextRunNumber();
        trials = new CsvLog("john_brake_map_trials", TRIAL_HEADER);
        loop = new CsvLog("john_brake_map_loop", LOOP_HEADER);
        vlog = new VisionLog("brake_map");
        trials.row(0, "setup", axesChoice, null, null, null, null, null, null, null, null, null, null, null, null, null,
                null, null, null, null, null, null, null, null, null, null, null, Battery.read(hardwareMap),
                String.format(Locale.US, "lane y %.1f x +-%.1f; ladder %s; accel fwd %s strafe %s; low %b x %.2f; slip min %.2f",
                        LANE_Y, LANE_X_MAX, STOP_LADDER, ACCEL_POWERS_FWD, ACCEL_POWERS_STRAFE, LOW_LEVEL, LOW_FRACTION, SLIP_MIN_IN));
        trials.flush();

        follower.setPose(start);
        watchdog.poseSet();
        follower.update();
        follower.hold(start);
        gamepad1.resetEdgeDetection();
        clock.reset();
        try {
            runMap(axesChoice.split(","));
        } finally {
            Constants.drivetrainConfig.manualBrakeMode.set(true);
        }
        follower.hold(follower.pose());
        String files = trials.fileName();
        trials.close();
        loop.close();
        vlog.close();
        watchdog.close();
        camera.stop();
        while (opModeIsActive()) {
            hubs.clear();
            follower.update();
            telemetry.addLine((stopped ? "STOPPED: " + prompt : "DONE") + "  (run " + run + ")");
            telemetry.addLine("Trials: " + files);
            for (String r : results) telemetry.addLine(r);
            telemetry.update();
        }
    }

    // ---- The plan -------------------------------------------------------------------------------

    private void runMap(String[] axes) {
        phaseName = "to check";
        if (!driveTo(check)) return;
        // Baseline: camera noise standing still
        phaseName = "baseline";
        List<double[]> offs = new ArrayList<>();
        for (int i = 0; i < BASELINE_FIXES && opModeIsActive() && !stopped; i++) {
            double[] off = fix();
            if (off != null) offs.add(off);
            follower.hold(check);
        }
        if (stopped || !opModeIsActive()) return;
        if (offs.size() < 2) {
            fail("the camera gives no fix at the check spot (HIVE in view? tags?)");
            return;
        }
        double mx = median(col(offs, 0)), my = median(col(offs, 1));
        for (double[] o : offs) noise.add(Math.hypot(o[0] - mx, o[1] - my));
        lastOff = offs.get(offs.size() - 1);
        results.add(String.format(Locale.US, "Camera noise at rest: median %.2f in (%d fixes)", median(noise), offs.size()));

        for (String a : axes) {
            boolean strafe = a.trim().equals("strafe");
            String axis = strafe ? "strafe" : "forward";
            if (controls.isEmpty() || strafe) {
                for (int i = 0; i < CONTROL_TRIALS && ok(); i++) {
                    control(strafe);
                }
            }
            // 1. Speed-up ladder
            double clean = Double.NaN;
            double peakAtClean = Double.NaN;
            for (double p : parse(strafe ? ACCEL_POWERS_STRAFE : ACCEL_POWERS_FWD)) {
                if (!ok()) return;
                Outcome o = repeated("accel", strafe, p, "float", Double.NaN);
                if (o == null) return;
                if (o.slips) {
                    results.add(String.format(Locale.US, "%s speed-up: slips at power %.2f", axis, p));
                    break;
                }
                clean = p;
                peakAtClean = o.peak;
            }
            if (Double.isNaN(clean)) {
                results.add(axis + ": slips already at the lowest power; no brake ladder");
                continue;
            }
            results.add(String.format(Locale.US, "%s speed-up: clean up to power %.2f (%.0f in/s)", axis, clean, peakAtClean));
            // 2. Brake ladder, at the clean power and a lower one
            double[][] levels = LOW_LEVEL
                    ? new double[][]{{clean, peakAtClean * TARGET_SPEED_FRACTION}, {clean * LOW_FRACTION, peakAtClean * LOW_FRACTION}}
                    : new double[][]{{clean, peakAtClean * TARGET_SPEED_FRACTION}};
            for (double[] level : levels) {
                String last = "none";
                for (String mode : STOP_LADDER.split(",")) {
                    if (!ok()) return;
                    Outcome o = repeated("brake", strafe, level[0], mode.trim(), level[1]);
                    if (o == null) return;
                    if (o.slips) {
                        results.add(String.format(Locale.US, "%s brake from %.0f in/s: clean up to %s, slips at %s",
                                axis, level[1], last, mode.trim()));
                        last = null;
                        break;
                    }
                    last = mode.trim();
                }
                if (last != null) {
                    results.add(String.format(Locale.US, "%s brake from %.0f in/s: clean through %s", axis, level[1], last));
                }
            }
            if (ok()) control(strafe);
        }
        phaseName = "done";
        if (ok()) driveTo(check);
    }

    private static final class Outcome {
        boolean slips;
        double peak;
    }

    /** 2 trials (a 3rd when they disagree; one severe slip decides at once). Null when stopped. */
    private Outcome repeated(String phase, boolean strafe, double power, String mode, double vTarget) {
        int slips = 0, cleans = 0;
        List<Double> peaks = new ArrayList<>();
        while (slips < 2 && cleans < 2) {
            if (trialsSinceControl >= CONTROL_EVERY) {
                if (!control(strafe)) return null;
            }
            double[] r = trial(phase, strafe, power, mode, vTarget);
            if (r == null) return null;
            if (Double.isNaN(r[0])) continue;   // aborted / no fix: again
            peaks.add(r[1]);
            if (r[0] > threshold() * SEVERE_FACTOR) {
                slips = 2;
            } else if (r[0] > threshold()) {
                slips++;
            } else {
                cleans++;
            }
        }
        Outcome o = new Outcome();
        o.slips = slips >= 2;
        o.peak = median(peaks);
        return o;
    }

    private boolean control(boolean strafe) {
        double[] r = trial("control", strafe, strafe ? CONTROL_POWER_STRAFE : CONTROL_POWER_FWD, "float", Double.NaN);
        if (r == null) return false;
        if (!Double.isNaN(r[0])) controls.add(r[0]);
        trialsSinceControl = 0;
        return true;
    }

    /** Slip threshold: camera noise and the control trials' drift, at least SLIP_MIN_IN. */
    private double threshold() {
        double base = noise.isEmpty() ? 0.0 : 3.0 * median(noise);
        if (controls.size() >= 2) {
            double m = median(controls);
            List<Double> dev = new ArrayList<>();
            for (double c : controls) dev.add(Math.abs(c - m));
            base = Math.max(base, m + 3.0 * Math.max(median(dev), median(noise)));
        }
        return Math.max(SLIP_MIN_IN, base);
    }

    // ---- One trial ------------------------------------------------------------------------------

    /**
     * Fix (the last one) -> lane end -> run -> stop -> back -> fix. Returns {drift (NaN: no result),
     * peak speed} or null when stopped.
     */
    private double[] trial(String phase, boolean strafe, double power, String mode, double vTarget) {
        trialN++;
        trialsSinceControl++;
        phaseName = phase;
        modeName = mode;
        int dir = trialN % 2 == 0 ? 1 : -1;   // run toward +x or -x
        double heading = strafe ? Math.PI / 2 : Math.PI;
        Pose begin = new Pose(-dir * LANE_X_MAX, LANE_Y, heading);
        double[] before = lastOff;
        int beforeFrames = lastFixFrames;
        if (!driveTo(begin)) return null;
        if (!settle(heading)) return null;
        double bat = Battery.read(hardwareMap);
        battery = bat;
        RunResult rr = run(strafe, dir, heading, power, mode, vTarget);
        if (rr == null) return null;
        phaseName = phase + " back";
        if (!driveTo(new Pose(check.x(), check.y(), heading))) return null;
        if (!driveTo(check)) return null;
        double[] after = fix();   // also after an aborted run: the next trial starts from this fix
        if (!ok()) return null;
        double drift = rr.aborted || before == null || after == null ? Double.NaN
                : Math.hypot(after[0] - before[0], after[1] - before[1]);
        noResult = Double.isNaN(drift) ? noResult + 1 : 0;
        if (noResult >= 3) {
            fail("3 trials in a row without a result (camera fix / aborted runs)");
            return null;
        }
        if (after != null) {
            lastOff = after;
        }
        boolean slip = !Double.isNaN(drift) && drift > threshold();
        trials.row(trialN, phase, strafe ? "strafe" : "forward", dir, Math.toDegrees(heading), power, mode,
                Double.isNaN(vTarget) ? null : vTarget, rr.vBrake, rr.peak, rr.tRun, rr.slide, rr.tStop, rr.xBrake, rr.xStop,
                rr.reason, rr.aborted, beforeFrames, after == null ? 0 : lastFixFrames,
                before == null ? null : before[0], before == null ? null : before[1],
                after == null ? null : after[0], after == null ? null : after[1],
                Double.isNaN(drift) ? null : drift, threshold(), slip, watchdog.pauses(), bat, rr.note);
        trials.flush();
        prompt = String.format(Locale.US, "trial %d %s %s p%.2f %s: %.0f in/s, slide %.1f in, drift %s (limit %.2f)%s",
                trialN, phase, strafe ? "strafe" : "fwd", power, mode, rr.vBrake, rr.slide,
                Double.isNaN(drift) ? "?" : String.format(Locale.US, "%.2f", drift), threshold(), slip ? " SLIP" : "");
        return new double[]{rr.aborted ? Double.NaN : drift, rr.peak};
    }

    private static final class RunResult {
        double vBrake, peak, tRun, slide, tStop, xBrake, xStop;
        String reason = "", note = "";
        boolean aborted;
    }

    /** Accelerate along the lane at {@code power}, then stop in {@code mode}. Null when stopped. */
    private RunResult run(boolean strafe, int dir, double heading, double power, String mode, double vTarget) {
        RunResult rr = new RunResult();
        measuring = true;
        double ux = dir;   // field direction of the run (+-x)
        // Robot-frame command for the field direction
        double fwd = ux * Math.cos(heading), str = -ux * Math.sin(heading);
        ElapsedTime t = new ElapsedTime();
        // Drive
        phaseName = phaseName + " run";
        while (true) {
            if (!loopOnce()) { measuring = false; return null; }
            if (!gamepad1.y) {
                rr.aborted = true;
                rr.note = "Y let go during the run";
                break;
            }
            Pose p = follower.pose();
            Velocity v = follower.velocity();
            double along = v.vx * ux;
            rr.peak = Math.max(rr.peak, along);
            double room = (LANE_X_MAX - p.x() * ux);
            double guard = 1.25 * floatSlide(along, strafe) + GUARD_IN;
            if (room <= guard) { rr.reason = "guard"; break; }
            if (!Double.isNaN(vTarget) && along >= vTarget) { rr.reason = "speed"; break; }
            if (Math.abs(p.y() - LANE_Y) > LANE_WIDTH_IN) { rr.aborted = true; rr.note = "left the lane"; break; }
            if (t.seconds() > 6.0) { rr.reason = "time"; break; }
            command(new DrivePowers(power * fwd, power * str, 0.0), heading);
        }
        rr.tRun = t.seconds();
        Pose atBrake = follower.pose();
        rr.xBrake = atBrake.x();
        rr.vBrake = follower.velocity().vx * ux;
        // Stop
        String m = rr.aborted ? "teleop" : mode;
        modeName = m;
        phaseName = phaseName.replace(" run", " stop");
        t.reset();
        ElapsedTime slow = new ElapsedTime();
        boolean holding = false;
        if (m.equals("float")) Constants.drivetrainConfig.manualBrakeMode.set(false);
        while (true) {
            if (!loopOnce()) { Constants.drivetrainConfig.manualBrakeMode.set(true); measuring = false; return null; }
            Pose p = follower.pose();
            Velocity v = follower.velocity();
            double along = v.vx * ux;
            double speed = Math.hypot(v.vx, v.vy);
            if (speed > STOP_IPS) slow.reset();
            if (slow.milliseconds() > 100 || t.seconds() > STOP_TIMEOUT_S) break;
            boolean overrun = (p.x() * ux) > LANE_X_MAX + OVERRUN_IN || Math.abs(p.y() - LANE_Y) > LANE_WIDTH_IN;
            if (overrun && !rr.note.contains("overrun")) {
                rr.note = (rr.note.isEmpty() ? "" : rr.note + "; ") + "overrun: hard brake";
                m = "0.6";
                Constants.drivetrainConfig.manualBrakeMode.set(true);
            }
            switch (m) {
                case "float":
                    command(new DrivePowers(-0.001 * Math.signum(fwd), -0.001 * Math.signum(str), 0.0), heading);
                    break;
                case "brake0":
                    command(DrivePowers.zero(), heading);
                    break;
                case "teleop":
                    if (!holding) {
                        QuietHold.driveOrHold(follower, DrivePowers.zero());
                        holding = true;
                    } else {
                        QuietHold.driveOrHold(follower, DrivePowers.zero());
                    }
                    lastCmd = DrivePowers.zero();
                    break;
                default: {
                    double bp = Double.parseDouble(m);
                    if (along > REVERSE_UNTIL_IPS) {
                        command(new DrivePowers(-bp * fwd, -bp * str, 0.0), heading);
                    } else {
                        command(DrivePowers.zero(), heading);
                    }
                }
            }
        }
        Constants.drivetrainConfig.manualBrakeMode.set(true);
        Pose end = follower.pose();
        rr.tStop = t.seconds();
        rr.xStop = end.x();
        rr.slide = (end.x() - atBrake.x()) * ux;
        follower.hold(end);
        measuring = false;
        return rr;
    }

    /** Robot-frame translation plus the heading hold, as a manual command. */
    private void command(DrivePowers translation, double heading) {
        DrivePowers locked = ManualDrive.headingLock(follower, Controller.proportional(HEADING_KP), translation, heading);
        double turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, locked.turn()));
        lastCmd = new DrivePowers(translation.forward(), translation.strafe(), turn);
        follower.manual(lastCmd);
    }

    private static double floatSlide(double v, boolean strafe) {
        v = Math.max(0.0, v);
        return strafe ? FLOAT_STRAFE_A * v + FLOAT_STRAFE_B * v * v : FLOAT_FWD_A * v + FLOAT_FWD_B * v * v;
    }

    // ---- Camera fix -----------------------------------------------------------------------------

    /** Standing still at the held pose: {odometry x - camera x, odometry y - camera y}, or null. */
    private double[] fix() {
        String was = phaseName;
        phaseName = was + " fix";
        follower.hold(follower.pose());
        ElapsedTime still = new ElapsedTime();
        ElapsedTime total = new ElapsedTime();
        while (still.milliseconds() < SETTLE_MS) {
            if (!loopOnce()) return null;
            Velocity v = follower.velocity();
            if (Math.hypot(v.vx, v.vy) > 0.5 || Math.abs(Math.toDegrees(v.omega)) > 2) still.reset();
            if (total.seconds() > 5) break;
        }
        for (int attempt = 0; attempt < 2; attempt++) {
            List<double[]> offs = new ArrayList<>();
            ElapsedTime t = new ElapsedTime();
            while (t.milliseconds() < FIX_MS * (attempt + 1)) {
                Pose p = follower.pose();
                HiveCamera.Frame f = camera.last();
                if (!loopOnceFrame()) return null;
                HiveCamera.Frame nf = lastFrame;
                if (nf == null || nf == f) continue;
                List<Double> xs = new ArrayList<>(), ys = new ArrayList<>();
                for (HiveCamera.Tag tag : nf.tags) {
                    if (HiveTags.red(tag.id)) continue;   // the blue HIVE only (practice field)
                    double[] r = TagLocalizer.robotPosition(tag, p.heading());
                    xs.add(r[0]);
                    ys.add(r[1]);
                }
                if (!xs.isEmpty()) {
                    offs.add(new double[]{p.x() - median(xs), p.y() - median(ys)});
                }
            }
            if (offs.size() >= FIX_MIN_FRAMES) {
                lastFixFrames = offs.size();
                phaseName = was;
                return new double[]{median(col(offs, 0)), median(col(offs, 1))};
            }
        }
        lastFixFrames = 0;
        phaseName = was;
        return null;
    }

    // ---- Driving --------------------------------------------------------------------------------

    /** Route around the HIVE (blue side) to {@code target} at CRUISE_IPS, only while Y is held. */
    private boolean driveTo(Pose target) {
        if (dist(follower.pose(), target) < 1.0
                && Math.abs(wrap(follower.pose().heading() - target.heading())) < Math.toRadians(3)) {
            return true;
        }
        boolean active = false;
        ElapsedTime t = new ElapsedTime();
        while (true) {
            if (!loopOnce()) return false;
            if (!gamepad1.y) {
                if (active) {
                    follower.hold(follower.pose());
                    active = false;
                }
                prompt = "HOLD Y to drive";
                continue;
            }
            if (!active) {
                follower.follow(route(follower.pose(), target));
                active = true;
                t.reset();
            }
            if (t.milliseconds() > 150 && !follower.following()) {
                follower.hold(target);
                return settle(target.heading());
            }
            if (t.seconds() > 30) return fail("drive timeout");
        }
    }

    /** Hold here at {@code heading} until turned and still. */
    private boolean settle(double heading) {
        Pose p = follower.pose();
        follower.hold(new Pose(p.x(), p.y(), heading));
        ElapsedTime still = new ElapsedTime();
        ElapsedTime total = new ElapsedTime();
        while (still.milliseconds() < 300) {
            if (!loopOnce()) return false;
            Velocity v = follower.velocity();
            boolean turned = Math.abs(wrap(follower.pose().heading() - heading)) < Math.toRadians(2);
            if (!turned || Math.hypot(v.vx, v.vy) > 0.5 || Math.abs(Math.toDegrees(v.omega)) > 3) still.reset();
            if (total.seconds() > 4) break;
        }
        return true;
    }

    private Path route(Pose from, Pose to) {
        List<double[]> pts = ShootingZone.route(from, to, false);
        Path[] legs = new Path[pts.size() - 1];
        for (int i = 0; i < legs.length; i++) {
            Pose a = new Pose(pts.get(i)[0], pts.get(i)[1], to.heading());
            Pose b = new Pose(pts.get(i + 1)[0], pts.get(i + 1)[1], to.heading());
            legs[i] = line(a, b).constant(b);
        }
        Path p = legs.length == 1 ? legs[0] : path(legs);
        return p.with(foresight.maxVelocityConstraint.at(CRUISE_IPS));
    }

    // ---- Loop -----------------------------------------------------------------------------------

    private HiveCamera.Frame lastFrame;

    private boolean loopOnceFrame() {
        return loopOnce();
    }

    /** One loop: follower, watchdog, camera, logs, telemetry. False when stopped. */
    private boolean loopOnce() {
        hubs.clear();
        follower.update();
        watchdog.check(follower);
        HiveCamera.Frame f = camera.poll();
        lastFrame = f;
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        loops++;
        if (loops % 25 == 0) battery = Battery.read(hardwareMap);
        Double ix = null, iy = null, iz = null, wfl = null, wfr = null, wbl = null, wbr = null;
        if (measuring) {
            if (imu != null) {
                AngularVelocity av = imu.getRobotAngularVelocity(AngleUnit.DEGREES);
                ix = (double) av.xRotationRate;
                iy = (double) av.yRotationRate;
                iz = (double) av.zRotationRate;
            }
            wfl = fl.getVelocity();
            wfr = fr.getVelocity();
            wbl = bl.getVelocity();
            wbr = br.getVelocity();
        }
        boolean still = Math.hypot(v.vx, v.vy) < 0.5 && Math.abs(Math.toDegrees(v.omega)) < 2;
        if (vlog != null) {
            vlog.frame(clock.seconds(), f, p, v, still, phaseName.endsWith("fix"), false, false, "t" + trialN + " " + phaseName);
        }
        if (loop != null) {
            Object[] pods = watchdog.podReadings();
            loop.row(clock.seconds(), trialN, phaseName, modeName, p.x(), p.y(), Math.toDegrees(p.heading()), v.vx, v.vy,
                    Math.toDegrees(v.omega), lastCmd.forward(), lastCmd.strafe(), lastCmd.turn(), wfl, wfr, wbl, wbr,
                    ix, iy, iz, battery, pods[0], pods[1], pods[2], pods[3], pods[4], pods[5], f == null ? null : f.ids());
        }
        telemetry.addLine(String.format(Locale.US, "BRAKE MAP  trial %d  %s  %s", trialN, phaseName, modeName));
        telemetry.addLine(">> " + prompt);
        telemetry.addLine(String.format(Locale.US, "Pose (%.1f, %.1f) %.0f deg, %.0f in/s; %s; slip limit %.2f in",
                p.x(), p.y(), Math.toDegrees(p.heading()), Math.hypot(v.vx, v.vy), watchdog.state(), threshold()));
        for (String r : results) telemetry.addLine(r);
        telemetry.addLine("Hold Y = move, B = stop");
        telemetry.update();
        if (gamepad1.bWasPressed()) {
            stopped = true;
            prompt = "B pressed";
            follower.hold(p);
            return false;
        }
        if (!watchdog.ok()) {
            return fail("odometry: " + watchdog.reason());
        }
        return opModeIsActive();
    }

    private boolean ok() {
        return opModeIsActive() && !stopped;
    }

    private boolean fail(String why) {
        follower.manual(DrivePowers.zero());
        prompt = "STOPPED: " + why;
        stopped = true;
        return false;
    }

    // ---- Helpers --------------------------------------------------------------------------------

    private static double[] parse(String list) {
        String[] parts = list.split(",");
        double[] out = new double[parts.length];
        for (int i = 0; i < parts.length; i++) out[i] = Double.parseDouble(parts[i].trim());
        return out;
    }

    private static List<Double> col(List<double[]> rows, int i) {
        List<Double> out = new ArrayList<>();
        for (double[] r : rows) out.add(r[i]);
        return out;
    }

    private static double median(List<Double> v) {
        if (v.isEmpty()) return Double.NaN;
        List<Double> s = new ArrayList<>(v);
        Collections.sort(s);
        int n = s.size();
        return n % 2 == 1 ? s.get(n / 2) : (s.get(n / 2 - 1) + s.get(n / 2)) / 2.0;
    }

    private static double dist(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }

    private static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }
}
