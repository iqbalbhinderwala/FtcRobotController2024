package org.firstinspires.ftc.teamcode.John.Test;

import static com.pedropathing.utils.Utils.quadraticFit;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Pedro.Constants;
import org.firstinspires.ftc.teamcode.John.Pedro.JohnTuning;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * [John] Velocity Calibration (2026-12-18): the Foresight values we still had only from Pedro's tuner
 * (v2, 2026-11-13), measured our way: top speed (maxAchievableForward / StrafeVelocity), natural
 * deceleration (naturalForward / StrafeDeceleration), the coast / brake feedforward (coast kV,
 * brake kV), and the heading braking coefficients (JohnTuning HEADING_BRAKE_A / B). Process and the
 * differences from the tuner: John/JOHN_DRIVE_TUNING.md.
 *
 * One axis per run (dpad in INIT: up forward, left / right strafe, down turn), on a fresh battery.
 *
 * Forward / strafe: each trial starts from rest at a power from POWERS, the heading held at the start
 * heading, alternately away from the start (cut once DISTANCE_IN out) and back (cut once within
 * RETURN_IN of it), like Brake Calibration. At the cut the power goes to the tuner's brake (motors
 * floating, a tiny power against the motion) and John coasts until slower than STOPPED_IPS. From one
 * trial:
 *   - its speed at the power: the tuner's (mean of the last 10 loops) and ours (mean over the last
 *     STEADY_WINDOW_S, with a check that it had stopped rising: under STEADY_RISE_PCT over the window);
 *   - the time constant tau of the speed-up (the tuner's fit of ln(K - v) between 10 and 80 % of K);
 *   - the deceleration of the coast: the tuner's (speed lost / time down to DECEL_END_IPS) and a
 *     least-squares slope between 90 % and 10 % of the cut speed (less sensitive to speed noise);
 *   - the slide from the cut: the same coast-down Brake Calibration fits, so every trial also
 *     cross-checks the braking coefficients.
 * At the end: top speed (full-power trials), coast kV (the tuner's: power / speed at the trial nearest
 * 0.4; also a fit power = kS + kV v over the steady trials), brake kV (BRAKE_KV_FACTOR x coast kV, as
 * the tuner), natural deceleration at DECEL_REF_IPS (a line through the trials' deceleration vs cut
 * speed; the tuner measures one coast from min(30, 0.8 top speed)), and the braking fit.
 *
 * Turn: spins in place for SPIN_S at each of TURN_POWERS, alternately counter-clockwise and clockwise,
 * then floats (a tiny power against the spin) until slower than TURN_STOPPED_DPS; the heading slide vs
 * the spin rate at the cut gives the heading braking coefficients (radians, the tuner's fit), plus the
 * top turn rate and the turn time constant / deceleration for reference.
 *
 * Stall rescue (as Brake Calibration): still slower than STALL_IPS (turn: STALL_DPS) STALL_MS into a
 * trial, the power rises by RESCUE_STEP every RESCUE_MS. The trial row keeps both powers.
 * Safety: the drive stops (motors braking) and the run ends if John drifts more than CROSS_MAX_IN off
 * the axis, turns more than HEADING_MAX_DEG on a forward / strafe trial, or leaves the stretch from
 * FENCE_BEHIND_IN behind the start to DISTANCE_IN + FENCE_AHEAD_IN ahead. B aborts.
 *
 * Room (forward / strafe): from about 25 in behind the start to DISTANCE_IN + 25 ahead (the full-speed
 * forward slide is up to ~26 in, strafe ~10): with DISTANCE_IN 50, ~100 in. Practice field: the y = 44
 * strip above the blue HIVE runs 104 in along x (Drive Shake Test), so start ~25 in from its -x end,
 * facing +x (forward) or with the shooter side toward +x (strafe).
 *
 * Logs (/sdcard/FIRST/john_v3_logs/), sharing one run number: r<run>_john_velocity_cal (one row per
 * trial and the results; turn rows in radians) and r<run>_john_velocity_cal_samples (every loop).
 */
@Config("JohnVelocityCalibration")
@TeleOp(name = "[John] Velocity Calibration", group = "JohnTest")
public class VelocityCalibration extends LinearOpMode {

    /** Starting choice (the dpad in INIT changes it): "forward", "strafe" or "turn". */
    public static String AXIS = "forward";
    /** Forward / strafe trial powers: two at full power (top speed, both directions), then lower. */
    public static String POWERS = "1.0,1.0,0.8,0.6,0.4,0.25";
    /** Turn trial powers (the tuner: 12 from 1.0 to 0.2, more at the high end). */
    public static String TURN_POWERS = "1.0,0.92,0.84,0.76,0.68,0.6,0.5,0.4,0.3,0.2";
    public static double DISTANCE_IN = 50;
    public static double RETURN_IN = 0;
    public static double SPIN_S = 2.0;
    /** A forward / strafe trial is cut after this long even if it has not reached its mark. */
    public static double MAX_DRIVE_S = 4.0;
    public static double STEADY_WINDOW_S = 0.3;
    public static double STEADY_RISE_PCT = 3.0;
    public static double STOPPED_IPS = 0.25;
    public static double DECEL_END_IPS = 1.0;
    public static double TURN_STOPPED_DPS = 3.0;
    public static double DECEL_REF_IPS = 30;
    public static double MAX_COAST_S = 7.0;
    public static double IDLE_S = 1.0;
    /** The tuner's braking command: a tiny power against the motion. */
    public static double BRAKING_POWER = 0.001;
    /** The tuner's brake kV = this x coast kV. */
    public static double BRAKE_KV_FACTOR = 0.85;
    // Stall rescue
    public static double STALL_IPS = 3.0;
    public static double STALL_DPS = 20.0;
    public static double STALL_MS = 400;
    public static double RESCUE_STEP = 0.05;
    public static double RESCUE_MS = 200;
    // Safety
    public static double CROSS_MAX_IN = 12;
    public static double HEADING_MAX_DEG = 25;
    public static double FENCE_BEHIND_IN = 45;
    public static double FENCE_AHEAD_IN = 45;

    private static final String TRIAL_HEADER = "t_s,axis,trial,direction,power_set,power_used,rescued,battery_v,"
            + "v_tuner,v_steady,rise_pct,steady,tau_s,v_cut,slide,coast_s,decel_tuner,decel_fit,note";
    private static final String SAMPLE_HEADER = "t_s,axis,trial,phase,power,along,cross,heading_deg,v_along,v_cross,"
            + "omega_dps,wheel_fl,wheel_fr,wheel_bl,wheel_br";

    /** One trial's results (turn: radians). */
    private static final class Trial {
        int n, dir;
        double powerSet, powerUsed, volts;
        boolean rescued, steady;
        double vTuner = Double.NaN, vSteady = Double.NaN, risePct = Double.NaN, tau = Double.NaN;
        double vCut = Double.NaN, slide = Double.NaN, coastS = Double.NaN;
        double decelTuner = Double.NaN, decelFit = Double.NaN;
    }

    private Localizer localizer;
    private Mecanum drivetrain;
    private CsvLog samples;
    private final ElapsedTime clock = new ElapsedTime();
    private double totalHeading, prevHeading;
    private String axisName;
    private boolean turn, strafe;
    private String stopReason = null;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        int run = CsvLog.nextRunNumber();
        CsvLog log = new CsvLog("john_velocity_cal", TRIAL_HEADER, run);
        samples = new CsvLog("john_velocity_cal_samples", SAMPLE_HEADER, run);
        axisName = AXIS.trim().toLowerCase(Locale.US);

        while (opModeInInit()) {
            if (gamepad1.dpadUpWasPressed()) axisName = "forward";
            if (gamepad1.dpadLeftWasPressed() || gamepad1.dpadRightWasPressed()) axisName = "strafe";
            if (gamepad1.dpadDownWasPressed()) axisName = "turn";
            telemetry.addLine("John drives on his own: clear floor!");
            telemetry.addData("Axis", "%s   (dpad: up forward, left/right strafe, down turn)", axisName.toUpperCase(Locale.US));
            if (axisName.equals("turn")) {
                telemetry.addLine("Spins in place: about 3 ft of clear floor all around");
                telemetry.addData("Trials", "%s", TURN_POWERS);
            } else {
                telemetry.addData("Room", "about %.0f in along the axis; start ~25 in from one end", DISTANCE_IN + 50);
                telemetry.addLine("First move: forward = toward intake B, strafe = toward the shooter side");
                telemetry.addData("Trials", "%s", POWERS);
            }
            telemetry.addLine("Fresh battery for each axis.  B during the run: abort");
            telemetry.update();
        }
        if (isStopRequested()) {
            log.close();
            samples.close();
            return;
        }
        turn = axisName.equals("turn");
        strafe = axisName.equals("strafe");
        double[] powers = parse(turn ? TURN_POWERS : POWERS);
        clock.reset();
        localizer.setPose(Pose.zero());
        localizer.update();
        totalHeading = 0;
        prevHeading = localizer.pose().heading();

        List<Trial> trials = new ArrayList<>();
        List<String> rows = new ArrayList<>();
        for (int i = 0; i < powers.length && opModeIsActive() && stopReason == null; i++) {
            Trial tr = runTrial(i + 1, i % 2 == 0 ? 1 : -1, powers[i], rows);
            if (tr == null) break;
            trials.add(tr);
            log.row(clock.seconds(), axisName, tr.n, tr.dir, tr.powerSet, tr.powerUsed, tr.rescued ? 1 : 0, tr.volts,
                    tr.vTuner, tr.vSteady, tr.risePct, tr.steady ? 1 : 0, tr.tau, tr.vCut, tr.slide, tr.coastS,
                    tr.decelTuner, tr.decelFit, null);
            log.flush();
            rows.add(turn
                    ? String.format(Locale.US, "%d: %.2f -> %.0f deg/s%s, slide %.0f deg", tr.n, tr.powerUsed,
                    Math.toDegrees(tr.vTuner), tr.steady ? "" : " (rising)", Math.toDegrees(tr.slide))
                    : String.format(Locale.US, "%d: %.2f -> %.1f in/s%s, slide %.1f in, decel %.0f", tr.n, tr.powerUsed,
                    tr.vTuner, tr.steady ? "" : " (rising)", tr.slide, tr.decelTuner));
            pause();
        }
        drivetrain.stop(stopReason != null);

        List<String> results = results(trials);
        for (String r : results) {
            log.row(clock.seconds(), axisName, "result", null, null, null, null, null, null, null, null, null, null,
                    null, null, null, null, null, r);
        }
        if (stopReason != null) {
            log.row(clock.seconds(), axisName, "stopped", null, null, null, null, null, null, null, null, null, null,
                    null, null, null, null, null, stopReason);
        }
        log.close();
        samples.close();

        while (opModeIsActive()) {
            drivetrain.stop(false);
            telemetry.addLine(stopReason == null ? ">>> DONE: " + axisName.toUpperCase(Locale.US) : ">>> STOPPED: " + stopReason);
            for (String r : results) telemetry.addLine(r);
            for (String r : rows) telemetry.addLine(r);
            telemetry.update();
        }
    }

    /** One trial: drive (or spin), coast, wait. Null if the run was stopped during it. */
    private Trial runTrial(int n, int dir, double powerSet, List<String> rows) {
        Trial tr = new Trial();
        tr.n = n;
        tr.dir = dir;
        tr.powerSet = powerSet;
        tr.volts = battery();
        double power = powerSet;
        List<double[]> drive = new ArrayList<>();   // {t, speed along the trial's direction}
        ElapsedTime t = new ElapsedTime();
        ElapsedTime rescueTimer = new ElapsedTime();

        while (true) {
            if (!step(tr.n, "drive", power * dir)) return null;
            double v = speed() * dir;
            drive.add(new double[]{t.seconds(), v});
            double along = along();
            boolean cut = turn ? t.seconds() >= SPIN_S
                    : (dir > 0 ? along > DISTANCE_IN : along < RETURN_IN) || t.seconds() > MAX_DRIVE_S;
            if (cut) break;
            double stall = turn ? Math.toRadians(STALL_DPS) : STALL_IPS;
            if (t.milliseconds() > STALL_MS && v < stall && rescueTimer.milliseconds() > RESCUE_MS && power < 1.0) {
                power = Math.min(1.0, power + RESCUE_STEP);
                tr.rescued = true;
                rescueTimer.reset();
            }
            command(power * dir);
            status(tr.n, "DRIVE", power, rows);
        }
        tr.powerUsed = power;
        speedUp(tr, drive);

        // Coast: the tuner's brake until stopped
        double cutAlong = along();
        Pose cutPose = localizer.pose();
        List<double[]> coast = new ArrayList<>();
        t.reset();
        double stopped = turn ? Math.toRadians(TURN_STOPPED_DPS) : STOPPED_IPS;
        while (true) {
            brake(dir);
            if (!step(tr.n, "coast", -BRAKING_POWER * dir)) return null;
            double v = speed() * dir;
            coast.add(new double[]{t.seconds(), v});
            if (Math.abs(v) < stopped || t.seconds() > MAX_COAST_S) break;
            status(tr.n, "COAST", 0, rows);
        }
        tr.coastS = t.seconds();
        Pose end = localizer.pose();
        tr.slide = turn ? Math.abs(along() - cutAlong) : Math.hypot(end.x() - cutPose.x(), end.y() - cutPose.y());
        coastDown(tr, coast);
        return tr;
    }

    /** Stands still IDLE_S between trials (the localizer keeps updating). */
    private void pause() {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < IDLE_S && stopReason == null) {
            drivetrain.stop(false);
            step(0, "idle", 0);
        }
    }

    /** Speed-up results: the tuner's speed, the steady speed and check, tau. */
    private void speedUp(Trial tr, List<double[]> d) {
        int n = d.size();
        if (n < 4) return;
        double sum = 0;
        int k = Math.min(10, n);
        for (int i = n - k; i < n; i++) sum += d.get(i)[1];
        tr.vTuner = sum / k;
        double tEnd = d.get(n - 1)[0];
        List<double[]> win = new ArrayList<>();
        for (double[] s : d) if (s[0] >= tEnd - STEADY_WINDOW_S) win.add(s);
        if (win.size() >= 3) {
            double[] f = lineFit(win);
            double mean = 0;
            for (double[] s : win) mean += s[1];
            mean /= win.size();
            tr.vSteady = mean;
            tr.risePct = mean > 0 ? 100.0 * f[1] * STEADY_WINDOW_S / mean : Double.NaN;
            tr.steady = tr.risePct < STEADY_RISE_PCT;
        }
        // The tuner's time constant: K the mean of the last 15 loops, ln(K - v) vs t between 10 and 80 % of K
        k = Math.min(15, n);
        sum = 0;
        for (int i = n - k; i < n; i++) sum += d.get(i)[1];
        double K = sum / k;
        List<double[]> pts = new ArrayList<>();
        for (double[] s : d) if (s[1] > 0.1 * K && s[1] < 0.8 * K) pts.add(new double[]{s[0], Math.log(K - s[1])});
        if (pts.size() >= 2) {
            double slope = lineFit(pts)[1];
            if (slope < 0) tr.tau = -1.0 / slope;
        }
    }

    /** Coast-down results: the cut speed, the tuner's deceleration and the fitted one. */
    private void coastDown(Trial tr, List<double[]> c) {
        if (c.isEmpty()) return;
        double v0 = c.get(0)[1], t0 = c.get(0)[0];
        tr.vCut = v0;
        double endV = turn ? Math.toRadians(TURN_STOPPED_DPS) : DECEL_END_IPS;
        for (double[] s : c) {
            if (s[1] <= endV) {
                if (s[0] > t0) tr.decelTuner = (v0 - s[1]) / (s[0] - t0);
                break;
            }
        }
        List<double[]> pts = new ArrayList<>();
        for (double[] s : c) if (s[1] <= 0.9 * v0 && s[1] >= Math.max(endV, 0.1 * v0)) pts.add(s);
        if (pts.size() >= 3) tr.decelFit = -lineFit(pts)[1];
    }

    /** The values to copy into Constants / JohnTuning. */
    private List<String> results(List<Trial> trials) {
        List<String> out = new ArrayList<>();
        if (trials.size() < 2) {
            out.add("Not enough trials (" + trials.size() + ")");
            return out;
        }
        String u = turn ? "deg/s" : "in/s";
        double scale = turn ? Math.toDegrees(1) : 1;
        // Top speed: the full-power trials
        double top = 0;
        int nTop = 0, nTopSteady = 0;
        for (Trial tr : trials) {
            if (tr.powerUsed >= 0.999 && !Double.isNaN(tr.vTuner)) {
                top += tr.vTuner;
                nTop++;
                if (tr.steady) nTopSteady++;
            }
        }
        if (nTop > 0) {
            top /= nTop;
            out.add(String.format(Locale.US, "top speed %.2f %s (%d full-power trials, %d steady)%s", top * scale, u, nTop,
                    nTopSteady, nTopSteady < nTop ? ": still speeding up, more DISTANCE_IN" : ""));
        }
        // Feedforward: the tuner's (power / speed nearest 0.4) and the fit over the steady trials
        Trial near = null;
        List<double[]> pv = new ArrayList<>();
        for (Trial tr : trials) {
            if (!tr.steady || Double.isNaN(tr.vSteady) || tr.vSteady <= 0) continue;
            pv.add(new double[]{tr.vSteady, tr.powerUsed});
            if (near == null || Math.abs(tr.powerUsed - 0.4) < Math.abs(near.powerUsed - 0.4)) near = tr;
        }
        if (near != null) {
            double kv = near.powerUsed / near.vSteady;
            out.add(String.format(Locale.US, "coast kV %.6f, brake kV %.6f (tuner way: power %.2f / %.1f %s)",
                    kv, kv * BRAKE_KV_FACTOR, near.powerUsed, near.vSteady * scale, u));
        }
        if (pv.size() >= 2) {
            double[] f = lineFit(pv);
            out.add(String.format(Locale.US, "power = %.3f + %.6f x speed (%d steady trials; kS, kV)", f[0], f[1], pv.size()));
        }
        // Natural deceleration at DECEL_REF_IPS (a line through deceleration vs cut speed)
        List<double[]> dv = new ArrayList<>();
        double tau = 0;
        int nTau = 0;
        for (Trial tr : trials) {
            if (!Double.isNaN(tr.decelTuner) && !Double.isNaN(tr.vCut)) dv.add(new double[]{tr.vCut, tr.decelTuner});
            if (!Double.isNaN(tr.tau)) {
                tau += tr.tau;
                nTau++;
            }
        }
        if (!dv.isEmpty()) {
            double ref = turn ? (nTop > 0 ? 0.8 * top : Double.NaN) : Math.min(DECEL_REF_IPS, nTop > 0 ? 0.8 * top : DECEL_REF_IPS);
            double at;
            if (dv.size() >= 2) {
                double[] f = lineFit(dv);
                at = f[0] + f[1] * ref;
            } else {
                at = dv.get(0)[1];
            }
            out.add(String.format(Locale.US, "natural deceleration %.2f %s/s at %.0f %s (%d trials)", at * scale, u,
                    ref * scale, u, dv.size()));
        }
        if (nTau > 0) out.add(String.format(Locale.US, "time constant tau %.3f s (mean of %d)", tau / nTau, nTau));
        // Braking: slide = a v + b v^2 (Pedro's quadraticFit, kept non-negative as the tuner does)
        List<double[]> sv = new ArrayList<>();
        for (Trial tr : trials) if (!Double.isNaN(tr.vCut) && !Double.isNaN(tr.slide)) sv.add(new double[]{tr.vCut, tr.slide});
        if (sv.size() >= 3) {
            double[] c = brakeFit(sv);
            out.add(turn
                    ? String.format(Locale.US, "HEADING_BRAKE_A %.5f, HEADING_BRAKE_B %.6f (rad, %d trials)", c[0], c[1], sv.size())
                    : String.format(Locale.US, "braking: linear %.6f, quadratic %.7f (%d trials; Brake Calibration check)",
                    c[0], c[1], sv.size()));
        }
        return out;
    }

    /** Updates the localizer, the heading count, logs a sample, checks the safety limits. False: stop. */
    private boolean step(int trial, String phase, double power) {
        if (!opModeIsActive()) return false;
        if (gamepad1.b) {
            stopReason = "B pressed";
            drivetrain.stop(true);
            return false;
        }
        localizer.update();
        Pose p = localizer.pose();
        totalHeading += Angle.normalizeSigned(p.heading() - prevHeading);
        prevHeading = p.heading();
        double vx = localizer.twist().toVector2D().x(), vy = localizer.twist().toVector2D().y();
        double cross = turn ? Math.hypot(p.x(), p.y()) : strafe ? p.x() : p.y();
        double[] w = drivetrain.wheelPowers;
        samples.row(clock.seconds(), axisName, trial, phase, power, along(), cross, Math.toDegrees(totalHeading),
                strafe ? vy : vx, strafe ? vx : vy, Math.toDegrees(localizer.velocity().omega), w[0], w[1], w[2], w[3]);
        String bad = null;
        if (Math.abs(cross) > CROSS_MAX_IN) {
            bad = String.format(Locale.US, "drifted %.1f in off the axis", cross);
        } else if (!turn && Math.abs(Math.toDegrees(totalHeading)) > HEADING_MAX_DEG) {
            bad = String.format(Locale.US, "turned %.0f deg", Math.toDegrees(totalHeading));
        } else if (!turn && (along() < -FENCE_BEHIND_IN || along() > DISTANCE_IN + FENCE_AHEAD_IN)) {
            bad = String.format(Locale.US, "left the stretch (%.0f in)", along());
        }
        if (bad != null) {
            stopReason = bad;
            drivetrain.stop(true);
            return false;
        }
        return true;
    }

    /** Position along the axis: inches (forward / strafe) or the turned angle in radians (turn). */
    private double along() {
        Pose p = localizer.pose();
        return turn ? totalHeading : strafe ? p.y() : p.x();
    }

    /** Speed along the axis (robot frame): in/s, or rad/s for turn. */
    private double speed() {
        if (turn) return localizer.velocity().omega;
        return strafe ? localizer.twist().toVector2D().y() : localizer.twist().toVector2D().x();
    }

    private void command(double power) {
        if (turn) {
            drivetrain.drive(new DrivePowers(0, 0, power), false);
        } else {
            double h = headingPower();
            drivetrain.drive(strafe ? new DrivePowers(0, power, h) : new DrivePowers(power, 0, h), false);
        }
    }

    /** The tuner's brake: a tiny power against the motion, motors floating (heading held off the turn axis). */
    private void brake(int dir) {
        double b = -BRAKING_POWER * dir;
        if (turn) {
            drivetrain.drive(new DrivePowers(0, 0, b), false);
            return;
        }
        double h = headingPower();
        // As Brake Calibration, so the two fits stay comparable: at least the heading power against the motion
        double min = Math.abs(h) + 0.001;
        b = dir > 0 ? Math.min(b, -min) : Math.max(b, min);
        drivetrain.drive(strafe ? new DrivePowers(0, b, h) : new DrivePowers(b, 0, h), false);
    }

    /**
     * Holds the start heading, with the heading brake prediction: the current tuner's version (symmetric:
     * a turn power against the spin is capped at 0.3, either way; all of it within +-0.5). Brake
     * Calibration still has the old one ([-0.3, 1.0] / 2, weaker clockwise).
     */
    private double headingPower() {
        double w = localizer.velocity().omega;
        double brakeDist = JohnTuning.HEADING_BRAKE_A * w + JohnTuning.HEADING_BRAKE_B * w * w * Math.signum(w);
        double error = Angle.normalizeSigned(Angle.normalizeSigned(-totalHeading) - brakeDist);
        double p = JohnTuning.HEADING_KP * error / 2;
        if (p * w < 0) p = Math.copySign(Math.min(Math.abs(p), 0.3), p);
        return Math.max(-0.5, Math.min(0.5, p));
    }

    private void status(int trial, String phase, double power, List<String> rows) {
        telemetry.addLine(String.format(Locale.US, ">>> %s: trial %d, %s", axisName.toUpperCase(Locale.US), trial, phase));
        telemetry.addData("Power", "%.2f", power);
        telemetry.addData(turn ? "Turned / rate" : "Along / speed", turn ? "%.0f deg, %.0f deg/s" : "%.1f in, %.1f in/s",
                turn ? Math.toDegrees(along()) : along(), turn ? Math.toDegrees(speed()) : speed());
        for (String r : rows) telemetry.addLine(r);
        telemetry.addLine("B: abort");
        telemetry.update();
    }

    private double battery() {
        double v = Double.NaN;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double r = s.getVoltage();
            if (r > 0 && (Double.isNaN(v) || r < v)) v = r;
        }
        return v;
    }

    /** Least squares y = a + b x over {x, y} points: {a, b}. */
    private static double[] lineFit(List<double[]> pts) {
        double n = pts.size(), sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double[] p : pts) {
            sx += p[0];
            sy += p[1];
            sxx += p[0] * p[0];
            sxy += p[0] * p[1];
        }
        double den = n * sxx - sx * sx;
        if (den == 0) return new double[]{sy / n, 0};
        double b = (n * sxy - sx * sy) / den;
        return new double[]{(sy - b * sx) / n, b};
    }

    /** The tuner's braking fit: Pedro's quadraticFit, or one term alone if a coefficient comes out negative. */
    private static double[] brakeFit(List<double[]> pts) {
        double[] c = quadraticFit(pts);
        if (c[0] >= 0 && c[1] >= 0) return c;
        boolean linear = c[0] >= 0;
        double sum = 0, squares = 0;
        for (double[] p : pts) {
            double x = linear ? p[0] : p[0] * p[0];
            sum += x * p[1];
            squares += x * x;
        }
        return linear ? new double[]{sum / squares, 0} : new double[]{0, sum / squares};
    }

    private static double[] parse(String list) {
        String[] parts = list.split(",");
        double[] out = new double[parts.length];
        for (int i = 0; i < parts.length; i++) out[i] = Double.parseDouble(parts[i].trim());
        return out;
    }
}
