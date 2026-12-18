package org.firstinspires.ftc.teamcode.John.Test;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Auto.AutoSettings;
import org.firstinspires.ftc.teamcode.John.Pedro.Constants;
import org.firstinspires.ftc.teamcode.John.Pedro.DriveLog;
import org.firstinspires.ftc.teamcode.John.Pedro.JohnGains;
import org.firstinspires.ftc.teamcode.John.Pedro.OdometryWatchdog;
import org.firstinspires.ftc.teamcode.John.ShootingZone;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;
import org.firstinspires.ftc.teamcode.John.Util.HubReads;
import org.firstinspires.ftc.teamcode.John.Vision.HiveCamera;
import org.firstinspires.ftc.teamcode.John.Vision.TagLocalizer;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Drive Shake Test (drivetrain rethink doc; no balls, no camera): why John shakes at ~10 Hz on fast
 * autonomous legs, and which gains stop it.
 *
 * 2026-12-02 logs: on fast Auto legs the speed wobbles 1.4-2.9 in/s at 10-11 Hz and the wheel powers
 * swing 0.10-0.26 at the same rate, half a cycle against the speed; in TeleOp, with the stick held, the
 * measured speed wobbles as much but the powers barely move (0.01-0.09) and the robot does not visibly
 * shake. So the speed reading carries noise (pods), and Pedro's controller turns it into real shaking.
 *
 * John starts at C1 like the autonomous (Game Setup's alliance) and first drives slowly to HOME, off the
 * edge. The practice field has no walls and only four tile columns: the blue half (D, E, F: y 0 to 72)
 * and the red column next to the center line (C: y -24 to 0). The robot's center stays at most
 * SAFE_EDGE_IN from the field center, at y >= MIN_Y_IN (the whole robot on the C tiles or above), and
 * clear of the HIVE; a fence cuts the power and stops the test if it ever leaves that area. The legs all
 * run on the blue half; the C column is margin. The legs use the strip above the HIVE (y = 44 on blue), LEFT to RIGHT, 104 in. For each gain
 * set in GAIN_SETS, REPEATS times: "forward" (LEFT to RIGHT and back facing +x, full speed), "strafe" (the
 * same line facing -y as at C1: sideways), "strafe_turn" (the same line turning 180 deg on the way, like
 * Auto's aimed routes), "diagonal" (DIAG_A to DIAG_B and back, beside the HIVE's corner), "spin" (four 90
 * deg turns at HOME one way, four back: the heading controller alone), "hold" and "kick" (at HOME, below),
 * then OPEN-LOOP runs: fixed power,
 * no controller, from LEFT toward RIGHT, forward and sideways. The open-loop runs show the speed-reading
 * noise with nothing reacting to it.
 *
 * Each fast stretch (speed > FAST_IPS) is scored on the spot: "wobble" = RMS of the signal minus its own
 * WOBBLE_WINDOW_MS moving average (what is faster than ~5 Hz), for the commanded power (forward or
 * strafe, whichever axis the robot moves along) and the measured speed. The Driver Station shows the
 * average per gain set; the logs hold every reading for the full analysis.
 *
 * GAIN_SETS: ';'-separated; each set is "base" or space-separated changes to the current JohnTuning
 * values: fpL / fpS = FORWARD_P_LARGE / SMALL, spL / spS = STRAFE_P_LARGE / SMALL, hK = HEADING_KP, e.g.
 * "spL2.0 fpL0.45"; "v50" caps the scored paths (forward, strafe, strafe_turn, diagonal) at 50 in/s
 * (not the spins or the open-loop runs); "mbp0.05" sets Pedro's maxBrakingPower (0.2 by default) and
 * "bs1.2" multiplies both brake coefficients (the predicted slide: brakes earlier). 2026-12-03 r3337:
 * the forward braking kicks are Pedro switching between braking (up to -0.2) and near-full drive right
 * on its threshold (predicted slide vs distance left), because braking slows John faster than the
 * coasting the brake coefficients were measured with. Each repeat runs every set, in the listed order on odd repeats
 * and reversed on even ones, so the battery draining does not favor the sets that run first. Spins are
 * scored on the turn: turn-power wobble and turn-rate wobble (deg/s). (A strafe dead-zone offset was
 * tried 2026-12-03, r3330: it buzzed, 87 power jumps/s forward and 131/s holding against 8 and 22, so
 * it was removed.)
 * A label may come first: "soft: spL2.0 fpL0.45". The current JohnTuning values are not changed.
 *
 * HOLD and KICK (2026-12-18; the Hold Test's checks, automated, so every gain set is scored holding as well as
 * moving): at HOME, after the camera fix. "hold": Pedro holds the pose; after HOLD_SETTLE_S, HOLD_S is scored:
 * heading error peak to peak, RMS and frequency (deg, Hz: a buzz that does not die out), position RMS / largest
 * error (in), command wobble per axis (the same measure as the fast stretches) and command sign flips per
 * second (chatter). "kick": a stand-in for a bump: KICK_POWER (KICK_TURN_POWER for turns) open loop for KICK_MS,
 * forward, back, left, right, counter-clockwise and clockwise, then straight back to the hold, watched for
 * KICK_WATCH_S: how far it was knocked (peak), the time until it stays within KICK_SETTLED_IN and
 * KICK_SETTLED_DEG (return_s; empty if it never does), the overshoot past the spot, the final error, and the
 * same hold measures over the watch. A robot leaning on John (a steady force) is not covered: that stays
 * the manual Hold Test. Logged in r<run>_john_shake_hold_<time>.csv (one row per hold / kick); the Driver
 * Station shows the mean per gain set.
 *
 * CAMERA FIX (2026-12-03: over ~70 full-speed legs the odometry drifted and John crept toward the HIVE,
 * which the fence cannot see): HOME is next to C1, facing the HIVE as at the start, and before every leg
 * John stops there and reads the HIVE tags (median over up to FIX_READINGS tag readings in FIX_S, with
 * the Pinpoint heading). With at least FIX_MIN_READINGS the pose is reset to the camera's x / y; a
 * correction over FIX_MAX_IN stops the test (a wrong reading or a big slip: check John). Every fix is
 * logged in r<run>_john_shake_fix_<time>.csv (the drift per leg) and shown on the Driver Station.
 *
 * gamepad1: X (during INIT) toggles "current values only": one set, JohnTuning as it is, instead of
 * GAIN_SETS; dpad left / right (INIT) picks all legs or one leg only, dpad up / down the repeats (1-9,
 * starting at REPEATS), to keep the runs short while iterating; A start / pause between legs, B stop. Logs: r<run>_john_shake_<time>.csv (every loop),
 * r<run>_john_shake_results_<time>.csv (one row per fast stretch).
 */
@Config("JohnDriveShake")
@TeleOp(name = "[John] Drive Shake Test", group = "JohnTest")
public class DriveShakeTest extends LinearOpMode {

    /**
     * 2026-12-03: gains did not stop the shake (r3283 / r3285 / r3310); the drive runs at its power limit,
     * so the next question is a speed cap ("vNN": the scored paths at most NN in/s).
     */
    public static String GAIN_SETS = "base";   // 2026-12-04: maxBrakingPower 0.05 and the halved SMALL gains are the defaults now
    public static int REPEATS = 2;
    /** Open-loop runs: fixed power, this long, then coast to a stop. */
    public static double OPEN_POWER = 0.8;
    public static double OPEN_FORWARD_MS = 700;
    public static double OPEN_STRAFE_MS = 600;
    public static double FAST_IPS = 25;
    /** A spin stretch is scored while turning faster than this. */
    public static double FAST_DPS = 90;
    public static double WOBBLE_WINDOW_MS = 100;
    public static double SETTLE_MS = 500;
    /**
     * Speed cap for the drives between legs (0 = none). 2026-12-03 r3320: a real 30 in/s cap left John
     * standing at C1 (a capped Pedro path is driven by the coast feedforward alone, ~0.01 power per in/s,
     * too little to start a strafe); until then the cap had been ignored and these drives ran 26-53 in/s.
     * 2026-12-04 r3340: uncapped, a return to HOME swung ~6 in wide at 40 in/s and tripped the fence
     * (x -57.8); 45 in/s is ~0.45 power, enough to start a strafe (the dead zone is ~0.23-0.4).
     */
    public static double RETURN_IPS = 45;
    public static double PATH_TIMEOUT_S = 10;

    /**
     * Fence (robot center, blue frame): at most SAFE_EDGE_IN from the field center along x or y, y at least
     * MIN_Y_IN (the practice field ends at y = -24, the far edge of the C column: -24 + 9 keeps the whole
     * robot on it), and out of the HIVE + HIVE_CLEAR_IN.
     */
    public static double SAFE_EDGE_IN = 58.0;
    public static double MIN_Y_IN = -15.0;
    public static double HIVE_CLEAR_IN = 10.6;   // robot half width 8.6 + 2
    /** Camera fix at HOME before every leg (see above). */
    public static boolean CAMERA_FIX = true;
    public static double FIX_S = 1.5;
    public static int FIX_READINGS = 30;
    public static int FIX_MIN_READINGS = 6;
    public static double FIX_MAX_IN = 12;
    /** "hold" leg: settle, then the scored rest. */
    public static double HOLD_SETTLE_S = 1.0;
    public static double HOLD_S = 5.0;
    /** "kick" leg: the open-loop pulse and the watch after it. */
    public static double KICK_POWER = 0.5;
    public static double KICK_TURN_POWER = 0.5;
    public static double KICK_MS = 150;
    public static double KICK_WATCH_S = 2.0;
    public static double KICK_SETTLED_IN = 0.5;
    public static double KICK_SETTLED_DEG = 1.0;
    /** Heading crossings smaller than this are not counted for the hold frequency. */
    public static double HZ_DEADBAND_DEG = 0.05;

    // Blue-side waypoints (FTC field coordinates; red = reflected through the field center). C1 (blue) is
    // (-62.4, 12) facing -y; the HIVE is 40 x 50 in at the center; y > 0 is the blue half.
    // HOME: beside C1, facing -y like the start, so the camera sees the HIVE tags (the camera fix)
    private static final double[] HOME = {-48.0, 14.0};   // 10 in inside the fence (x -58); was -52 until r3340
    private static final double[] LEFT = {-52.0, 44.0};
    private static final double[] RIGHT = {52.0, 44.0};
    // Diagonal beside the HIVE's corner, 55 in: crosses x = -30.6 (HIVE + fence) at y ~44 (fence at 35.6)
    private static final double[] DIAG_A = {-56.0, 14.0};
    private static final double[] DIAG_B = {-20.0, 56.0};

    private Follower follower;
    private ForesightConfig config;   // the follower's current config (speed caps must use it)
    private Foresight algo;           // the follower's current controller (its per-loop report)

    /**
     * Pedro's own per-loop report (Foresight.debugData(), Mecanum.debug()), to tell what makes the wheel
     * powers jump: braking = Foresight's brake mode; trans_err / head_err_pp its position / heading
     * error; tan_speed / remaining along the path; ff_x / ff_y the feedforward toward the path (normal
     * feedforward), head_ff the heading feedforward; tv_x / tv_y the position correction and dv_x /
     * dv_y the whole drive vector it allocated (Pedro's frame), head_pwr the turn power; cmd_fwd /
     * cmd_strafe / cmd_turn the robot-frame command before the wheel mix and power_scale how much the
     * mix was scaled down to keep every wheel within 1 (below 1 = at the power limit).
     */
    private static final String PEDRO_HEADER = "braking,trans_err,head_err_pp,tan_speed,remaining,ff_x,ff_y,head_ff,"
            + "tv_x,tv_y,dv_x,dv_y,head_pwr,cmd_fwd,cmd_strafe,cmd_turn,power_scale";
    private OdometryWatchdog watchdog;
    private HubReads hubs;
    private HiveCamera camera;
    private CsvLog fixLog;
    private String lastFix = "no camera fix yet";
    private int fixes, fixMisses;
    private double fixMaxIn;
    private CsvLog log, results, holdLog;
    /** This loop's robot-frame command (forward, strafe, turn), from loopOnce. */
    private final double[] lastCmd = new double[3];
    private VoltageSensor battery;
    private boolean red;
    private Pose start, home;
    private boolean fenced;   // the fence is on once John has reached HOME (C1 itself is at the edge)
    private boolean outside;
    private String setName = "init", leg = "init";
    private double capIps;
    private double maxBrakePower = Double.NaN;   // "mbpX": Pedro's maxBrakingPower for this set (NaN = as configured)
    private double brakeScale = 1.0;             // "bsX": both brake coefficients times X (predicted slide longer)
    private static final String[] ALL_LEGS = {"forward", "strafe", "strafe_turn", "diagonal", "spin", "hold", "kick",
            "open_forward", "open_strafe"};
    private String[] legs = ALL_LEGS;   // the current set's speed cap for the scored paths (0 = none)
    private final ElapsedTime clock = new ElapsedTime();

    /** Wobble of one fast stretch, built up reading by reading. */
    private static final class Wobble {
        final ArrayDeque<double[]> window = new ArrayDeque<>();   // {t ms, command, speed} along the axis
        double sumCmd2, sumVel2, sumSpeed, startS;
        int n;
        String axis;
    }

    /** Per gain set: summed stretch scores. */
    private static final class Score {
        double cmd, vel;
        int stretches;
    }

    private final Map<String, Score> scores = new LinkedHashMap<>();

    /** Per gain set: summed hold / kick scores. */
    private static final class HoldScore {
        double headPp, headHz, posRms, flips;
        int holds;
        double returnS, overshoot;
        int kicks, kicksSettled, moveKicks;
    }

    private final Map<String, HoldScore> holdScores = new LinkedHashMap<>();
    private Wobble current;
    private int stretchNo;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubs = new HubReads(hardwareMap);
        camera = new HiveCamera(hardwareMap);
        // Keep the config the follower runs with: a speed cap (maxVelocityConstraint) only works with the
        // follower's own config (2026-12-03 r3317: caps from a fresh Constants.foresightConfig() were
        // ignored, so v60 / v50 / v40 and the 30 in/s returns all ran at full speed)
        config = Constants.foresightConfig();
        follower = Constants.create(hardwareMap, config);
        algo = new Foresight(config);   // kept, for its per-loop report (PEDRO_HEADER)
        follower.setAlgorithm(algo);
        watchdog = new OdometryWatchdog(hardwareMap, "shake");
        battery = hardwareMap.voltageSensor.iterator().next();
        AutoSettings settings = AutoSettings.loadFile();
        red = settings != null && settings.alliance() == AutoSettings.Alliance.RED;
        start = AutoSettings.startPose(red ? AutoSettings.Alliance.RED : AutoSettings.Alliance.BLUE,
                AutoSettings.StartTile.C1);
        boolean currentOnly = false;
        String[] sets = GAIN_SETS.split(";");

        int legChoice = 0;   // 0 = every leg, else ALL_LEGS[legChoice - 1] only
        int repeats = REPEATS;
        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) {
                currentOnly = !currentOnly;
            }
            if (gamepad1.dpadRightWasPressed()) legChoice = (legChoice + 1) % (ALL_LEGS.length + 1);
            if (gamepad1.dpadLeftWasPressed()) legChoice = (legChoice + ALL_LEGS.length) % (ALL_LEGS.length + 1);
            if (gamepad1.dpadUpWasPressed()) repeats = Math.min(9, repeats + 1);
            if (gamepad1.dpadDownWasPressed()) repeats = Math.max(1, repeats - 1);
            legs = legChoice == 0 ? ALL_LEGS : new String[]{ALL_LEGS[legChoice - 1]};
            sets = currentOnly ? new String[]{"base"} : GAIN_SETS.split(";");
            telemetry.addLine("Drive Shake Test: place John at C1 as in the autonomous (" + (red ? "RED" : "BLUE")
                    + " from Game Setup). No balls. It stays on the blue half + the C tiles, off the edges and clear of the HIVE; "
                    + "leaving that area cuts the power. Keep the strip above the HIVE clear.");
            telemetry.addLine(currentOnly
                    ? "X: CURRENT VALUES ONLY (JohnTuning as it is now). X again: the GAIN_SETS list."
                    : "X: test only the current values (JohnTuning). Now: GAIN_SETS " + GAIN_SETS);
            telemetry.addLine("dpad left / right: legs = " + (legChoice == 0 ? "ALL" : legs[0].toUpperCase(Locale.US) + " only")
                    + "; dpad up / down: repeats = " + repeats);
            telemetry.addLine(String.format(Locale.US, "%d gain set(s) x %d leg(s) x %d repeat(s), about %.1f min. "
                    + "A start / pause, B stop.", sets.length, legs.length, repeats,
                    sets.length * repeats * legs.length * 0.17 + 0.3));
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        log = new CsvLog("john_shake", "t_s,set,leg,x,y,h_deg,pod_x,pod_y,pp_vx,pp_vy,pp_w_dps,pp_loop_us,"
                + DriveLog.HEADER + ",stretch," + PEDRO_HEADER);
        results = new CsvLog("john_shake_results", "stretch,set,leg,repeat,t_start_s,dur_s,mean_speed,axis,"
                + "cmd_wobble,speed_wobble,battery_v");   // speed in in/s, or deg/s for axis "turn"
        holdLog = new CsvLog("john_shake_hold", "t_s,set,leg,repeat,kind,dur_s,head_pp_deg,head_rms_deg,head_hz,"
                + "pos_rms_in,pos_max_in,cmd_wob_fwd,cmd_wob_strafe,cmd_wob_turn,flips_per_s,peak,return_s,overshoot,"
                + "final_err,battery_v");   // kick rows: peak / overshoot / final_err in inches, or deg for turn kicks
        fixLog = new CsvLog("john_shake_fix", "t_s,set,next_leg,repeat,odo_x,odo_y,h_deg,cam_x,cam_y,correction_in,"
                + "readings,frames,y_spread,applied");
        follower.setPose(start);
        watchdog.poseSet();
        follower.update();
        follower.hold(start);
        gamepad1.resetEdgeDetection();
        home = at(HOME);

        boolean running = false;
        outer:
        for (int r = 1; r <= repeats; r++) {
            for (int si = 0; si < sets.length; si++) {
                String raw = sets[r % 2 == 1 ? si : sets.length - 1 - si];   // even repeats: reversed order
                JohnGains g = parse(raw);
                if (g == null) {
                    continue;
                }
                config = Constants.foresightConfig(g);
                applyBrakeOptions(config);
                algo = new Foresight(config);
                follower.setAlgorithm(algo);
                follower.hold(follower.pose());
                for (String name : legs) {
                    while (opModeIsActive() && !running) {
                        loopOnce();
                        if (gamepad1.aWasPressed()) running = true;
                        if (gamepad1.bWasPressed()) break outer;
                        telemetry.addLine(String.format(Locale.US, "Paused before %s #%d (%s). A: go, B: stop.", name, r,
                                setName));
                        showScores();
                        telemetry.update();
                    }
                    if (!opModeIsActive()) break outer;
                    if (!fenced) {
                        // First, slowly off the edge to HOME
                        leg = "to_home";
                        if (!follow(route(follower.pose(), home, RETURN_IPS), 0)) break outer;
                        fenced = true;
                    }
                    if (!cameraFix(name, r)) {
                        follower.manual(DrivePowers.zero());
                        break outer;
                    }
                    leg = name;
                    if (!runLeg(name, r) || !driveBack()) {
                        follower.manual(DrivePowers.zero());
                        break outer;
                    }
                    if (gamepad1.aWasPressed()) running = false;   // pause after this leg
                }
            }
        }
        config = Constants.foresightConfig();
        algo = new Foresight(config);
        follower.setAlgorithm(algo);
        follower.hold(follower.pose());
        if (outside) {
            telemetry.addLine("!!! STOPPED: John left the safe area (fence). Check where it is before driving.");
        }
        log.close();
        results.close();
        holdLog.close();
        fixLog.close();
        camera.stop();
        while (opModeIsActive()) {
            loopOnce();
            telemetry.addLine("Done. Results: " + results.fileName());
            showScores();
            telemetry.update();
        }
    }

    /** The set's braking options on top of the config (Constants' values when not given). */
    private void applyBrakeOptions(ForesightConfig c) {
        if (!Double.isNaN(maxBrakePower)) {
            c.maxBrakingPower.set(maxBrakePower);
        }
        if (brakeScale != 1.0) {
            Matrix lin = c.linearBrakeCoefficients.get(), quad = c.quadraticBrakeCoefficients.get();
            c.linearBrakeCoefficients.set(Matrix.diag(lin.get(0, 0) * brakeScale, lin.get(1, 1) * brakeScale));
            c.quadraticBrakeCoefficients.set(Matrix.diag(quad.get(0, 0) * brakeScale, quad.get(1, 1) * brakeScale));
        }
    }

    /** "label: spL2.0 fpL0.45" -> gains from JohnTuning with those changes; null if it does not parse. */
    private JohnGains parse(String raw) {
        String s = raw.trim();
        JohnGains g = JohnGains.current().copy();
        double cap = 0, mbp = Double.NaN, bs = 1.0;
        String label = s;
        int colon = s.indexOf(':');
        if (colon >= 0) {
            label = s.substring(0, colon).trim();
            s = s.substring(colon + 1).trim();
        }
        try {
            for (String w : s.split("\\s+")) {
                if (w.isEmpty() || w.equals("base")) continue;
                if (w.startsWith("fpL")) g.forwardPLarge = Double.parseDouble(w.substring(3));
                else if (w.startsWith("fpS")) g.forwardPSmall = Double.parseDouble(w.substring(3));
                else if (w.startsWith("spL")) g.strafePLarge = Double.parseDouble(w.substring(3));
                else if (w.startsWith("spS")) g.strafePSmall = Double.parseDouble(w.substring(3));
                else if (w.startsWith("hK")) g.headingKp = Double.parseDouble(w.substring(2));
                else if (w.startsWith("mbp")) mbp = Double.parseDouble(w.substring(3));
                else if (w.startsWith("bs")) bs = Double.parseDouble(w.substring(2));
                else if (w.startsWith("v")) cap = Double.parseDouble(w.substring(1));
                else return null;
            }
        } catch (NumberFormatException e) {
            return null;
        }
        setName = label;
        capIps = cap;
        maxBrakePower = mbp;
        brakeScale = bs;
        return g;
    }

    private boolean runLeg(String name, int repeat) {
        Pose top = at(LEFT), bottom = at(RIGHT);
        // Along the strip (+x on blue): forward facing +x; sideways facing -y as at C1 (robot left = +x)
        double fwdH = start.heading() + Math.PI / 2.0, sideH = start.heading();
        switch (name) {
            case "forward":
                return goTo(top, fwdH) && follow(straight(top, bottom, fwdH), repeat)
                        && follow(straight(bottom, top, fwdH), repeat);
            case "strafe":
                return goTo(top, sideH) && follow(straight(top, bottom, sideH), repeat)
                        && follow(straight(bottom, top, sideH), repeat);
            case "strafe_turn": {
                Pose a = withH(top, fwdH), b = withH(bottom, fwdH + Math.PI);
                return goTo(top, fwdH) && follow(line(a, b).linear(a, b), repeat) && follow(line(b, a).linear(b, a), repeat);
            }
            case "diagonal": {
                Pose a = at(DIAG_A), b = at(DIAG_B);
                return goTo(a, sideH) && follow(straight(a, b, sideH), repeat) && follow(straight(b, a, sideH), repeat);
            }
            case "spin":
                for (int k = 1; k <= 8 && opModeIsActive(); k++) {
                    int quarter = k <= 4 ? k : 8 - k;   // +90, +180, +270, +360, then back
                    if (!turnTo(new Pose(home.x(), home.y(), start.heading() + quarter * Math.PI / 2.0), repeat)) {
                        return false;
                    }
                }
                return true;
            case "hold":
                return holdLeg(repeat);
            case "kick":
                return kickLeg(repeat);
            case "open_forward":
                // From LEFT, forward: facing +x (blue), toward RIGHT
                return goTo(top, fwdH) && open(new DrivePowers(OPEN_POWER, 0.0, 0.0), OPEN_FORWARD_MS, repeat);
            case "open_strafe":
                // From LEFT facing -y (blue) as at C1: robot left = +x, toward RIGHT
                return goTo(top, sideH) && open(new DrivePowers(0.0, OPEN_POWER, 0.0), OPEN_STRAFE_MS, repeat);
            default:
                return true;
        }
    }

    /** The "hold" leg at HOME: settle, then score HOLD_S of holding still. */
    private boolean holdLeg(int repeat) {
        Pose target = follower.pose();
        follower.hold(target);
        if (!watch(target, HOLD_SETTLE_S, null)) return false;
        List<double[]> buf = new ArrayList<>();
        double t0 = clock.seconds();
        if (!watch(target, HOLD_S, buf)) return false;
        double[] st = holdStats(buf);
        holdLog.row(t0, setName, leg, repeat, "hold", st[0], st[1], st[2], st[3], st[4], st[5], st[6], st[7], st[8],
                st[9], null, null, null, null, battery.getVoltage());
        holdLog.flush();
        HoldScore hs = holdScores.computeIfAbsent(setName, k -> new HoldScore());
        hs.headPp += st[1];
        hs.headHz += st[3];
        hs.posRms += st[4];
        hs.flips += st[9];
        hs.holds++;
        return true;
    }

    /** The "kick" leg at HOME: six open-loop pulses (forward, back, left, right, ccw, cw), each back to the hold. */
    private boolean kickLeg(int repeat) {
        Pose target = follower.pose();
        String[] kinds = {"fwd+", "fwd-", "left+", "left-", "turn+", "turn-"};
        for (String kind : kinds) {
            follower.hold(target);
            if (!watch(target, 0.5, null)) return false;
            int sign = kind.endsWith("+") ? 1 : -1;
            int axis = kind.startsWith("fwd") ? 0 : kind.startsWith("left") ? 1 : 2;
            DrivePowers pulse = axis == 0 ? new DrivePowers(KICK_POWER * sign, 0.0, 0.0)
                    : axis == 1 ? new DrivePowers(0.0, KICK_POWER * sign, 0.0) : new DrivePowers(0.0, 0.0, KICK_TURN_POWER * sign);
            List<double[]> buf = new ArrayList<>();
            double t0 = clock.seconds();
            ElapsedTime t = new ElapsedTime();
            while (opModeIsActive() && t.milliseconds() < KICK_MS) {
                follower.manual(pulse);
                loopOnce();
                sample(buf, target);
                if (outside || !watchdog.ok()) {
                    follower.manual(DrivePowers.zero());
                    return false;
                }
            }
            double tEnd = clock.seconds();
            follower.hold(target);
            List<double[]> after = new ArrayList<>();
            if (!watch(target, KICK_WATCH_S, after)) return false;
            buf.addAll(after);
            // Displacement in the kick's direction: inches (forward / left) or degrees (turn)
            int col = axis == 0 ? 2 : axis == 1 ? 3 : 1;
            double peak = 0, tPeak = t0;
            for (double[] r : buf) {
                if (r[col] * sign > peak) {
                    peak = r[col] * sign;
                    tPeak = r[0];
                }
            }
            double overshoot = 0, lastOut = Double.NaN;
            for (double[] r : buf) {
                if (r[0] > tPeak) overshoot = Math.max(overshoot, -r[col] * sign);
                if (r[0] >= tEnd && (Math.hypot(r[2], r[3]) > KICK_SETTLED_IN || Math.abs(r[1]) > KICK_SETTLED_DEG)) {
                    lastOut = r[0];
                }
            }
            double[] last = buf.get(buf.size() - 1);
            boolean settled = Double.isNaN(lastOut) || lastOut < last[0];
            Double returnS = !settled ? null : Double.isNaN(lastOut) ? 0.0 : lastOut - tEnd;
            double[] st = holdStats(after);
            holdLog.row(t0, setName, leg, repeat, kind, st[0], st[1], st[2], st[3], st[4], st[5], st[6], st[7], st[8],
                    st[9], peak, returnS, overshoot, last[col] * sign, battery.getVoltage());
            holdLog.flush();
            HoldScore hs = holdScores.computeIfAbsent(setName, k -> new HoldScore());
            hs.kicks++;
            if (returnS != null) {
                hs.kicksSettled++;
                hs.returnS += returnS;
            }
            if (axis != 2) {   // the shown mean overshoot is the forward / left kicks' (in)
                hs.overshoot += overshoot;
                hs.moveKicks++;
            }
        }
        follower.hold(target);
        return true;
    }

    /** Holds target for s seconds (loop, fence, watchdog), sampling into buf if given. */
    private boolean watch(Pose target, double s, List<double[]> buf) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < s) {
            loopOnce();
            if (buf != null) sample(buf, target);
            if (outside || !watchdog.ok() || gamepad1.bWasPressed()) {
                follower.manual(DrivePowers.zero());
                return false;
            }
        }
        return opModeIsActive();
    }

    /** {t s, heading error deg, forward error in, left error in (target's frame), command fwd, strafe, turn}. */
    private void sample(List<double[]> buf, Pose target) {
        Pose p = follower.pose();
        double th = target.heading();
        double eh = Math.toDegrees(Math.atan2(Math.sin(p.heading() - th), Math.cos(p.heading() - th)));
        double dx = p.x() - target.x(), dy = p.y() - target.y();
        buf.add(new double[]{clock.seconds(), eh, dx * Math.cos(th) + dy * Math.sin(th), -dx * Math.sin(th) + dy * Math.cos(th),
                lastCmd[0], lastCmd[1], lastCmd[2]});
    }

    /**
     * {duration s, heading p-p deg, heading RMS deg (around its mean), heading Hz (mean crossings / 2 / s),
     * position RMS in (around its mean), largest position error in, command wobble fwd / strafe / turn (RMS
     * minus the WOBBLE_WINDOW_MS trailing mean), command sign flips per second (all three axes, |c| > 0.01)}.
     */
    private double[] holdStats(List<double[]> b) {
        double[] out = new double[10];
        java.util.Arrays.fill(out, Double.NaN);
        int n = b.size();
        if (n < 5) return out;
        double dur = b.get(n - 1)[0] - b.get(0)[0];
        double mh = 0, mf = 0, ml = 0, hMin = Double.MAX_VALUE, hMax = -Double.MAX_VALUE, posMax = 0;
        for (double[] r : b) {
            mh += r[1];
            mf += r[2];
            ml += r[3];
            hMin = Math.min(hMin, r[1]);
            hMax = Math.max(hMax, r[1]);
            posMax = Math.max(posMax, Math.hypot(r[2], r[3]));
        }
        mh /= n;
        mf /= n;
        ml /= n;
        double hVar = 0, pVar = 0;
        int crossings = 0, lastSign = 0;
        for (double[] r : b) {
            double d = r[1] - mh;
            hVar += d * d;
            pVar += (r[2] - mf) * (r[2] - mf) + (r[3] - ml) * (r[3] - ml);
            if (Math.abs(d) > HZ_DEADBAND_DEG) {
                int sg = d > 0 ? 1 : -1;
                if (lastSign != 0 && sg != lastSign) crossings++;
                lastSign = sg;
            }
        }
        out[0] = dur;
        out[1] = hMax - hMin;
        out[2] = Math.sqrt(hVar / n);
        out[3] = dur > 0 ? crossings / 2.0 / dur : Double.NaN;
        out[4] = Math.sqrt(pVar / n);
        out[5] = posMax;
        int flips = 0;
        for (int axis = 0; axis < 3; axis++) {
            int col = 4 + axis;
            double sum2 = 0;
            int lastS = 0;
            for (int i = 0; i < n; i++) {
                double tMs = b.get(i)[0] * 1000.0, m = 0;
                int k = 0;
                for (int j = i; j >= 0 && tMs - b.get(j)[0] * 1000.0 <= WOBBLE_WINDOW_MS; j--) {
                    m += b.get(j)[col];
                    k++;
                }
                double c = b.get(i)[col];
                double d = c - m / k;
                sum2 += d * d;
                if (Math.abs(c) > 0.01) {
                    int sg = c > 0 ? 1 : -1;
                    if (lastS != 0 && sg != lastS) flips++;
                    lastS = sg;
                }
            }
            out[6 + axis] = Math.sqrt(sum2 / n);
        }
        out[9] = dur > 0 ? flips / dur : Double.NaN;
        return out;
    }

    /** Slowly to p (around the HIVE), then turn to heading h and settle. */
    private boolean goTo(Pose p, double h) {
        String was = leg;
        leg = was + "_setup";
        boolean ok = (Math.hypot(follower.pose().x() - p.x(), follower.pose().y() - p.y()) < 1.0
                || follow(route(follower.pose(), p, RETURN_IPS), 0))
                && turnTo(withH(p, h), 0) && settle();
        leg = was;
        return ok;
    }

    /** A straight full-speed path at a constant heading. */
    private static Path straight(Pose a, Pose b, double h) {
        return line(withH(a, h), withH(b, h)).constant(withH(b, h));
    }

    private static Pose withH(Pose p, double h) {
        return new Pose(p.x(), p.y(), h);
    }

    /** Turns in place to p (the heading controller), up to 2.5 s; scored as a spin. */
    private boolean turnTo(Pose p, int repeat) {
        follower.hold(p);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < 2.5) {
            loopOnce(repeat);
            if (outside) return false;
            double err = Math.toDegrees(Math.atan2(Math.sin(follower.pose().heading() - p.heading()),
                    Math.cos(follower.pose().heading() - p.heading())));
            if (Math.abs(err) < 2.0 && t.seconds() > 0.5) return true;
        }
        return opModeIsActive();
    }

    private boolean settle() {
        follower.hold(follower.pose());
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < SETTLE_MS) {
            loopOnce();
            if (outside) return false;
        }
        return opModeIsActive();
    }

    private boolean follow(Path p, int repeat) {
        if (repeat > 0 && capIps > 0) {
            p = p.with(config.maxVelocityConstraint.at(capIps));
        }
        follower.follow(p);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive()) {
            loopOnce(repeat);
            if (outside || gamepad1.bWasPressed() || !watchdog.ok() || t.seconds() > PATH_TIMEOUT_S) {
                follower.manual(DrivePowers.zero());
                return false;
            }
            if (t.milliseconds() > 100 && !follower.following()) return true;
        }
        return false;
    }

    /** Fixed power, no controller, then zero power and a settle. */
    private boolean open(DrivePowers powers, double ms, int repeat) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < ms) {
            follower.manual(powers);
            loopOnce(repeat);
            if (outside || !watchdog.ok()) {
                follower.manual(DrivePowers.zero());
                return false;
            }
        }
        follower.manual(DrivePowers.zero());
        t.reset();
        while (opModeIsActive() && t.milliseconds() < SETTLE_MS) {
            loopOnce(repeat);
            if (outside) return false;
        }
        return opModeIsActive() && watchdog.ok();
    }

    /**
     * At HOME, holding still: the pose from the HIVE tags (Pinpoint heading). Resets x / y to it; false
     * (stop) if the correction is over FIX_MAX_IN.
     */
    private boolean cameraFix(String next, int repeat) {
        if (!CAMERA_FIX || !camera.available()) {
            lastFix = camera.available() ? "off" : "NO CAMERA: " + camera.status();
            return opModeIsActive();
        }
        String was = leg;
        leg = "camera_fix";
        TagLocalizer tags = new TagLocalizer(FIX_READINGS);
        int frames = 0;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < FIX_S && tags.count() < FIX_READINGS) {
            loopOnce();
            if (outside) return false;
            HiveCamera.Frame f = camera.poll();
            if (f != null) {
                frames++;
                tags.add(f, follower.pose().heading());
            }
        }
        leg = was;
        Pose before = follower.pose();
        double hDeg = Math.toDegrees(before.heading());
        if (tags.count() < FIX_MIN_READINGS) {
            fixMisses++;
            lastFix = String.format(Locale.US, "NO TAG FIX before %s (%d readings, %d frames): odometry kept",
                    next, tags.count(), frames);
            fixLog.row(clock.seconds(), setName, next, repeat, before.x(), before.y(), hDeg, null, null, null,
                    tags.count(), frames, null, 0);
            return opModeIsActive();
        }
        double x = tags.x(), y = tags.y();
        double d = Math.hypot(x - before.x(), y - before.y());
        boolean apply = d <= FIX_MAX_IN;
        fixLog.row(clock.seconds(), setName, next, repeat, before.x(), before.y(), hDeg, x, y, d,
                tags.count(), frames, tags.ySpread(), apply ? 1 : 0);
        fixLog.flush();
        if (!apply) {
            lastFix = String.format(Locale.US, "!!! STOPPED: the camera puts John %.1f in from the odometry (%.1f, %.1f) "
                    + "vs (%.1f, %.1f): over FIX_MAX_IN %.0f. Check where he is.", d, x, y, before.x(), before.y(), FIX_MAX_IN);
            return false;
        }
        Pose fixed = new Pose(x, y, before.heading());
        follower.setPose(fixed);
        watchdog.poseSet();
        follower.hold(fixed);
        fixes++;
        fixMaxIn = Math.max(fixMaxIn, d);
        lastFix = String.format(Locale.US, "before %s: moved %.1f in (%+.1f, %+.1f), %d readings", next, d,
                x - before.x(), y - before.y(), tags.count());
        return opModeIsActive();
    }

    /** Back to HOME at RETURN_IPS (not scored: it is slower than FAST_IPS), then hold it. */
    private boolean driveBack() {
        String was = leg;
        leg = was + "_return";
        Pose here = follower.pose();
        // Turn in place to the start heading first: driving back while turning 90 deg swung John ~6-10 in
        // wide and into the fence twice (r3340, r3364, x -57.6)
        double dh = Math.atan2(Math.sin(here.heading() - start.heading()), Math.cos(here.heading() - start.heading()));
        if (Math.abs(dh) > Math.toRadians(10) && !turnTo(withH(here, start.heading()), 0)) {
            leg = was;
            return false;
        }
        here = follower.pose();
        boolean ok = Math.hypot(here.x() - home.x(), here.y() - home.y()) < 1.0
                || follow(route(here, home, RETURN_IPS), 0);
        follower.hold(home);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < SETTLE_MS) {
            loopOnce();
        }
        leg = was;
        return ok && watchdog.ok();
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

    private void loopOnce() {
        loopOnce(0);
    }

    /** The PEDRO_HEADER values for this loop (nulls where Pedro has nothing yet). */
    private Object[] pedroReport() {
        Object[] out = new Object[17];
        try {
            if (algo != null) {
                Map<String, Object> d = algo.debugData();
                out[0] = algo.isBraking() ? 1 : 0;
                out[1] = d.get("translationalError");
                out[2] = d.get("headingError");
                out[3] = d.get("tangentialSpeed");
                out[4] = d.get("remainingDistance");
                putVector(out, 5, d.get("normalFeedforward"));
                out[7] = d.get("headingFeedforward");
                putVector(out, 8, d.get("translationalVector"));
                putVector(out, 10, d.get("driveVector"));
                out[12] = d.get("headingPower");
            }
        } catch (RuntimeException ignored) {
            // before the first update some of it is not there yet
        }
        if (follower.drivetrain instanceof Mecanum) {
            Map<String, Object> m = ((Mecanum) follower.drivetrain).debug();
            out[13] = m.get("forward");
            out[14] = m.get("strafe");
            out[15] = m.get("turn");
            out[16] = m.get("powerScale");
        }
        for (int i = 0; i < out.length; i++) {
            if (out[i] instanceof Double) {
                out[i] = Math.round((Double) out[i] * 10000.0) / 10000.0;
            }
        }
        return out;
    }

    private static void putVector(Object[] out, int i, Object v) {
        if (v instanceof Vector2D) {
            out[i] = ((Vector2D) v).x();
            out[i + 1] = ((Vector2D) v).y();
        }
    }

    /** One loop: update, log, and score fast stretches (repeat 0 = not scored). */
    private void loopOnce(int repeat) {
        hubs.clear();
        follower.update();
        watchdog.check(follower);
        Pose p = follower.pose();
        Object[] pods = watchdog.podReadings();
        Object[] drv = DriveLog.readings(follower);
        Object[] pedro = pedroReport();
        double vx = num(pods[2]), vy = num(pods[3]), h = p.heading();
        double vFwd = vx * Math.cos(h) + vy * Math.sin(h), vLeft = -vx * Math.sin(h) + vy * Math.cos(h);
        double fl = num(drv[0]), fr = num(drv[1]), bl = num(drv[2]), br = num(drv[3]);
        double cFwd = (fl + fr + bl + br) / 4.0, cStrafe = (-fl + fr + bl - br) / 4.0, cTurn = (-fl + fr - bl + br) / 4.0;
        lastCmd[0] = cFwd;
        lastCmd[1] = cStrafe;
        lastCmd[2] = cTurn;
        double turnDps = num(pods[4]);
        boolean spinLeg = leg.equals("spin");
        double speed = Math.hypot(vx, vy);
        double nowMs = clock.milliseconds();

        // Fence: no walls on the practice field; leaving the safe area cuts the power at once
        double by = red ? -p.y() : p.y();   // blue frame: the blue half is y > 0, the C column y -24 to 0
        boolean inHive = Math.abs(p.x()) < ShootingZone.HIVE_HALF_X + HIVE_CLEAR_IN
                && Math.abs(p.y()) < ShootingZone.HIVE_HALF_Y + HIVE_CLEAR_IN;
        if (fenced && !outside && (Math.abs(p.x()) > SAFE_EDGE_IN || Math.abs(p.y()) > SAFE_EDGE_IN
                || by < MIN_Y_IN || inHive)) {
            outside = true;
            follower.manual(DrivePowers.zero());
        }

        // Score the fast stretches of scored legs
        boolean fast = repeat > 0 && !Double.isNaN(cFwd)
                && (spinLeg ? Math.abs(turnDps) > FAST_DPS : speed > FAST_IPS);
        if (fast && current == null) {
            current = new Wobble();
            current.startS = nowMs / 1000.0;
            current.axis = spinLeg ? "turn" : Math.abs(vFwd) >= Math.abs(vLeft) ? "fwd" : "strafe";
            stretchNo++;
        }
        if (current != null) {
            if (fast) {
                double c = current.axis.equals("turn") ? cTurn : current.axis.equals("fwd") ? cFwd : cStrafe;
                double v = current.axis.equals("turn") ? turnDps : current.axis.equals("fwd") ? vFwd : vLeft;
                current.window.addLast(new double[]{nowMs, c, v});
                while (!current.window.isEmpty() && nowMs - current.window.peekFirst()[0] > WOBBLE_WINDOW_MS) {
                    current.window.removeFirst();
                }
                double mc = 0, mv = 0;
                for (double[] s : current.window) {
                    mc += s[1];
                    mv += s[2];
                }
                mc /= current.window.size();
                mv /= current.window.size();
                current.sumCmd2 += (c - mc) * (c - mc);
                current.sumVel2 += (v - mv) * (v - mv);
                current.sumSpeed += current.axis.equals("turn") ? Math.abs(turnDps) : speed;
                current.n++;
            } else {
                finishStretch(repeat, nowMs);
            }
        }

        log.row(clock.seconds(), setName, leg, p.x(), p.y(), Math.toDegrees(h), pods[0], pods[1], pods[2], pods[3],
                pods[4], pods[5], drv[0], drv[1], drv[2], drv[3], drv[4], drv[5], current == null ? null : stretchNo,
                pedro[0], pedro[1], pedro[2], pedro[3], pedro[4], pedro[5], pedro[6], pedro[7], pedro[8], pedro[9],
                pedro[10], pedro[11], pedro[12], pedro[13], pedro[14], pedro[15], pedro[16]);
        if (nowMs % 250 < 25) {
            telemetry.addLine(String.format(Locale.US, "%s: %s, %.0f in/s; %s", setName, leg, speed, watchdog.state()));
            showScores();
            telemetry.update();
        }
    }

    /** A fast stretch ended: score it if it lasted long enough to mean something. */
    private void finishStretch(int repeat, double nowMs) {
        Wobble w = current;
        current = null;
        double dur = nowMs / 1000.0 - w.startS;
        if (w.n < 15 || dur < 0.3) {
            return;
        }
        double cmd = Math.sqrt(w.sumCmd2 / w.n), vel = Math.sqrt(w.sumVel2 / w.n);
        results.row(stretchNo, setName, leg, repeat, w.startS, dur, w.sumSpeed / w.n, w.axis, cmd, vel,
                battery.getVoltage());
        results.flush();
        String key = setName + (leg.startsWith("open") ? " (open loop)" : w.axis.equals("turn") ? " (spin, deg/s)" : "");
        Score s = scores.computeIfAbsent(key, k -> new Score());
        s.cmd += cmd;
        s.vel += vel;
        s.stretches++;
    }

    private void showScores() {
        telemetry.addLine(String.format(Locale.US, "Camera fix: %s (%d fixes, %d without tags, largest %.1f in)",
                lastFix, fixes, fixMisses, fixMaxIn));
        telemetry.addLine("set: power wobble | speed wobble in/s (fast stretches)");
        for (Map.Entry<String, Score> e : scores.entrySet()) {
            Score s = e.getValue();
            telemetry.addLine(String.format(Locale.US, "%s: %.3f | %.2f (%d)", e.getKey(), s.cmd / s.stretches,
                    s.vel / s.stretches, s.stretches));
        }
        if (!holdScores.isEmpty()) {
            telemetry.addLine("hold: heading p-p deg, Hz | position RMS in | flips/s;  kick: return s (settled), overshoot in");
            for (Map.Entry<String, HoldScore> e : holdScores.entrySet()) {
                HoldScore h = e.getValue();
                String hold = h.holds == 0 ? "-" : String.format(Locale.US, "%.2f, %.1f | %.2f | %.1f", h.headPp / h.holds,
                        h.headHz / h.holds, h.posRms / h.holds, h.flips / h.holds);
                String kick = h.kicks == 0 ? "-" : String.format(Locale.US, "%s (%d/%d), %.2f",
                        h.kicksSettled == 0 ? "never" : String.format(Locale.US, "%.2f", h.returnS / h.kicksSettled),
                        h.kicksSettled, h.kicks, h.overshoot / Math.max(1, h.moveKicks));
                telemetry.addLine(e.getKey() + ": hold " + hold + ";  kick " + kick);
            }
        }
    }

    private static double num(Object o) {
        return o instanceof Number ? ((Number) o).doubleValue() : Double.NaN;
    }
}
