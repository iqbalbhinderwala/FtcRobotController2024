package org.firstinspires.ftc.teamcode.John.Test;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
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

import java.util.ArrayDeque;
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
 * deg turns at HOME one way, four back: the heading controller alone), then OPEN-LOOP runs: fixed power,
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
 * "spL2.0 fpL0.45". Spins are scored on the turn: turn-power wobble and turn-rate wobble (deg/s).
 * A label may come first: "soft: spL2.0 fpL0.45". The current JohnTuning values are not changed.
 *
 * gamepad1: A start / pause between legs, B stop. Logs: r<run>_john_shake_<time>.csv (every loop),
 * r<run>_john_shake_results_<time>.csv (one row per fast stretch).
 */
@Config("JohnDriveShake")
@TeleOp(name = "[John] Drive Shake Test", group = "JohnTest")
public class DriveShakeTest extends LinearOpMode {

    public static String GAIN_SETS = "base;spL2.0;fpL0.45;spL2.0 fpL0.45;spL1.2 fpL0.35;hK3.5";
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
    public static double RETURN_IPS = 30;
    public static double PATH_TIMEOUT_S = 10;

    /**
     * Fence (robot center, blue frame): at most SAFE_EDGE_IN from the field center along x or y, y at least
     * MIN_Y_IN (the practice field ends at y = -24, the far edge of the C column: -24 + 9 keeps the whole
     * robot on it), and out of the HIVE + HIVE_CLEAR_IN.
     */
    public static double SAFE_EDGE_IN = 58.0;
    public static double MIN_Y_IN = -15.0;
    public static double HIVE_CLEAR_IN = 10.6;   // robot half width 8.6 + 2

    // Blue-side waypoints (FTC field coordinates; red = reflected through the field center). C1 (blue) is
    // (-62.4, 12) facing -y; the HIVE is 40 x 50 in at the center; y > 0 is the blue half.
    private static final double[] HOME = {-52.0, 44.0};
    private static final double[] LEFT = {-52.0, 44.0};
    private static final double[] RIGHT = {52.0, 44.0};
    // Diagonal beside the HIVE's corner, 55 in: crosses x = -30.6 (HIVE + fence) at y ~44 (fence at 35.6)
    private static final double[] DIAG_A = {-56.0, 14.0};
    private static final double[] DIAG_B = {-20.0, 56.0};

    private Follower follower;
    private OdometryWatchdog watchdog;
    private HubReads hubs;
    private CsvLog log, results;
    private VoltageSensor battery;
    private boolean red;
    private Pose start, home;
    private boolean fenced;   // the fence is on once John has reached HOME (C1 itself is at the edge)
    private boolean outside;
    private String setName = "init", leg = "init";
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
    private Wobble current;
    private int stretchNo;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubs = new HubReads(hardwareMap);
        follower = Constants.create(hardwareMap);
        watchdog = new OdometryWatchdog(hardwareMap, "shake");
        battery = hardwareMap.voltageSensor.iterator().next();
        AutoSettings settings = AutoSettings.loadFile();
        red = settings != null && settings.alliance() == AutoSettings.Alliance.RED;
        start = AutoSettings.startPose(red ? AutoSettings.Alliance.RED : AutoSettings.Alliance.BLUE,
                AutoSettings.StartTile.C1);
        String[] sets = GAIN_SETS.split(";");

        while (opModeInInit()) {
            telemetry.addLine("Drive Shake Test: place John at C1 as in the autonomous (" + (red ? "RED" : "BLUE")
                    + " from Game Setup). No balls. It stays on the blue half + the C tiles, off the edges and clear of the HIVE; "
                    + "leaving that area cuts the power. Keep the strip above the HIVE clear.");
            telemetry.addLine(String.format(Locale.US, "%d gain sets x %d repeats, about %.0f min. A start / pause, B stop.",
                    sets.length, REPEATS, sets.length * REPEATS * 1.1));
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        log = new CsvLog("john_shake", "t_s,set,leg,x,y,h_deg,pod_x,pod_y,pp_vx,pp_vy,pp_w_dps,pp_loop_us,"
                + DriveLog.HEADER + ",stretch");
        results = new CsvLog("john_shake_results", "stretch,set,leg,repeat,t_start_s,dur_s,mean_speed,axis,"
                + "cmd_wobble,speed_wobble,battery_v");   // speed in in/s, or deg/s for axis "turn"
        follower.setPose(start);
        watchdog.poseSet();
        follower.update();
        follower.hold(start);
        gamepad1.resetEdgeDetection();
        home = at(HOME);

        boolean running = false;
        outer:
        for (String raw : sets) {
            JohnGains g = parse(raw);
            if (g == null) {
                continue;
            }
            follower.setAlgorithm(new Foresight(Constants.foresightConfig(g)));
            follower.hold(start);
            for (int r = 1; r <= REPEATS; r++) {
                for (String name : new String[]{"forward", "strafe", "strafe_turn", "diagonal", "spin", "open_forward",
                        "open_strafe"}) {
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
                    leg = name;
                    if (!runLeg(name, r) || !driveBack()) {
                        follower.manual(DrivePowers.zero());
                        break outer;
                    }
                    if (gamepad1.aWasPressed()) running = false;   // pause after this leg
                }
            }
        }
        follower.setAlgorithm(new Foresight(Constants.foresightConfig()));
        follower.hold(follower.pose());
        if (outside) {
            telemetry.addLine("!!! STOPPED: John left the safe area (fence). Check where it is before driving.");
        }
        log.close();
        results.close();
        while (opModeIsActive()) {
            loopOnce();
            telemetry.addLine("Done. Results: " + results.fileName());
            showScores();
            telemetry.update();
        }
    }

    /** "label: spL2.0 fpL0.45" -> gains from JohnTuning with those changes; null if it does not parse. */
    private JohnGains parse(String raw) {
        String s = raw.trim();
        JohnGains g = JohnGains.current().copy();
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
                else return null;
            }
        } catch (NumberFormatException e) {
            return null;
        }
        setName = label;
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

    /** Back to HOME at RETURN_IPS (not scored: it is slower than FAST_IPS), then hold it. */
    private boolean driveBack() {
        String was = leg;
        leg = was + "_return";
        Pose here = follower.pose();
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
        return ips > 0 ? p.with(Constants.foresightConfig().maxVelocityConstraint.at(ips)) : p;
    }

    private Pose at(double[] blue) {
        return red ? new Pose(-blue[0], -blue[1], start.heading()) : new Pose(blue[0], blue[1], start.heading());
    }

    private void loopOnce() {
        loopOnce(0);
    }

    /** One loop: update, log, and score fast stretches (repeat 0 = not scored). */
    private void loopOnce(int repeat) {
        hubs.clear();
        follower.update();
        watchdog.check(follower);
        Pose p = follower.pose();
        Object[] pods = watchdog.podReadings();
        Object[] drv = DriveLog.readings(follower);
        double vx = num(pods[2]), vy = num(pods[3]), h = p.heading();
        double vFwd = vx * Math.cos(h) + vy * Math.sin(h), vLeft = -vx * Math.sin(h) + vy * Math.cos(h);
        double fl = num(drv[0]), fr = num(drv[1]), bl = num(drv[2]), br = num(drv[3]);
        double cFwd = (fl + fr + bl + br) / 4.0, cStrafe = (-fl + fr + bl - br) / 4.0, cTurn = (-fl + fr - bl + br) / 4.0;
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
                pods[4], pods[5], drv[0], drv[1], drv[2], drv[3], drv[4], drv[5], current == null ? null : stretchNo);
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
        telemetry.addLine("set: power wobble | speed wobble in/s (fast stretches)");
        for (Map.Entry<String, Score> e : scores.entrySet()) {
            Score s = e.getValue();
            telemetry.addLine(String.format(Locale.US, "%s: %.3f | %.2f (%d)", e.getKey(), s.cmd / s.stretches,
                    s.vel / s.stretches, s.stretches));
        }
    }

    private static double num(Object o) {
        return o instanceof Number ? ((Number) o).doubleValue() : Double.NaN;
    }
}
