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
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Auto.AutoSettings;
import org.firstinspires.ftc.teamcode.John.Pedro.Constants;
import org.firstinspires.ftc.teamcode.John.Pedro.DriveLog;
import org.firstinspires.ftc.teamcode.John.Pedro.OdometryWatchdog;
import org.firstinspires.ftc.teamcode.John.RobotGeometry;
import org.firstinspires.ftc.teamcode.John.ShootingZone;
import org.firstinspires.ftc.teamcode.John.Util.Battery;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;
import org.firstinspires.ftc.teamcode.John.Util.HubReads;
import org.firstinspires.ftc.teamcode.John.Util.VisionLog;
import org.firstinspires.ftc.teamcode.John.Vision.HiveCamera;
import org.firstinspires.ftc.teamcode.John.Vision.HiveTags;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.TreeSet;

/**
 * Vision Survey (VISION_FUSION.md; no balls, practice field: blue half + the C column, blue HIVE only).
 *
 * John drives slowly from spot to spot around each tag cluster of the blue HIVE and records the camera
 * standing still at 3 headings per spot (camera on the cluster, then SIDE_OFF_DEG to each side), so
 * the camera's error can be mapped against distance, viewing angle and where the tags are in the
 * image. After each ring of spots John drives to PUSH_GAP_IN in front of a mark and a person pushes
 * him onto it and presses X: the odometry's error there is logged (how far the reference drifted) and
 * the pose is reset to the mark.
 *
 * Route (the one simulated in the Vision Survey artifact, 2026-12-17):
 *  1. Far cluster from D6 (the blue Auto start = red C1 reflected; far CELL up, as at a match start).
 *  2. Motion passes on the far tags (latency, blur): straight passes at PASS_IPS, turn sweeps.
 *  3. Exposure (optional, EXPOSURE_SECTION): the straight passes again on pipeline EXPOSURE_PIPELINE.
 *  4. Drive around the HIVE (blue side), push onto D1 (the audience-wall mirror of D6); a person tips
 *     the HIVE (audience CELL up; the app waits until the camera agrees); the audience cluster from D1.
 *  5. Beside the HIVE: both clusters from spots between them, both CELL states, and a tip recorded
 *     while it happens.
 * Both sides, because John faces opposite ways: errors fixed on the camera flip sign, errors fixed on
 * the field don't, so the analysis can tell them apart. The lens position measured by hand
 * (MEASURED_*, set from the Dashboard before the run) is logged as the check on the fitted values.
 *
 * Spots keep the robot center at y >= MIN_Y, y <= MAX_Y, |x| <= MAX_X and outside the HIVE box
 * (ShootingZone: the whole frame of both HIVES + the robot + HIVE_CLEARANCE_IN); drives go around
 * the HIVE on the blue side (ShootingZone.route), never along the midline next to it.
 *
 * gamepad1: hold Y = John moves (release: he stops and waits); X = the person's step is done (push,
 * tip); A = accept a tip the camera could not confirm; B = stop. START_SECTION starts later (D6 for
 * 1-3, D1 for 4-5).
 *
 * Logs: r<run>_john_vision_survey_<time>.csv (VisionLog: every camera frame, shot = the step's label),
 * r<run>_john_vision_survey_steps_<time>.csv (one row per step: targets, pose, frames, push errors,
 * the camera values used and measured), r<run>_john_vision_survey_loop_<time>.csv (every loop: pose,
 * velocities, pods, wheel powers: for the latency fit of the motion passes).
 */
@Config("JohnVisionSurvey")
@TeleOp(name = "[John] Vision Survey", group = "JohnTest")
public class VisionSurvey extends LinearOpMode {

    public static int START_SECTION = 1;
    /** Full grid: 30..70 in x -30..60 deg every 15; else 35/50/65 x -30/0/30/60. */
    public static boolean FULL_GRID = true;
    public static boolean EXPOSURE_SECTION = true;
    public static int EXPOSURE_PIPELINE = 1;
    public static double DRIVE_IPS = 25;
    /**
     * Stall check (2026-12-17: at 12 in/s the first strafe out of D6 stayed in the strafe dead zone,
     * motors clicking): Y held, more than STALL_S into the path, under STALL_IPS and STALL_FAR_IN from
     * the end -> the path is restarted STALL_STEP times faster, up to MAX_IPS (noted in the steps log).
     */
    public static double STALL_S = 0.6, STALL_IPS = 3.0, STALL_FAR_IN = 3.0, STALL_STEP = 1.5, MAX_IPS = 35;
    public static double TURN_DPS = 45;
    public static double SETTLE_MS = 500;
    public static double RECORD_MS = 2500;
    public static double SIDE_OFF_DEG = 15;
    public static double PUSH_GAP_IN = 6;
    public static double TIP_RECORD_MS = 10000;
    public static double TIP_CHECK_MS = 1500;
    public static double MIN_Y = -15, MAX_Y = 58, MAX_X = 58;
    public static double PASS_X = -55, PASS_Y0 = -10, PASS_Y1 = 50;
    public static String PASS_IPS = "10,20,30";
    public static String SWEEP_DPS = "30,60,90,120";
    public static double SWEEP_DEG = 25;
    public static double PATH_TIMEOUT_S = 40;
    /** Still for the log: below these speeds. */
    public static double STILL_IPS = 0.5, STILL_DPS = 2;

    /** Camera mount measured by hand on the robot (NaN = not measured): the check on the fitted values. */
    public static double MEASURED_FORWARD_IN = Double.NaN;
    public static double MEASURED_LEFT_IN = Double.NaN;
    public static double MEASURED_HEIGHT_IN = Double.NaN;
    public static double MEASURED_YAW_DEG = Double.NaN;
    public static double MEASURED_PITCH_DEG = Double.NaN;

    private enum Kind { DRIVE, TURN, RECORD, PUSH, TIP, TIP_RECORD, PASS, SWEEP, PIPELINE }

    /** One step of the plan. Poses in FTC field inches / degrees. */
    private static final class Step {
        int n, section;
        Kind kind;
        String label;
        double x, y, hDeg, ips, dps;
        Pose mark;
        String markName;
        int pipeline;
        boolean audUp;          // TIP: the state asked for; others: the state expected
        double[] cluster;       // x, y of the cluster the camera aims at (null: none)

        Step(Kind kind, String label) {
            this.kind = kind;
            this.label = label;
        }
    }

    private static final String[] SECTION_NAMES = {"",
            "1. Far cluster, from D6", "2. Motion passes", "3. Exposure (optional)",
            "4. Audience cluster, from D1", "5. Beside the HIVE"};

    private Follower follower;
    private ForesightConfig foresight;
    private OdometryWatchdog watchdog;
    private HiveCamera camera;
    private HubReads hubs;
    private VisionLog vlog;
    private CsvLog steps, loop;
    private final ElapsedTime clock = new ElapsedTime();
    private Pose d6, d1;
    private Step current;
    private boolean recording;
    private int stepFrames, stepTagFrames;
    private final TreeSet<Integer> stepIds = new TreeSet<>();
    private boolean stopped;
    private String prompt = "";

    // ---- Plan -----------------------------------------------------------------------------------

    private final List<Step> plan = new ArrayList<>();
    private int section;
    private double px, py, ph;   // planned pose while building
    private boolean pAudUp;

    private void add(Step s) {
        s.section = section;
        s.audUp = s.kind == Kind.TIP ? s.audUp : pAudUp;
        s.n = plan.size() + 1;
        plan.add(s);
    }

    private void planDrive(double x, double y, String label) {
        Step s = new Step(Kind.DRIVE, label);
        s.x = x;
        s.y = y;
        s.hDeg = ph;
        s.ips = DRIVE_IPS;
        add(s);
        px = x;
        py = y;
    }

    private void planTurn(double hDeg, String label, double[] cluster) {
        Step s = new Step(Kind.TURN, label);
        s.x = px;
        s.y = py;
        s.hDeg = hDeg;
        s.dps = TURN_DPS;
        s.cluster = cluster;
        add(s);
        ph = hDeg;
    }

    private void planRecord(String label, double[] cluster) {
        Step s = new Step(Kind.RECORD, label);
        s.x = px;
        s.y = py;
        s.hDeg = ph;
        s.cluster = cluster;
        add(s);
    }

    private void planSpot(double x, double y, double[] cl, String label) {
        double h0 = aimAt(x, y, cl[0], cl[1]);
        planDrive(x, y, "drive to " + label);
        double[] offs = {0, SIDE_OFF_DEG, -SIDE_OFF_DEG};
        String[] names = {"centered", "tags right", "tags left"};
        for (int i = 0; i < 3; i++) {
            planTurn(wrapDeg(h0 + offs[i]), "turn " + label + " " + names[i], cl);
            planRecord(label + " " + names[i], cl);
        }
    }

    private void planPush(Pose mark, String name) {
        double s = Math.signum(mark.x());
        planDrive(mark.x() - s * PUSH_GAP_IN, mark.y(), "drive toward " + name);
        planTurn(Math.toDegrees(mark.heading()), "turn to the " + name + " heading", null);
        Step p = new Step(Kind.PUSH, "push onto " + name);
        p.mark = mark;
        p.markName = name;
        p.x = mark.x();
        p.y = mark.y();
        p.hDeg = Math.toDegrees(mark.heading());
        add(p);
        px = mark.x();
        py = mark.y();
        ph = p.hDeg;
    }

    private void planTip(boolean audUp) {
        Step s = new Step(Kind.TIP, "tip: " + (audUp ? "audience" : "far") + " CELL up");
        s.audUp = audUp;
        add(s);
        pAudUp = audUp;
    }

    private void planRings(boolean aud, Pose mark, String name) {
        double[] cl = {HiveTags.cellX(aud, true), HiveTags.HIVE_Y};
        double s = aud ? 1 : -1;
        double[] ds = FULL_GRID ? new double[]{30, 40, 50, 60, 70} : new double[]{35, 50, 65};
        double[] as = FULL_GRID ? new double[]{-30, -15, 0, 15, 30, 45, 60} : new double[]{-30, 0, 30, 60};
        List<List<double[]>> rings = new ArrayList<>();
        for (double d : ds) {
            List<double[]> ring = new ArrayList<>();
            for (double a : as) {
                double x = cl[0] + s * d * Math.cos(Math.toRadians(a)), y = cl[1] + d * Math.sin(Math.toRadians(a));
                if (okSpot(x, y)) ring.add(new double[]{x, y, d, a});
            }
            if (ring.isEmpty()) continue;
            if (ring.size() < 2 && !rings.isEmpty()) {
                rings.get(rings.size() - 1).addAll(ring);   // a lone spot shares the ring before's push
            } else {
                rings.add(ring);
            }
        }
        for (int r = 0; r < rings.size(); r++) {
            List<double[]> ring = rings.get(r);
            if (r % 2 == 1) java.util.Collections.reverse(ring);
            for (double[] p : ring) {
                planSpot(p[0], p[1], cl, String.format(Locale.US, "%s %.0fin %+.0fdeg", aud ? "aud" : "far", p[2], p[3]));
            }
            planPush(mark, name);
        }
    }

    private void planPasses(String pre) {
        double[] cl = {HiveTags.cellX(false, true), HiveTags.HIVE_Y};
        planDrive(PASS_X, PASS_Y0, "drive to the pass line");
        double hp = aimAt(PASS_X, (PASS_Y0 + PASS_Y1) / 2.0, cl[0], cl[1]);
        planTurn(hp, "turn on the far cluster", cl);
        for (String v : PASS_IPS.split(",")) {
            double ips = Double.parseDouble(v.trim());
            for (int dir = 0; dir < 2; dir++) {
                double y1 = dir == 0 ? PASS_Y1 : PASS_Y0;
                Step s = new Step(Kind.PASS, String.format(Locale.US, "%spass %.0f ips %s", pre, ips, dir == 0 ? "out" : "back"));
                s.x = PASS_X;
                s.y = y1;
                s.hDeg = hp;
                s.ips = ips;
                s.cluster = cl;
                add(s);
                py = y1;
            }
        }
    }

    private void buildPlan() {
        plan.clear();
        double[] farCl = {HiveTags.cellX(false, true), HiveTags.HIVE_Y};
        // 1-3 start on D6 (far CELL up), 4-5 on D1
        Pose start = START_SECTION >= 4 ? d1 : d6;
        px = start.x();
        py = start.y();
        ph = Math.toDegrees(start.heading());
        pAudUp = START_SECTION >= 5;
        if (START_SECTION <= 1) {
            section = 1;
            planRings(false, d6, "D6");
        }
        if (START_SECTION <= 2) {
            section = 2;
            planPasses("");
            planDrive(PASS_X, HiveTags.HIVE_Y, "drive to the turn spot");
            double h0 = aimAt(PASS_X, HiveTags.HIVE_Y, farCl[0], farCl[1]);
            planTurn(h0, "turn on the far cluster", farCl);
            for (String w : SWEEP_DPS.split(",")) {
                Step s = new Step(Kind.SWEEP, String.format(Locale.US, "sweep +-%.0fdeg at %s dps", SWEEP_DEG, w.trim()));
                s.x = px;
                s.y = py;
                s.hDeg = h0;
                s.dps = Double.parseDouble(w.trim());
                s.cluster = farCl;
                add(s);
            }
        }
        if (START_SECTION <= 3 && EXPOSURE_SECTION) {
            section = 3;
            Step on = new Step(Kind.PIPELINE, "pipeline " + EXPOSURE_PIPELINE);
            on.pipeline = EXPOSURE_PIPELINE;
            add(on);
            planPasses("p" + EXPOSURE_PIPELINE + " ");
            Step off = new Step(Kind.PIPELINE, "pipeline " + HiveCamera.PIPELINE);
            off.pipeline = HiveCamera.PIPELINE;
            add(off);
        }
        if (START_SECTION <= 4) {
            section = 4;
            if (START_SECTION < 4) planPush(d1, "D1");   // around the HIVE (blue side); checks the passes + the drive
            planTip(true);
            planRings(true, d1, "D1");
        }
        section = 5;
        if (START_SECTION == 5) planTip(true);   // make sure: audience CELL up
        double[][] side = {{15, 50}, {0, 50}, {-15, 50}};
        for (int round = 0; round < 2; round++) {
            String st = pAudUp ? "aud up" : "far up";
            for (double[] p : side) {
                planDrive(p[0], p[1], "drive beside the HIVE");
                for (boolean aud : new boolean[]{true, false}) {
                    double[] cl = {HiveTags.cellX(aud, pAudUp == aud), HiveTags.HIVE_Y};
                    planTurn(aimAt(p[0], p[1], cl[0], cl[1]), "turn to the " + (aud ? "aud" : "far") + " cluster", cl);
                    planRecord(String.format(Locale.US, "beside %.0f,%.0f %s cluster, %s", p[0], p[1], aud ? "aud" : "far", st), cl);
                }
            }
            if (round == 0) planTip(false);
        }
        planDrive(side[1][0], side[1][1], "drive beside the HIVE");
        double[] audDown = {HiveTags.cellX(true, false), HiveTags.HIVE_Y};
        planTurn(aimAt(side[1][0], side[1][1], audDown[0], audDown[1]), "turn to the aud cluster", audDown);
        Step tr = new Step(Kind.TIP_RECORD, "tip in progress (to aud up)");
        tr.x = px;
        tr.y = py;
        tr.hDeg = ph;
        tr.cluster = audDown;
        add(tr);
        pAudUp = true;
        planPush(d1, "D1");
    }

    // ---- Geometry -------------------------------------------------------------------------------

    private static double hiveBoxGrow() {
        return Math.hypot(RobotGeometry.LENGTH_IN, RobotGeometry.WIDTH_IN) / 2.0 + ShootingZone.HIVE_CLEARANCE_IN;
    }

    private static boolean okSpot(double x, double y) {
        double g = hiveBoxGrow();
        boolean inHive = Math.abs(x) < ShootingZone.HIVE_HALF_X + g && Math.abs(y) < ShootingZone.HIVE_HALF_Y + g;
        return y >= MIN_Y && y <= MAX_Y && Math.abs(x) <= MAX_X && !inHive;
    }

    /** Robot heading (deg) that puts the camera's axis on (tx, ty) from a robot center at (x, y). */
    private static double aimAt(double x, double y, double tx, double ty) {
        double h = Math.toDegrees(Math.atan2(ty - y, tx - x)) - HiveCamera.YAW_DEG;
        for (int i = 0; i < 4; i++) {
            double r = Math.toRadians(h);
            double lx = x + HiveCamera.FORWARD_IN * Math.cos(r) - HiveCamera.LEFT_IN * Math.sin(r);
            double ly = y + HiveCamera.FORWARD_IN * Math.sin(r) + HiveCamera.LEFT_IN * Math.cos(r);
            h = Math.toDegrees(Math.atan2(ty - ly, tx - lx)) - HiveCamera.YAW_DEG;
        }
        return wrapDeg(h);
    }

    // ---- Run ------------------------------------------------------------------------------------

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubs = new HubReads(hardwareMap);
        foresight = Constants.foresightConfig();
        follower = Constants.create(hardwareMap, foresight);
        watchdog = new OdometryWatchdog(hardwareMap, "vision_survey");
        camera = new HiveCamera(hardwareMap);
        d6 = AutoSettings.startPose(AutoSettings.Alliance.BLUE, AutoSettings.StartTile.C1);
        d1 = new Pose(-d6.x(), d6.y(), d6.heading() + Math.PI);

        while (opModeInInit()) {
            hubs.clear();
            HiveCamera.Frame f = camera.poll();
            boolean onD1 = START_SECTION >= 4;
            telemetry.addLine("VISION SURVEY (no balls). Practice field, blue HIVE.");
            telemetry.addLine(String.format(Locale.US, "Start at section %d: place John on the %s mark %s.",
                    START_SECTION, onD1 ? "D1" : "D6", onD1 ? "(audience wall, mirror of D6)" : "as for the blue Auto"));
            telemetry.addLine("HIVE: " + (START_SECTION >= 5 ? "audience CELL up." : "FAR CELL up (match start)."));
            telemetry.addLine("Camera now: " + hiveState(f) + "  " + camera.status());
            telemetry.addLine(cameraValues());
            telemetry.addLine(measuredValues());
            telemetry.addLine(Battery.text(Battery.read(hardwareMap)));
            telemetry.addLine("Hold Y = John moves. X = person step done. A = accept unconfirmed tip. B = stop.");
            telemetry.update();
        }
        if (isStopRequested()) {
            camera.stop();
            watchdog.close();
            return;
        }
        buildPlan();
        int run = CsvLog.nextRunNumber();
        vlog = new VisionLog("survey");
        steps = new CsvLog("john_vision_survey_steps", "n,section,kind,label,t0_s,t1_s,tx,ty,th_deg,x,y,h_deg,"
                + "aud_up,frames,tag_frames,ids,err_x,err_y,err_h_deg,note");
        loop = new CsvLog("john_vision_survey_loop", "t_s,step,kind,x,y,h_deg,vx,vy,w_dps,pod_x,pod_y,pp_vx,pp_vy,"
                + "pp_w_dps,pp_loop_us," + DriveLog.HEADER + ",frame_ids");
        steps.row(0, START_SECTION, "camera", "JohnCamera in use", null, null, null, null, null, null, null, null,
                null, null, null, null, null, null, null, cameraValues());
        steps.row(0, START_SECTION, "measured", "hand-measured mount", null, null, null, null, null, null, null, null,
                null, null, null, null, null, null, null, measuredValues());
        steps.row(0, START_SECTION, "plan", "plan", null, null, null, null, null, null, null, null, null, null, null,
                null, null, null, null, String.format(Locale.US, "%d steps, full grid %b, exposure %b, battery %.2f V",
                        plan.size(), FULL_GRID, EXPOSURE_SECTION, Battery.read(hardwareMap)));
        steps.flush();

        Pose start = START_SECTION >= 4 ? d1 : d6;
        follower.setPose(start);
        watchdog.poseSet();
        follower.update();
        follower.hold(start);
        gamepad1.resetEdgeDetection();
        clock.reset();

        for (Step s : plan) {
            if (!opModeIsActive() || stopped) break;
            current = s;
            stepFrames = 0;
            stepTagFrames = 0;
            stepIds.clear();
            double t0 = clock.seconds();
            String note = "";
            double[] err = null;
            boolean ok;
            switch (s.kind) {
                case DRIVE:
                    ok = drive(s);
                    note = boostNote;
                    break;
                case TURN:
                    ok = turn(s.hDeg, s.dps, true);
                    break;
                case RECORD:
                    ok = record(s);
                    break;
                case PUSH:
                    err = push(s);
                    ok = err != null;
                    break;
                case TIP:
                    note = tip(s);
                    ok = note != null;
                    break;
                case TIP_RECORD:
                    ok = tipRecord(s);
                    break;
                case PASS:
                    ok = pass(s);
                    note = (ok ? "" : "interrupted ") + boostNote;
                    break;
                case SWEEP:
                    ok = sweep(s);
                    break;
                case PIPELINE:
                    camera.pipeline(s.pipeline);
                    ok = waitMs(500);
                    break;
                default:
                    ok = true;
            }
            Pose p = follower.pose();
            steps.row(s.n, s.section, s.kind.name().toLowerCase(Locale.US), s.label, t0, clock.seconds(),
                    s.kind == Kind.PIPELINE || s.kind == Kind.TIP ? null : s.x,
                    s.kind == Kind.PIPELINE || s.kind == Kind.TIP ? null : s.y,
                    s.kind == Kind.PIPELINE || s.kind == Kind.TIP ? null : s.hDeg,
                    p.x(), p.y(), Math.toDegrees(p.heading()), s.audUp ? 1 : 0, stepFrames, stepTagFrames,
                    ids(), err == null ? null : err[0], err == null ? null : err[1], err == null ? null : err[2],
                    ok ? note : "stopped " + note);
            steps.flush();
            if (!ok) break;
        }
        camera.pipeline(HiveCamera.PIPELINE);
        follower.manual(DrivePowers.zero());
        String files = steps.fileName();
        steps.close();
        loop.close();
        vlog.close();
        watchdog.close();
        camera.stop();
        while (opModeIsActive()) {
            hubs.clear();
            telemetry.addLine((stopped ? "Stopped" : "Done") + " at step " + (current == null ? 0 : current.n) + " / "
                    + plan.size() + " (run " + run + ").");
            telemetry.addLine("Steps: " + files);
            telemetry.update();
        }
    }

    // ---- Step handlers --------------------------------------------------------------------------

    /** Drive (route around the HIVE on the blue side) at the step's speed, only while Y is held. */
    private boolean drive(Step s) {
        Pose target = new Pose(s.x, s.y, follower.pose().heading());
        if (dist(follower.pose(), target) < 0.5) return true;
        return followHeld(ips -> route(follower.pose(), target, ips), s.ips, target, "drive");
    }

    private boolean pass(Step s) {
        Pose target = new Pose(s.x, s.y, Math.toRadians(s.hDeg));
        recording = true;
        boolean ok = followHeld(ips -> {
            Pose a = follower.pose();
            return line(new Pose(a.x(), a.y(), target.heading()), target).constant(target)
                    .with(foresight.maxVelocityConstraint.at(ips));
        }, s.ips, target, "pass");
        recording = false;
        return ok;
    }

    private interface PathMaker {
        Path make(double ips);
    }

    /** The last drive / pass's stall boosts ("" if none), for the steps log. */
    private String boostNote = "";

    private boolean followHeld(PathMaker maker, double ips0, Pose target, String what) {
        boolean active = false;
        double ips = ips0;
        boostNote = "";
        ElapsedTime t = new ElapsedTime();
        ElapsedTime total = new ElapsedTime();
        while (opModeIsActive()) {
            loopOnce();
            if (gamepad1.bWasPressed()) return halt();
            if (!watchdog.ok()) return fail("odometry: " + watchdog.reason());
            if (!gamepad1.y) {
                if (active) {
                    follower.hold(follower.pose());   // stop and wait
                    active = false;
                }
                prompt = "HOLD Y to " + what;
                total.reset();
                continue;
            }
            prompt = what + "...";
            if (!active) {
                follower.follow(maker.make(ips));
                active = true;
                t.reset();
            }
            if (t.milliseconds() > 150 && !follower.following()) {
                return true;
            }
            Velocity v = follower.velocity();
            if (t.seconds() > STALL_S && Math.hypot(v.vx, v.vy) < STALL_IPS && dist(follower.pose(), target) > STALL_FAR_IN
                    && ips < MAX_IPS - 1e-6) {
                ips = Math.min(MAX_IPS, ips * STALL_STEP);   // not moving: ask for more speed
                boostNote = String.format(Locale.US, "stalled: boosted to %.0f ips", ips);
                follower.follow(maker.make(ips));
                t.reset();
            }
            if (total.seconds() > PATH_TIMEOUT_S) return fail("path timeout");
        }
        return false;
    }

    /** Turn in place to hDeg at dps (a ramped held heading), only while Y is held. */
    private boolean turn(double hDeg, double dps, boolean needY) {
        Pose p0 = follower.pose();
        double x = p0.x(), y = p0.y();
        double target = hDeg;
        double cmd = Math.toDegrees(p0.heading());
        ElapsedTime dt = new ElapsedTime();
        ElapsedTime total = new ElapsedTime();
        while (opModeIsActive()) {
            loopOnce();
            if (gamepad1.bWasPressed()) return halt();
            if (!watchdog.ok()) return fail("odometry: " + watchdog.reason());
            double step = dps * dt.seconds();
            dt.reset();
            if (needY && !gamepad1.y) {
                prompt = "HOLD Y to turn";
                cmd = Math.toDegrees(follower.pose().heading());
                follower.hold(new Pose(x, y, Math.toRadians(cmd)));
                total.reset();
                continue;
            }
            prompt = "turning...";
            double rem = wrapDeg(target - cmd);
            cmd += Math.signum(rem) * Math.min(Math.abs(rem), step);
            follower.hold(new Pose(x, y, Math.toRadians(cmd)));
            double err = Math.abs(wrapDeg(target - Math.toDegrees(follower.pose().heading())));
            if (Math.abs(rem) < 1e-6 && err < 1.5 && Math.abs(Math.toDegrees(follower.velocity().omega)) < 5) return true;
            if (total.seconds() > PATH_TIMEOUT_S) return fail("turn timeout");
        }
        return false;
    }

    private boolean sweep(Step s) {
        recording = true;
        boolean ok = true;
        for (int k = 0; k < 4 && ok; k++) {
            ok = turn(wrapDeg(s.hDeg + (k % 2 == 0 ? SWEEP_DEG : -SWEEP_DEG)), s.dps, true);
        }
        recording = false;
        return ok && turn(s.hDeg, TURN_DPS, true);
    }

    /** Settle, then RECORD_MS of frames standing still (no Y needed: John holds his pose). */
    private boolean record(Step s) {
        follower.hold(follower.pose());
        if (!waitMs(SETTLE_MS)) return false;
        stepFrames = 0;
        stepTagFrames = 0;
        stepIds.clear();
        recording = true;
        boolean ok = waitMs(RECORD_MS);
        recording = false;
        return ok;
    }

    /** Motors off; the person pushes John onto the mark and presses X. Returns the odometry error. */
    private double[] push(Step s) {
        follower.manual(DrivePowers.zero());
        while (opModeIsActive()) {
            loopOnce();
            follower.manual(DrivePowers.zero());
            if (gamepad1.bWasPressed()) {
                halt();
                return null;
            }
            prompt = "PERSON: push John onto the " + s.markName + " mark (camera side centered on it), then X";
            if (gamepad1.xWasPressed()) break;
        }
        if (!opModeIsActive()) return null;
        Pose p = follower.pose();
        double[] err = {p.x() - s.mark.x(), p.y() - s.mark.y(), wrapDeg(Math.toDegrees(p.heading() - s.mark.heading()))};
        follower.setPose(s.mark);
        watchdog.poseSet();
        follower.update();
        follower.hold(s.mark);
        return err;
    }

    /** The person tips the HIVE and presses X; the camera must agree (or A accepts it anyway). */
    private String tip(Step s) {
        String want = s.audUp ? "AUDIENCE" : "FAR";
        follower.hold(follower.pose());
        String seen = "";
        while (opModeIsActive()) {
            loopOnce();
            if (gamepad1.bWasPressed()) {
                halt();
                return null;
            }
            prompt = "PERSON: make the " + want + " CELL up, then X" + (seen.isEmpty() ? "" : " (camera: " + seen + ")");
            if (gamepad1.aWasPressed()) return "accepted without camera (" + seen + ")";
            if (gamepad1.xWasPressed()) {
                Boolean audUp = hiveCheck(TIP_CHECK_MS);
                if (audUp == null) {
                    seen = "no tag seen; A accepts";
                } else if (audUp == s.audUp) {
                    return "camera agrees";
                } else {
                    seen = "sees the " + (audUp ? "audience" : "far") + " CELL up";
                }
            }
        }
        return null;
    }

    private boolean tipRecord(Step s) {
        follower.hold(follower.pose());
        while (opModeIsActive()) {
            loopOnce();
            if (gamepad1.bWasPressed()) return halt();
            prompt = "PERSON: press X, then tip the HIVE SLOWLY to audience CELL up (recording "
                    + Math.round(TIP_RECORD_MS / 1000) + " s)";
            if (gamepad1.xWasPressed()) break;
        }
        recording = true;
        prompt = "recording the tip...";
        boolean ok = waitMs(TIP_RECORD_MS);
        recording = false;
        return ok;
    }

    // ---- Camera checks --------------------------------------------------------------------------

    /** Which CELL is up from the tag heights seen over ms: true = audience, null = no tag. */
    private Boolean hiveCheck(double ms) {
        int aud = 0, far = 0;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < ms) {
            HiveCamera.Frame f = loopOnce();
            if (f == null) continue;
            for (HiveCamera.Tag tag : f.tags) {
                if (HiveTags.red(tag.id)) continue;
                boolean up = HiveTags.isUp(tag.up);
                boolean audienceUp = HiveTags.audience(tag.id) == up;
                if (audienceUp) aud++;
                else far++;
            }
        }
        if (aud + far == 0) return null;
        return aud >= far;
    }

    private String hiveState(HiveCamera.Frame f) {
        if (f == null) return "(no new frame)";
        int aud = 0, far = 0;
        for (HiveCamera.Tag tag : f.tags) {
            if (HiveTags.red(tag.id)) continue;
            if (HiveTags.audience(tag.id) == HiveTags.isUp(tag.up)) aud++;
            else far++;
        }
        if (aud + far == 0) return "no blue tags";
        return (aud >= far ? "audience" : "far") + " CELL up (tags " + f.ids() + ")";
    }

    // ---- Loop -----------------------------------------------------------------------------------

    private HiveCamera.Frame loopOnce() {
        hubs.clear();
        follower.update();
        watchdog.check(follower);
        HiveCamera.Frame f = camera.poll();
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        boolean still = Math.hypot(v.vx, v.vy) < STILL_IPS && Math.abs(Math.toDegrees(v.omega)) < STILL_DPS;
        String label = current == null ? "start" : "s" + current.n + " " + current.label;
        if (vlog != null) {
            vlog.frame(clock.seconds(), f, p, v, still, recording, false, false, label);
        }
        if (f != null && recording) {
            stepFrames++;
            if (!f.tags.isEmpty()) stepTagFrames++;
            for (HiveCamera.Tag tag : f.tags) stepIds.add(tag.id);
        }
        if (loop != null) {
            Object[] pods = watchdog.podReadings();
            Object[] drv = DriveLog.readings(follower);
            loop.row(clock.seconds(), current == null ? 0 : current.n, current == null ? "" : current.kind.name().toLowerCase(Locale.US),
                    p.x(), p.y(), Math.toDegrees(p.heading()), v.vx, v.vy, Math.toDegrees(v.omega), pods[0], pods[1],
                    pods[2], pods[3], pods[4], pods[5], drv[0], drv[1], drv[2], drv[3], drv[4], drv[5],
                    f == null ? null : f.ids());
        }
        if (current != null) {
            telemetry.addLine(String.format(Locale.US, "%s   step %d / %d", SECTION_NAMES[current.section], current.n, plan.size()));
            telemetry.addLine(current.label);
            telemetry.addLine(">> " + prompt);
            telemetry.addLine(String.format(Locale.US, "Pose (%.1f, %.1f) %.0f deg; %s", p.x(), p.y(),
                    Math.toDegrees(p.heading()), watchdog.state()));
            telemetry.addLine("Tags: " + (camera.last() == null ? "none" : camera.last().ids())
                    + (recording ? String.format(Locale.US, "   recording: %d frames, %d with tags", stepFrames, stepTagFrames) : ""));
            telemetry.addLine("Y move, X person step done, A accept tip, B stop");
            telemetry.update();
        }
        return f;
    }

    private boolean waitMs(double ms) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < ms) {
            loopOnce();
            if (gamepad1.bWasPressed()) return halt();
            if (!watchdog.ok()) return fail("odometry: " + watchdog.reason());
        }
        return opModeIsActive();
    }

    private boolean halt() {
        stopped = true;
        follower.hold(follower.pose());
        return false;
    }

    private boolean fail(String why) {
        follower.manual(DrivePowers.zero());
        prompt = "STOPPED: " + why;
        stopped = true;
        return false;
    }

    // ---- Helpers --------------------------------------------------------------------------------

    /** Route around the HIVE (blue side for blue), constant heading. */
    private Path route(Pose from, Pose to, double ips) {
        List<double[]> pts = ShootingZone.route(from, to, false);
        Path[] legs = new Path[pts.size() - 1];
        for (int i = 0; i < legs.length; i++) {
            Pose a = new Pose(pts.get(i)[0], pts.get(i)[1], from.heading());
            Pose b = new Pose(pts.get(i + 1)[0], pts.get(i + 1)[1], from.heading());
            legs[i] = line(a, b).constant(b);
        }
        Path p = legs.length == 1 ? legs[0] : path(legs);
        return p.with(foresight.maxVelocityConstraint.at(ips));
    }

    private String ids() {
        StringBuilder b = new StringBuilder();
        for (int id : stepIds) b.append(b.length() == 0 ? "" : " ").append(id);
        return b.toString();
    }

    private static String cameraValues() {
        return String.format(Locale.US, "JohnCamera: fwd %.2f left %.2f height %.2f yaw %.1f pitch %.1f roll %.1f scale %.3f",
                HiveCamera.FORWARD_IN, HiveCamera.LEFT_IN, HiveCamera.HEIGHT_IN, HiveCamera.YAW_DEG,
                HiveCamera.PITCH_DEG, HiveCamera.ROLL_DEG, HiveCamera.DISTANCE_SCALE);
    }

    private static String measuredValues() {
        boolean any = !Double.isNaN(MEASURED_FORWARD_IN) || !Double.isNaN(MEASURED_LEFT_IN)
                || !Double.isNaN(MEASURED_HEIGHT_IN) || !Double.isNaN(MEASURED_YAW_DEG) || !Double.isNaN(MEASURED_PITCH_DEG);
        if (!any) return "Hand-measured mount: not set (Dashboard JohnVisionSurvey.MEASURED_*)";
        return String.format(Locale.US, "Hand-measured: fwd %s left %s height %s yaw %s pitch %s",
                fmt(MEASURED_FORWARD_IN), fmt(MEASURED_LEFT_IN), fmt(MEASURED_HEIGHT_IN), fmt(MEASURED_YAW_DEG),
                fmt(MEASURED_PITCH_DEG));
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "-" : String.format(Locale.US, "%.2f", v);
    }

    private static double dist(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }

    private static double wrapDeg(double d) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(d)), Math.cos(Math.toRadians(d))));
    }
}
