package org.firstinspires.ftc.teamcode.John.TeleOp;

import org.firstinspires.ftc.teamcode.John.FieldGeometry;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Aimer;
import org.firstinspires.ftc.teamcode.John.Auto.AutoSettings;
import org.firstinspires.ftc.teamcode.John.Dashboard.Drawing;
import org.firstinspires.ftc.teamcode.John.Hardware.FallbackDrive;
import org.firstinspires.ftc.teamcode.John.Hardware.BallLight;
import org.firstinspires.ftc.teamcode.John.Hardware.FourthBallSensor;
import org.firstinspires.ftc.teamcode.John.Hardware.Flywheel;
import org.firstinspires.ftc.teamcode.John.Hardware.Defender;
import org.firstinspires.ftc.teamcode.John.Hardware.Indexer;
import org.firstinspires.ftc.teamcode.John.Hardware.Intake;
import org.firstinspires.ftc.teamcode.John.Hardware.Shooter;
import org.firstinspires.ftc.teamcode.John.Pedro.QuietHold;
import org.firstinspires.ftc.teamcode.John.Pedro.Constants;
import org.firstinspires.ftc.teamcode.John.Pedro.OdometryWatchdog;
import org.firstinspires.ftc.teamcode.John.Pedro.OdometryOverlay;
import org.firstinspires.ftc.teamcode.John.Pedro.PinpointMemory;
import org.firstinspires.ftc.teamcode.John.Pedro.PathWatcher;
import org.firstinspires.ftc.teamcode.John.RobotGeometry;
import org.firstinspires.ftc.teamcode.John.ShootingZone;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.John.Util.Battery;
import org.firstinspires.ftc.teamcode.John.Util.InitBanner;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;
import org.firstinspires.ftc.teamcode.John.Util.VisionLog;
import org.firstinspires.ftc.teamcode.John.Util.HubReads;
import org.firstinspires.ftc.teamcode.John.Util.LoopProfiler;
import org.firstinspires.ftc.teamcode.John.Vision.CellTracker;
import org.firstinspires.ftc.teamcode.John.Vision.DriftKalman;
import org.firstinspires.ftc.teamcode.John.Vision.HiveCamera;
import org.firstinspires.ftc.teamcode.John.Vision.HiveTags;
import org.firstinspires.ftc.teamcode.John.Vision.TagLocalizer;
import org.firstinspires.ftc.teamcode.John.Vision.VisionAim;
import org.firstinspires.ftc.teamcode.John.Vision.WallFinder;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * John's TeleOp: field-centric driving, and one button that aims at the up CELL and shoots.
 *
 * START POSITION (chosen in INIT; dpad left / right overrides):
 *  - AUTO: where [John] Auto ended (and which CELL it saw up), when it ended less than
 *    AUTO_POSE_MAX_AGE_S ago and the camera does not disagree: the tags under that heading must
 *    put John within AUTO_CHECK_IN of it, else he was moved since (e.g. carried back after a test)
 *    and WALL is used;
 *  - WALL against either back wall (WallFinder: the tags tell which, no odometry or alliance
 *    needed), else the VISION pose (TagLocalizer.solvePose, median over INIT), else the alliance's
 *    start wall at the Game Setup tile. The autonomous pose is also rejected when the vision
 *    heading differs by more than AUTO_CHECK_DEG. An OLDER autonomous pose is used when the camera
 *    confirms it, or, as the last resort, when nothing else is known (no back wall, no vision pose,
 *    no tag fix): 2026-11-14 r1082 started 13 min after the Auto, still where it parked, took the
 *    start-wall default 90 deg off, and field-centric was wrong. The old description follows:
 *  - WALL: John's camera wall flush on the alliance's start wall (red: the audience wall; blue: the
 *    far wall), shooter facing the field, anywhere along the wall. The camera reads the HIVE tags; a
 *    tag's field Y never changes when the HIVE tips, so each tag gives the position along the wall
 *    (TagLocalizer, median over START_SAMPLES readings). X and heading come from the wall; the X
 *    the tags imply is shown as a check. Without a tag fix, the Game Setup tile (or C1) is used.
 * The alliance comes from [John] Game Setup; only when none was saved B / X in INIT pick it (red /
 * blue). Field-centric driving takes the drivers to be at that alliance's wall.
 *
 * DRIVING: field-centric from the driver's view (red drivers face +Y, blue -Y): pushing the stick
 * away from you drives away from you, whatever way John faces. Pedro's ManualDrive.driveOrHold
 * holds the pose when the sticks are released (HOLD_WHEN_RELEASED). HEADING_HOLD: while driving with
 * the turn stick centered, the heading is held where it was when the turn ended (John v2 turns by
 * itself when strafing: +9 deg/s toward the shooter, -12 deg/s toward the camera).
 *
 * HOLD TO RUN (as on Vex): every automated action runs only while its button is held, step by
 * step; letting go cancels it and gives the robot back to the sticks. Moving a stick also cancels.
 *
 * SHOOT (A held), the same parts as the autonomous:
 *  - Target: our HIVE's up CELL (CellTracker: which one from the tag heights, where from camera
 *    sightings while standing still, else its nominal place). When nobody knows it recently (no
 *    camera confirmation in UP_CELL_TRUST_S, nor the autonomous' at the start), the closest CELL of
 *    our HIVE. If the camera finds the other CELL up while moving or aiming, the shot starts over
 *    for that one (while A is held).
 *  - Outside the shooting zone (ShootingZone: closer than 48", or more than 45 deg to the side of
 *    the way the CELL opening faces), it first drives to the nearest spot inside it, around the
 *    HIVE frame if needed (MOVE_SPEED_IPS), the shooter turning toward the CELL on the way
 *    (Aimer.facingTarget). Blocked or pushed on the way (PathWatcher), it stops.
 *    The flywheel spins up when the shot starts, or earlier: PRE-SPIN keeps it at speed while John is
 *    in or near the shooting zone of either CELL with PRESPIN_MIN_BALLS or more (PRESPIN_IN_ZONE).
 *  - Aimer refines with the camera, then Shooter fires a volley at the speed for the distance (plus
 *    the dpad trim), with the indexer's jam handling. Knocked off aim during the volley, it holds
 *    fire until back on aim; pushed away, it aims again from there (Aimer.keepAim).
 *  - After a volley (or a cancel) it waits for A to be let go before it starts again.
 * AIM ASSIST (right stick button held): you drive, the heading locks onto the CELL.
 *
 * POSITION MODE: ODOMETRY (default: the Pinpoint and the start pose; vision only at the start, for
 * the position along the wall) or VISION-CORRECTED. Back held RELOCALIZE_MS: VISION-CORRECTED (it
 * re-positions from vision first, every time); Start pressed: ODOMETRY. No toggles. Telemetry
 * "Position" shows the mode.
 * RE-POSITION FROM VISION (Back held; anywhere, standing still, HIVE tags in view):
 *  - flush on a back wall: that wall's exact pose (WallFinder);
 *  - else the full pose from the tags alone (TagLocalizer.solvePose, median over the hold). If its
 *    heading agrees with the Pinpoint's within KEEP_HEADING_DEG, the Pinpoint heading is kept (more
 *    exact; it keeps tracking even while John is carried) and only the position comes from the tags;
 *    otherwise the vision heading is taken too.
 * From then on (or from the start with AUTO_CORRECT_FROM_START, or with KALMAN_FROM_START, on since
 * 2026-12-28, from START whenever the start pose is known) VISION CORRECTION runs: whenever
 * John stands still with tags in view, the tags' position goes into a window (CORRECT_WINDOW_MS);
 * every CORRECT_PERIOD_MS the pose moves CORRECT_GAIN of the way to its median, at most
 * CORRECT_MAX_STEP_IN (the tags are noisy: small steps, a median); more than CORRECT_REJECT_IN off
 * is ignored. The heading only beyond CORRECT_HEADING_DEADBAND_DEG, by HEADING_GAIN, at most
 * HEADING_MAX_STEP_DEG per step. Not while a shot runs. Start: back to ODOMETRY mode (the
 * corrections stop; the pose stays where it is). With KALMAN_CORRECTION (on since 2026-12-20) the
 * correction is DriftKalman instead: every frame, also while driving, against the pose when it was taken;
 * position only; steps of at most 0.5 in every 300 ms, also while driving, not during a shot.
 *
 * (Earlier description, for the wall part:)
 * RE-LOCALIZE (Back held RELOCALIZE_MS, standing still, the HIVE in view; letting go early cancels):
 *  - against the audience wall (C1 / D1) or the far wall (C6 / D6), either alliance: drive there
 *    and put the camera wall flush on it, shooter facing the field (within WALL_SNAP_IN of the wall
 *    position and WALL_SNAP_DEG of its heading, by the odometry). X and heading from that wall, Y
 *    from the tags of either HIVE (the INIT method; also fixes heading drift). A HIVE's tags face
 *    the end that is up, so from a wall the camera reads the HIVE tilted toward it; if both are
 *    tilted away, use the other wall;
 *  - anywhere else: X and Y from the tags, the heading stays the Pinpoint's.
 * Use it when distances or shooting-zone decisions look off (odometry drift). A shot that misses to
 * one side although the camera sees the CELL is the aim trim or the camera mount, not the pose.
 *
 * gamepad1:
 *   left stick             drive (field-centric)
 *   right stick X          turn;  right stick button (hold): aim assist
 *   A (hold)               shoot: move into range, aim, fire (let go: cancel). Driving with the left
 *                          stick while A is held keeps the heading on the CELL; let go of the stick
 *                          (A still held) to fire. The turn stick cancels.
 *   bumpers (press)        intake on / off (toggle; A turns it off);  B (hold): intake reverse while held.
 *                          Both intakes run, whichever way the robot drives
 *   left stick button      robot-centric: switch the stick's forward end (intake B / intake A)
 *   Y                      indexer GATE (single prong): close it (also clears STUCK); STEPS (v2): one step
 *                          (90 deg) backward, to clear a jam by hand. Not while firing
 *   Y held GATE_SERVICE_HOLD_MS  GATE SERVICE (the gate's zero is wrong, nobody may touch the robot):
 *                          the right stick up / down turns the gate open-loop (at most
 *                          GATE_SERVICE_POWER), watch it; Y: it is CLOSED (vertical down) here, zero it;
 *                          B: leave, zero unchanged. Driving goes on (no turn stick, no shots, no B
 *                          intake reverse meanwhile). See Indexer, GATE ZERO.
 *   X                      flywheel pre-spin on / off (on at the start; see PRESPIN_IN_ZONE)
 *   left trigger           sticks linear / curved (linear at the start; see CURVED_DRIVE)
 *   right trigger          defender brace: a short press (let go within DEFENDER_BLOCK_HOLD_MS) folds it
 *                          OUT / in (from BLOCK: out); held DEFENDER_BLOCK_HOLD_MS: BLOCK (straight up,
 *                          Defender.BLOCK_POSITION). In BLOCK, A (a shot) folds it OUT first: straight up it
 *                          would block the balls. Ignored while the gate is open (a volley); the
 *                          gate waits while the brace swings (Defender.MOVE_MS). It is not
 *                          held once there (Defender.RELAX_AFTER_MOVE). Nothing moves until pressed
 *
 * ROBOT_CENTRIC (off by default; field-centric is preferred): the left stick drives relative to the robot, "forward" toward the intake
 * B end or the intake A end (left stick button switches); turning is the same. The automatic shot is unchanged.
 *   Back (hold 1 s)        VISION-CORRECTED: re-position from vision, then keep correcting
 *   Start (press)          ODOMETRY: no vision corrections
 *   dpad up / down         flywheel trim + / - TRIM_STEP_RPM;  dpad left / right: trim 0
 *
 * WITHOUT ODOMETRY (OdometryWatchdog PAUSED or LOST): the sticks drive the motors directly,
 * field-centric on the Control Hub IMU (FallbackDrive, kept aligned with the Pinpoint heading while
 * that is good), so John stays drivable. While only PAUSED a running shot waits for it as before.
 * LOST (for the rest of the OpMode): A held is a VISION SHOT: the camera's view of the up CELL
 * (VisionAim) gives the turn (made on the IMU), the distance (flywheel speed) and the zone check;
 * you drive (hints in telemetry: back up / move toward the middle), the heading locks onto the CELL,
 * and it fires when in range, on aim and the sticks are still. No drive into range (that needs the
 * position). The right stick button locks the heading onto the CELL the same way. Back held against a
 * back wall re-aligns the IMU heading to it.
 *
 * OdometryWatchdog stops Pedro's drive on bad Pinpoint reads. Logged to
 * /sdcard/FIRST/john_v3_logs/r<run>_john_teleop_<time>.csv.
 */
@Config("JohnTeleOp")
@TeleOp(name = "[John] TeleOp", group = "John")
public class JohnTeleOp extends LinearOpMode {

    // ---- Driving ----
    /** Testing: drive relative to the robot instead of the field (left stick button picks the forward end). */
    public static boolean ROBOT_CENTRIC = false;
    /**
     * Full stick = this much drive power. 2026-12-18: 1.0 -> 0.9 to go easier on the battery (r4033: 8.35 V
     * under load; never felt too fast at 1.0). 2026-12-29: back to 1.0, fine on fully charged batteries.
     */
    public static double DRIVE_SCALE = 1.0;
    public static double TURN_SCALE = 0.8;
    public static double STICK_DEADBAND = 0.05;
    /** Telemetry: the short driver view only (false), or also pose, camera, Pinpoint, IMU and controls. */
    public static boolean TELEMETRY_DETAILS = false;
    /**
     * Stick feel: false = linear (stick x DRIVE_SCALE, as before 2026-11-13), true = the response curve
     * and friction floors below. Off at the start; the left trigger toggles it during the match.
     */
    public static boolean CURVED_DRIVE = false;
    /**
     * Stick response (2026-11-13): out = (1 - k) * x + k * x^3 on the stick's length (so a diagonal
     * keeps its direction), then times DRIVE_SCALE. 0 = linear (as before), 1 = fully cubic. At k 0.6 a
     * half stick gives 0.22 power instead of 0.40, and a full stick still DRIVE_SCALE.
     */
    public static double DRIVE_EXPO = 0.6;
    /** The same for turning; aiming by hand wants fine turns, so it is curved more. */
    public static double TURN_EXPO = 0.7;
    /**
     * Least power once the stick is past the deadband, per robot axis, so the first touch creeps
     * instead of doing nothing (drive tuning: about 0.06 to start moving forward, 0.15 sideways). The
     * rest of the range is scaled above it.
     */
    public static double DRIVE_MIN_FORWARD = 0.06;
    public static double DRIVE_MIN_STRAFE = 0.15;
    public static double TURN_MIN = 0.05;
    public static boolean HOLD_WHEN_RELEASED = true;
    /**
     * Heading hold while driving: with the turn stick centered, keep the heading John had when the
     * turn ended (taken once he turns slower than HEADING_HOLD_SETTLE_DPS, so he does not snap back
     * after a fast turn). Turn power per radian of error, at most HEADING_HOLD_MAX_TURN.
     */
    public static boolean HEADING_HOLD = true;
    public static double HEADING_HOLD_KP = 1.5;
    public static double HEADING_HOLD_MAX_TURN = 0.3;
    public static double HEADING_HOLD_SETTLE_DPS = 20.0;
    /**
     * While translating with heading hold on, between letting go of the turn stick and the turn settling
     * (above), brake the rotation: turn = -HEADING_DAMP_KP x rad/s, at most HEADING_HOLD_MAX_TURN. 2026-12-12
     * (r3778): a 0.1 s turn tap mid-strafe coasted 34 deg more over 1 s (strafing barely damps a spin).
     * 0 = off.
     */
    public static double HEADING_DAMP_KP = 0.25;
    /**
     * STRAIGHT HOLD (2026-12-12, r3778): with the stick direction steady, the drift off the commanded field
     * line (odometry speed across it) is pushed back: STRAIGHT_KP power per in/s, at most STRAIGHT_MAX,
     * above STRAIGHT_MIN_SPEED_IPS. Off square, field-centric strafes bent 10-17 deg toward the robot's
     * forward axis (the strafe is weaker than the forward drive). Field-centric only.
     */
    public static boolean STRAIGHT_HOLD = true;
    public static double STRAIGHT_KP = 0.02;
    public static double STRAIGHT_MAX = 0.25;
    public static double STRAIGHT_MIN_SPEED_IPS = 6.0;
    /** The stick direction counts as steady when it turned less than this since the last loop. */
    public static double STRAIGHT_STEADY_DEG = 5.0;
    /** A stick moved this far cancels an aim / volley. */
    public static double CANCEL_STICK = 0.3;
    /** Gate service (Y held): how long to hold Y, and the most power the right stick gives the gate. */
    public static double GATE_SERVICE_HOLD_MS = 1000;
    public static double GATE_SERVICE_POWER = 0.3;
    /**
     * A held and the left stick drives (2026-11-30, the driver's ask): instead of cancelling, John keeps
     * its heading on the up CELL (aim assist) and the flywheel spinning while the driver drives; letting
     * go of the left stick (A still held) runs the normal shot from there. The turn stick still cancels.
     * false = the old behavior (any stick past CANCEL_STICK cancels).
     */
    public static boolean AIM_WHILE_DRIVING = true;
    /** Aim assist: turn power per radian of heading error, at most AIM_ASSIST_MAX_TURN. */
    public static double AIM_ASSIST_KP = 1.5;
    public static double AIM_ASSIST_MAX_TURN = 0.6;
    public static double TRIM_STEP_RPM = 50;
    /** After this long in INIT, warn if the camera has not seen a HIVE tag. */
    public static double CAMERA_CHECK_S = 2.0;

    // ---- Without odometry (vision shot) ----
    /** Heading lock on the IMU: turn power per radian, at most FALLBACK_MAX_TURN. */
    public static double FALLBACK_KP = 1.5;
    public static double FALLBACK_MAX_TURN = 0.6;
    /** A camera solution older than this is not used. */
    public static double VISION_MAX_AGE_MS = 500;
    /** Update the aim from the camera only when turning slower than this (frames lag). */
    public static double VISION_STILL_TURN_DPS = 10.0;

    // ---- Start position and re-localizing ----
    /** Start from the autonomous' last pose when it is younger than this (at INIT). */
    public static double AUTO_POSE_MAX_AGE_S = 60.0;
    /**
     * The Pinpoint still reads the autonomous end pose within this (READY, it kept tracking): John has
     * not moved, so the TeleOp starts from that pose whatever the camera check says (2026-12-12, r3767:
     * the camera check rejected a right pose, the wall finder picked a wrong wall, 46 deg off).
     */
    public static double PINPOINT_KEPT_IN = 1.0;
    public static double PINPOINT_KEPT_DEG = 2.0;
    /** ...and the camera puts John within this of it (else he was moved since). */
    public static double AUTO_CHECK_IN = 6.0;
    /** ...and its heading within this of the vision heading. */
    public static double AUTO_CHECK_DEG = 20.0;
    /** Tag readings kept for the start position (median). */
    public static int START_SAMPLES = 60;
    /** Fewer readings than this: no tag fix, use the Game Setup tile. */
    public static int MIN_START_SAMPLES = 5;
    /** Warn when the tags' X differs from the wall X by more than this (not flush, or mount / tag size off). */
    public static double X_CHECK_WARN_IN = 4.0;
    /** Re-localize: collect tags for this long while X is held and John stands still. */
    public static double RELOCALIZE_MS = 1000;
    /** Re-position: keep the Pinpoint heading when the vision heading is within this of it. */
    public static double KEEP_HEADING_DEG = 10.0;
    /** Full vision pose: at least this many tags spread at least this far (for the heading). */
    public static int POSE_MIN_TAGS = 3;
    public static double POSE_MIN_SPAN_IN = 8.0;

    // ---- Vision correction (after the first re-position) ----
    public static boolean AUTO_CORRECT_FROM_START = false;
    /**
     * The Kalman correction (KALMAN_CORRECTION) from START whenever the start pose is known (from the Auto, a
     * wall or tags), not only after a Back re-position (2026-12-28 r4158: no re-position in 610 s, so no
     * correction at all; driving along the side wall at 488-495 s left the odometry 9 in off in X, the camera
     * saw it, and the last volley went from 39.6 in, under the 46 in minimum, while the odometry said 46-47:
     * 4 of 4 missed). Start still turns it off; Back re-positions as before.
     */
    public static boolean KALMAN_FROM_START = true;
    /**
     * The correction as a Kalman filter on the odometry drift (DriftKalman, 2026-12-20; VISION_FUSION.md F4)
     * instead of the window median below: frames while driving too (against the pose when they were taken),
     * weighted by range and speed, far-off frames rejected, nothing followed while a HIVE is disturbed, the
     * position only (the heading is never changed). Best offline on both recorded days (arrival 0.50 / 1.51 in
     * vs 0.62-1.73 / 1.75-3.67, 12-17 and 12-18). It steps while driving too, at most
     * DriftKalman.APPLY_MAX_IN every DriftKalman.APPLY_PERIOD_MS, not during a shot. False: the window median
     * (CORRECT_*), as before.
     */
    public static boolean KALMAN_CORRECTION = true;
    public static double CORRECT_PERIOD_MS = 300;
    public static double CORRECT_WINDOW_MS = 1500;
    public static int CORRECT_MIN_SAMPLES = 5;
    public static double CORRECT_GAIN = 0.15;
    public static double CORRECT_MAX_STEP_IN = 0.5;
    public static double CORRECT_REJECT_IN = 24.0;
    public static double CORRECT_HEADING_DEADBAND_DEG = 3.0;
    public static double HEADING_GAIN = 0.05;
    public static double HEADING_MAX_STEP_DEG = 0.5;
    /**
     * Vision heading samples farther than this from the current heading are not used for the
     * correction: r0188's vision poses sometimes came out ~180 deg rotated (tags read as if in the
     * reverse order), and the correction then turned the heading round by 0.5 deg a step.
     */
    public static double CORRECT_HEADING_REJECT_DEG = 20.0;
    /** Re-position: a vision heading more than this from the Pinpoint's is taken as that 180 deg flip. */
    public static double FLIP_HEADING_DEG = 120.0;
    public static int MIN_RELOCALIZE_SAMPLES = 4;
    /** Re-localize against the audience / far wall when this close to its position and heading. */
    public static double WALL_SNAP_IN = 6.0;
    public static double WALL_SNAP_DEG = 10.0;
    /** The up CELL counts as known this long after the camera (or the autonomous) said which. */
    public static double UP_CELL_TRUST_S = 15.0;
    /**
     * ...and only while the robot is within this of where the camera said it (2026-12-09, r3650: confirmed
     * on the audience side, 12 s later A on the far side, 108 in away, still trusted it and planned 115 in
     * around the HIVE; the camera only judges standing still, so driving over it saw nothing new).
     */
    public static double UP_CELL_TRUST_IN = 36.0;

    // ---- Driving into the shooting zone ----
    /**
     * Speed cap for the drive into range; 0 = none (2026-10-24, was 40: with Pedro's speed cap short
     * moves of 2-4" never got going, r0169 "could not reach the shooting spot").
     */
    public static double MOVE_SPEED_IPS = 0.0;
    /** This much too close / too angled still counts as in range (odometry noise at the edge, r0169). */
    public static double ZONE_TOLERANCE_IN = 1.5;
    public static double ZONE_TOLERANCE_DEG = 2.0;
    public static double MOVE_TIMEOUT_MS = 6000;

    // ---- Flywheel pre-spin ----
    /**
     * Spin the flywheel up to the table speed while John is in (or near) the shooting zone of either
     * CELL of our HIVE, so A fires without the 1.45 s spin-up (2026-10-25 matches: in 2 of 3 shots from
     * inside the zone John had been there 1.5 s or more). Either CELL: it does not depend on the camera
     * knowing which is up, and covers the moment after a tip. Holding speed takes about 2.3 A.
     */
    /** On at the start since 2026-12-30, with PRESPIN_MIN_BALLS (off 2026-11-07); X toggles it during the match. */
    public static boolean PRESPIN_IN_ZONE = true;
    /**
     * ... only with at least this many balls (the ball count; unknown counts as enough). Replayed on r4199: with
     * 2, 2 of 49 volleys still wait for the flywheel (11 without pre-spin), for about half the extra running
     * time of the zone alone. 0 = the zone alone.
     */
    public static int PRESPIN_MIN_BALLS = 2;
    /** "Near": this much closer than the zone's minimum distance / wider than its angle still counts. */
    public static double PRESPIN_MARGIN_IN = 6.0;
    public static double PRESPIN_MARGIN_DEG = 10.0;
    /** Keep spinning this long after leaving the zone (driving along its edge). */
    public static double PRESPIN_HOLD_S = 3.0;
    /** Right trigger held this long: defender BLOCK (a shorter press: OUT / in). */
    public static double DEFENDER_BLOCK_HOLD_MS = 500;
    /**
     * After a shot is cancelled (A let go, the sticks), keep the flywheel spinning this long, so a
     * new press does not start from a coasting flywheel. Day 2 (2026-11-15): 30 of 49 "A let go"
     * cancels were pressed again within 2 s; the ones 0.5-3 s later had lost 300-1100 RPM (it coasts
     * down at about 550 RPM/s), 0.3-1 s of spin-up each. 0 = off.
     */
    public static double SPIN_HOLD_AFTER_CANCEL_S = 3.0;
    /**
     * While the gate is open (aimed, firing) both intakes run, so the balls keep moving through the robot
     * to the gate; afterwards they go back to the bumper toggle (a shot still turns it off). 2026-12-12:
     * the drivers saw the intakes stop during the volley.
     */
    public static boolean INTAKE_WHILE_FIRING = true;
    /**
     * Full (the 4th ball in view, FourthBallSensor) with the intakes on: run them in reverse instead, so a 5th
     * ball is pushed back out (G407: at most 4 at once). Not while the gate is open (feeding a volley). The
     * intakes go back to pulling in as soon as the launcher is not full; the toggle (intakeOn) is kept.
     */
    public static boolean REVERSE_WHEN_FULL = true;
    /**
     * REVERSE_WHEN_FULL waits until the 4th ball has been in view this long. 2026-12-29, r4199 (no wait): 22 of 51
     * reverses were for a ball only passing by; 19 of them started at its first reading and it was gone within
     * 0.11-0.52 s. A real 4th ball stays until the volley.
     */
    public static double REVERSE_DELAY_MS = 500;

    private enum Shot { IDLE, MOVE, AIM, FIRE }

    private enum Start { AUTO, WALL }

    private static final String LOG_HEADER = "t_s,shot,x,y,h_deg,aim_deg,target_x,target_y,target_src,"
            + "distance,rpm_target,rpm,flywheel_mode,indexer_step,idx_deg,idx_target_deg,tags,up_cell,hive,up_height_in,tips_seen,watchdog,"
            + "stick_fwd,stick_left,stick_turn,heading_hold_deg,battery_v,cam_x,cam_y,cam_err_in,intake,intake_a_tps,intake_b_tps,buttons,"
            + "pod_x,pod_y,pp_vx,pp_vy,pp_w_dps,pp_loop_us," + org.firstinspires.ftc.teamcode.John.Pedro.DriveLog.HEADER + ",fourth_ball,ball_alpha,ball_count,"
            + "odo_x,odo_y,odo_h_deg,imu_deg,event";   // the odometry-only pose (no vision), the IMU yaw when it was read

    private Follower follower;
    private ForesightConfig foresight;
    private PathWatcher watcher;
    private OdometryWatchdog watchdog;
    private HiveCamera camera;
    private CellTracker tracker;
    private Aimer aimer;
    private Shooter shooter;
    private boolean red = true;

    // Shot
    private Shot shot = Shot.IDLE;
    /** Gate service (Y held GATE_SERVICE_HOLD_MS): the right stick turns the gate, Y zeroes it as closed. */
    private boolean gateService;
    private boolean yHoldArmed;
    private final ElapsedTime yPress = new ElapsedTime();
    private Pose moveGoal;
    private final ElapsedTime moveTimer = new ElapsedTime();
    private String shotStatus = "";
    private boolean prespin;
    private boolean leftTriggerWas;
    private double prespinUntilS = -1;
    private double spinHoldUntilS = -1;

    @Override
    public void runOpMode() {
        // The match toggles (left trigger, X) change these; put them back at the end, so the next
        // run starts from the defaults again (they would otherwise last until the app restarts)
        final boolean curvedDefault = CURVED_DRIVE, prespinDefault = PRESPIN_IN_ZONE;
        try {
            runTeleOp();
        } finally {
            CURVED_DRIVE = curvedDefault;
            PRESPIN_IN_ZONE = prespinDefault;
        }
    }

    private void runTeleOp() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        HubReads hubs = new HubReads(hardwareMap);   // bulk reads: clear() at the top of each loop
        // First: the SDK has just set every motor to FLOAT; the gate brakes again only here, and balls
        // pressed against it swing it open meanwhile (2026-12-09)
        shooter = new Shooter(hardwareMap);
        // Gate angle after each INIT step (2026-12-09: after an Auto, TeleOp INIT swings the gate open)
        StringBuilder gateTrace = new StringBuilder();
        java.util.function.Consumer<String> traceGate = step -> {
            hubs.clear();
            gateTrace.append(String.format(Locale.US, "%s %.0f; ", step, shooter.indexer().readDegreesNow()));
        };
        traceGate.accept("shooter");
        foresight = Constants.foresightConfig();
        PinpointMemory pinpointMemory = new PinpointMemory(hardwareMap);   // before Pedro's IMU recalibration
        traceGate.accept("pinpoint");
        follower = Constants.create(hardwareMap, foresight);
        traceGate.accept("follower");
        pinpointMemory.afterSetup();
        watcher = new PathWatcher(follower, e -> { });
        watchdog = new OdometryWatchdog(hardwareMap, "teleop");
        camera = new HiveCamera(hardwareMap);
        traceGate.accept("camera");
        Intake intake = new Intake(hardwareMap);
        traceGate.accept("intake");
        Defender defender = new Defender(hardwareMap);
        traceGate.accept("defender");
        boolean defenderTriggerDown = false;
        boolean defenderHeldDone = false;
        ElapsedTime defenderPress = new ElapsedTime();
        Boolean defenderOut = null;   // null until the first press
        FallbackDrive fallback = new FallbackDrive(hardwareMap);
        traceGate.accept("fallback");
        // The 4th ball stacked on the three in the launcher (Color Sensor V3 "ballColor"), and the ball count
        // on the status light (BallLight: goBILDA RGB light "light", servo port 0). Either one missing: skipped.
        // The count goes on from the Auto's (or a TeleOp stopped just before); else unknown until the first volley.
        FourthBallSensor fourthBall = new FourthBallSensor(hardwareMap);
        BallLight ballLight = new BallLight(hardwareMap);
        int ballsBefore = AutoSettings.loadBallCount(blackboard, AUTO_POSE_MAX_AGE_S);
        fourthBall.startWith(ballsBefore);

        AutoSettings settings = new AutoSettings(blackboard);
        boolean haveSetup = AutoSettings.isSaved(blackboard);
        String setupSource = "Game Setup";
        if (!haveSetup) {
            // After an app restart (or a redeploy) the blackboard is empty: the last Game Setup file
            AutoSettings fromFile = AutoSettings.loadFile();
            if (fromFile != null) {
                settings = fromFile;
                haveSetup = true;
                setupSource = "the last Game Setup (file, " + fromFile.fileAge() + ")";
            }
        }
        red = settings.alliance() == AutoSettings.Alliance.RED;
        TagLocalizer startFix = new TagLocalizer(START_SAMPLES);
        CsvLog log = new CsvLog("john_teleop", LOG_HEADER);
        Pose autoPose = AutoSettings.loadPose(blackboard);
        double autoAgeS = AutoSettings.poseAgeS(blackboard);
        Boolean autoUpAudience = AutoSettings.loadUpAudience(blackboard);
        // An impossible pose (off the field, or inside the HIVE outline, e.g. the Pinpoint's (0, 0, 0)) is never
        // used: robots can drive under the HIVE, but an Auto never ends there
        boolean autoPossible = autoPose != null && Math.abs(autoPose.x()) < 72.0 && Math.abs(autoPose.y()) < 72.0
                && !(Math.abs(autoPose.x()) < ShootingZone.HIVE_HALF_X && Math.abs(autoPose.y()) < ShootingZone.HIVE_HALF_Y);
        boolean autoFresh = autoPossible && autoAgeS <= AUTO_POSE_MAX_AGE_S;
        Start startFrom = autoFresh ? Start.AUTO : Start.WALL;
        boolean startOverridden = false;
        WallFinder walls = new WallFinder(START_SAMPLES);
        TagLocalizer autoCheck = new TagLocalizer(START_SAMPLES);
        List<Pose> initVision = new ArrayList<>();   // full poses from the tags alone
        String startNote = "";   // why the start pose, for the log

        // ---- INIT: nothing moves; the camera finds the position along the wall ----
        gamepad1.resetEdgeDetection();
        ElapsedTime initTimer = new ElapsedTime();
        int initFrames = 0;
        int initFramesWithTags = 0;
        double nextGateTraceS = 0.25;
        double restVolts = Double.NaN;   // battery at rest, the last INIT reading (logged at START)
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);   // the INIT banner; CLASSIC again at START
        while (opModeInInit()) {
            hubs.clear();
            fourthBall.update();
            ballLight.show(fourthBall);
            restVolts = Battery.read(hardwareMap);
            if (initTimer.seconds() >= nextGateTraceS && nextGateTraceS <= 8.0) {
                traceGate.accept(String.format(Locale.US, "INIT %.2f s", initTimer.seconds()));
                nextGateTraceS *= 2;
            }
            pinpointMemory.initLoop(initTimer.seconds());
            InitBanner banner = new InitBanner();
            // The alliance comes from Game Setup; B / X only without one (B is "intake reverse" in the
            // TeleOp, and pressed by habit in INIT it flipped the alliance: r0132)
            boolean pickRed = gamepad1.bWasPressed(), pickBlue = gamepad1.xWasPressed();
            if (!haveSetup && pickRed && !red) {
                red = true;
                startFix.reset();
            }
            if (!haveSetup && pickBlue && red) {
                red = false;
                startFix.reset();
            }
            if ((gamepad1.dpadLeftWasPressed() | gamepad1.dpadRightWasPressed()) && autoPose != null) {
                startFrom = startFrom == Start.AUTO ? Start.WALL : Start.AUTO;
                startOverridden = true;
            }
            Pose wall = wallPose(settings);
            HiveCamera.Frame initFrame = camera.poll();
            if (initFrame != null) {
                initFrames++;
                if (!initFrame.tags.isEmpty()) {
                    initFramesWithTags++;
                }
            }
            String cameraProblem = null;
            if (!camera.available()) {
                cameraProblem = "NO CAMERA: " + camera.status();
            } else if (initTimer.seconds() >= CAMERA_CHECK_S && initFrames == 0) {
                cameraProblem = "THE LIMELIGHT SENDS NO FRAMES (pipeline " + HiveCamera.PIPELINE + " running? cable?)";
            } else if (initTimer.seconds() >= CAMERA_CHECK_S && initFramesWithTags == 0) {
                cameraProblem = String.format(Locale.US, "THE CAMERA SEES NO HIVE TAGS in %d frames: check the Limelight "
                        + "pipeline %d / lens, and that John faces the HIVE", initFrames, HiveCamera.PIPELINE);
            }
            startFix.add(initFrame, wall.heading());
            walls.add(initFrame);
            if (autoPose != null) {
                autoCheck.add(initFrame, autoPose.heading());
            }
            Pose seenPose = TagLocalizer.solvePose(initFrame, POSE_MIN_TAGS, POSE_MIN_SPAN_IN);
            if (seenPose != null) {
                initVision.add(seenPose);
                if (initVision.size() > START_SAMPLES) {
                    initVision.remove(0);
                }
            }
            Pose visionStart = initVision.size() >= MIN_START_SAMPLES ? medianPose(initVision) : null;
            double autoError = autoPose != null && autoCheck.count() >= MIN_START_SAMPLES
                    ? Math.hypot(autoCheck.x() - autoPose.x(), autoCheck.y() - autoPose.y()) : Double.NaN;
            double autoHeadingError = autoPose != null && visionStart != null
                    ? Math.abs(Math.toDegrees(normalize(visionStart.heading() - autoPose.heading()))) : Double.NaN;
            // A vision heading ~180 deg off is the flipped fit (r0188), not a reason to distrust the pose
            boolean headingAgrees = Double.isNaN(autoHeadingError) || autoHeadingError <= AUTO_CHECK_DEG
                    || autoHeadingError > FLIP_HEADING_DEG;
            boolean autoConfirmed = !Double.isNaN(autoError) && autoError <= AUTO_CHECK_IN;
            boolean autoOk = autoPossible && (autoFresh || autoConfirmed)
                    && (Double.isNaN(autoError) || autoError <= AUTO_CHECK_IN) && headingAgrees;
            Pose wallFound = walls.found(MIN_START_SAMPLES);
            // Old and unchecked, but better than the start-wall default when nothing else is known
            boolean nothingElse = wallFound == null && visionStart == null && startFix.count() < MIN_START_SAMPLES;
            boolean autoLastResort = !autoOk && autoPossible && Double.isNaN(autoError) && headingAgrees && nothingElse;
            boolean pinpointKept = autoPossible && autoFresh
                    && pinpointMemory.unmovedFrom(autoPose, PINPOINT_KEPT_IN, PINPOINT_KEPT_DEG);
            if (!startOverridden) {
                startFrom = autoOk || autoLastResort || pinpointKept ? Start.AUTO : Start.WALL;
            }
            if (pinpointKept && !autoOk) {
                banner.note("Start from AUTO: the Pinpoint has not moved since the autonomous ("
                        + pinpointMemory.distanceTo(autoPose) + "); the camera check is ignored");
            }
            startNote = String.format(Locale.US, "auto pose %s: camera %s%s; Pinpoint %s%s", autoPose == null ? "none"
                            : Drawing.format(autoPose), Double.isNaN(autoError) ? "cannot check"
                            : String.format(Locale.US, "%.1f in", autoError),
                    Double.isNaN(autoHeadingError) ? "" : String.format(Locale.US, " / %.0f deg", autoHeadingError),
                    pinpointMemory.distanceTo(autoPose), pinpointKept ? " (kept: start from it)" : "");
            Pose start = startFrom == Start.AUTO ? autoPose
                    : wallFound != null ? wallFound
                    : visionStart != null ? visionStart
                    : startFix.alongWall(wall, MIN_START_SAMPLES, RobotGeometry.LENGTH_IN / 2.0);

            // ---- The banner: what needs attention, big, before the details ----
            if (cameraProblem != null) {
                banner.problem(cameraProblem);
            }
            boolean poseUnknown = startFrom == Start.WALL && wallFound == null && visionStart == null
                    && startFix.count() < MIN_START_SAMPLES;
            if (poseUnknown && initTimer.seconds() >= CAMERA_CHECK_S) {
                banner.problem("START POSE UNKNOWN: no autonomous pose, no tags. Field-centric will be WRONG unless John"
                        + " is really at the start. Point the camera at the HIVE, or after START hold Back.");
            } else if (startFrom == Start.WALL && cameraProblem == null && initFramesWithTags < START_SAMPLES) {
                banner.waitFor(String.format(Locale.US, "CAMERA START FIX: %d / %d readings: keep still, do not press START",
                        initFramesWithTags, START_SAMPLES));
            }
            if (startFrom == Start.AUTO && autoLastResort) {
                banner.check(String.format(Locale.US, "Using the autonomous end pose from %.0f s ago, unchecked: right only"
                        + " if John was not moved since (else dpad left / right, or Back after START)", autoAgeS));
            }
            if (Battery.level(restVolts) == Battery.Level.CHANGE) {
                banner.problem(String.format(Locale.US, "CHANGE THE BATTERY: %.1f V at rest (needs %.1f V)", restVolts, Battery.LOW_V));
            } else if (Battery.level(restVolts) == Battery.Level.LOW) {
                banner.check(String.format(Locale.US, "Battery low: %.1f V at rest", restVolts));
            }
            if (!haveSetup) {
                banner.check("No Game Setup saved: alliance by hand (B red, X blue)");
            }
            String startText = startFrom == Start.AUTO ? "FROM AUTO"
                    : wallFound != null ? "ON A BACK WALL (camera)"
                    : visionStart != null ? "FROM THE CAMERA"
                    : (haveSetup ? settings.tile().name() : "C1") + " (tile)";
            banner.show(telemetry, red, startText, null);
            telemetry.addLine(pinpointMemory.telemetryLine());
            telemetry.addData("Alliance", haveSetup ? "%s   (from %s; drivers at the %s wall)"
                            : "%s   (%sno Game Setup saved: B red, X blue; drivers at the %s wall)",
                    red ? "RED" : "BLUE", haveSetup ? setupSource : "", red ? "red" : "blue");
            telemetry.addData("Start from", "%s   (dpad left / right)%s", startFrom,
                    autoPose == null ? ": no autonomous pose"
                            : !autoPossible ? ": the autonomous pose " + Drawing.format(autoPose) + " is impossible, not used"
                            : String.format(Locale.US, ": the autonomous ended %.0f s ago%s%s",
                            autoAgeS, autoAgeS > AUTO_POSE_MAX_AGE_S ? " (old)" : "",
                            Double.isNaN(autoError) ? ", camera cannot check it"
                                    : String.format(Locale.US, ", camera: %.1f in%s from it%s", autoError,
                                            Double.isNaN(autoHeadingError) ? ""
                                                    : String.format(Locale.US, " / %.0f deg", autoHeadingError),
                                            autoOk ? "" : " -> MOVED SINCE, not used")));
            telemetry.addData("Back wall (camera)", walls.describe(MIN_START_SAMPLES));
            telemetry.addData("Vision pose (camera)", visionStart == null
                    ? "none (" + initVision.size() + " frames with enough tags)"
                    : Drawing.format(visionStart) + " (" + initVision.size() + " frames)");
            if (startFrom == Start.WALL && wallFound == null && visionStart == null) {
                telemetry.addLine(String.format("Place John with the camera wall flush on the %s wall, shooter facing the field.",
                        red ? "audience" : "far"));
                if (startFix.count() >= MIN_START_SAMPLES) {
                    telemetry.addData("Along the wall (tags)", "Y %.1f in (spread %.1f, %d readings)",
                            start.y(), startFix.ySpread(), startFix.count());
                    double xCheck = startFix.x() - wall.x();
                    telemetry.addData("X check", "tags say %.1f, wall %.1f (%+.1f)%s", startFix.x(), wall.x(), xCheck,
                            Math.abs(xCheck) > X_CHECK_WARN_IN ? "  (NOT FLUSH, or camera mount / tag size off?)" : "");
                } else {
                    telemetry.addData("Along the wall", "NO TAG FIX (%d readings): would use Y %.1f (%s)",
                            startFix.count(), wall.y(), haveSetup ? "Game Setup tile " + settings.tile() : "tile C1");
                }
            }
            telemetry.addData("Start pose (FTC)", Drawing.format(start));
            telemetry.addData("Camera", camera.status());
            telemetry.addData("Log", log.error().isEmpty() ? log.fileName() : "ERROR " + log.error());
            telemetry.update();

            TelemetryPacket packet = new TelemetryPacket(Drawing.drawDefaultField());
            Drawing.drawField(packet.fieldOverlay());
            Drawing.drawRobot(packet.fieldOverlay(), start);
            Drawing.drawBallCount(packet.fieldOverlay(), start, fourthBall);
            Drawing.drawTags(packet.fieldOverlay(), start, initFrame);
            dashboard.sendTelemetryPacket(packet);
        }
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC);
        if (isStopRequested()) {
            camera.stop();
            log.close();
            watchdog.close();
            return;
        }

        Pose wallFound = walls.found(MIN_START_SAMPLES);
        Pose visionStart = initVision.size() >= MIN_START_SAMPLES ? medianPose(initVision) : null;
        Pose start = startFrom == Start.AUTO ? autoPose
                : wallFound != null ? wallFound
                : visionStart != null ? visionStart
                : startFix.alongWall(wallPose(settings), MIN_START_SAMPLES, RobotGeometry.LENGTH_IN / 2.0);
        follower.setPose(start);
        watchdog.poseSet();
        follower.update();
        OdometryOverlay overlay = OdometryOverlay.of(follower);
        overlay.markStart();   // odometry-only pose: from here on, whatever vision does
        tracker = new CellTracker(red);   // match start: red audience / blue far CELL up
        if (startFrom == Start.AUTO && autoUpAudience != null) {
            tracker.setUpAudience(autoUpAudience);
        }
        aimer = new Aimer(follower, tracker, camera.available());
        aimer.holdWhereStopped((x, y) -> {   // A pressed while moving: aim from where John stops, if in range
            double[] t = zoneTarget();
            return ShootingZone.problem(x, y, t[0], t[1], tracker.upAudience(),
                    ZONE_TOLERANCE_IN, ZONE_TOLERANCE_DEG) == null;
        });
        gamepad1.resetEdgeDetection();
        ElapsedTime clock = new ElapsedTime();
        VisionLog vlog = new VisionLog("teleop");   // camera input + the vision correction's decisions
        boolean shotLatched = false;      // A must be let go before the next shot
        boolean upFromAuto = startFrom == Start.AUTO && autoUpAudience != null;
        TagLocalizer relocalizer = new TagLocalizer(100);
        WallFinder relocalizeWalls = new WallFinder(100);
        List<Pose> relocalizeVision = new ArrayList<>();
        java.util.TreeSet<Integer> relocalizeIds = new java.util.TreeSet<>();   // tag IDs seen, for the log
        boolean autoCorrect = AUTO_CORRECT_FROM_START;
        DriftKalman kalman = new DriftKalman();   // KALMAN_CORRECTION: reset whenever the correction starts
        kalman.reset();
        ArrayDeque<double[]> correctWindow = new ArrayDeque<>();   // {ms, x, y, heading or NaN}
        ElapsedTime correctTimer = new ElapsedTime();
        double lastRejectLogMs = -1e9;
        double correctedIn = 0.0;   // total correction, for telemetry
        boolean relocalizing = false;
        boolean relocalizeDone = false;   // Back must be let go before the next toggle
        boolean relocalizeTurnsOff = false;   // this hold switches back to ODOMETRY mode
        Pose relocalizeWall = null;       // the wall pose when re-localizing against a wall
        ElapsedTime relocalizeTimer = new ElapsedTime();
        boolean holdMode = HOLD_WHEN_RELEASED;
        double headingHold = Double.NaN;   // field heading held while driving (NaN = none yet)
        double[] fieldVel = {0.0, 0.0};   // odometry speed (field, in/s), filtered, for STRAIGHT HOLD
        ApproachLimiter approach = new ApproachLimiter();   // walls / FLOWERs / HIVE frame at most at the HIT speed
        boolean approachWas = false;
        Pose velPose = null;
        double velT = 0.0;
        double lastCmdDir = Double.NaN;   // the last loop's commanded field direction (rad)
        boolean intakeOn = false;
        boolean fullReverse = false;   // REVERSE_WHEN_FULL running the intakes in reverse
        boolean forwardIsB = true;
        // Without odometry
        boolean visionShot = false;
        boolean visionVolleyDone = false;
        boolean wasFiring = false;
        VisionAim lastAim = null;
        double lastAimMs = -1e9;
        double visionTarget = Double.NaN;   // field heading to hold (IMU), from the camera
        // Started from the wall default without any tag fix (2026-10-25 match 1: relaunched after a power
        // loss, John was elsewhere and field-centric was wrong): warn until a Back re-position
        boolean startUnknown = startFrom == Start.WALL && walls.found(MIN_START_SAMPLES) == null
                && initVision.size() < MIN_START_SAMPLES && startFix.count() < MIN_START_SAMPLES;
        if (KALMAN_CORRECTION && KALMAN_FROM_START && !startUnknown) {
            autoCorrect = true;
            kalman.reset();
        }
        // The START rows: one value per header column (54; the last ones before the event: ball_count, odo_x, odo_y, odo_h_deg, imu_deg).
        // battery_v: the rest voltage from INIT (the flywheel's own reading is still its 12.0 default here)
        Integer startBalls = fourthBall.isConfigured() ? fourthBall.count() : null;
        Double startVolts = Double.isNaN(restVolts) ? null : restVolts;
        log.row(0.0, shot, start.x(), start.y(), Math.toDegrees(start.heading()), null, null, null, null, null, null,
                null, null, null, null, null, null, tracker.upCellName(), null, null, null, watchdog.state(), null, null, null, null,
                startVolts, null, null, null, intake.status(), null, null, null,
                null, null, null, null, null, null, null, null, null, null, null, null, null, null,
                startBalls, null, null, null, null,
                String.format(Locale.US, "start %s at %s (%s)%s", red ? "red" : "blue", Drawing.format(start),
                        startFrom == Start.AUTO ? "from the autonomous"
                                : wallFound != null ? walls.describe(MIN_START_SAMPLES)
                                : visionStart != null ? "vision pose from " + initVision.size() + " frames"
                                : startFix.count() >= MIN_START_SAMPLES ? startFix.count() + " tag readings" : "no tag fix",
                        startUnknown ? "; START POSE UNKNOWN" : "") + "; vision correction "
                        + (autoCorrect ? (KALMAN_CORRECTION ? "on (Kalman)" : "on") : "off until a re-position")
                        + "; " + startNote + "; ball count " + (fourthBall.count() < 0 ? "unknown" : fourthBall.count())
                        + (ballsBefore < 0 ? "" : " (handed over: " + ballsBefore + ")") + "; " + Battery.note(restVolts) + "; " + pinpointMemory.note()
                        + "; gate (deg) after each INIT step: " + gateTrace);

        // Warn until the camera has seen a HIVE tag (r3081: an Auto with no tag at all, nothing on screen)
        boolean cameraSawTags = initFramesWithTags > 0;
        if (!cameraSawTags) {
            log.row(0.0, shot, start.x(), start.y(), Math.toDegrees(start.heading()), null, null, null, null, null, null,
                    null, null, null, null, null, null, tracker.upCellName(), null, null, null, watchdog.state(), null, null, null, null,
                    startVolts, null, null, null, intake.status(), null, null, null,
                    null, null, null, null, null, null, null, null, null, null, null, null, null, null,
                startBalls, null, null, null, null,
                    String.format(Locale.US, "WARNING at START: the camera has seen no HIVE tag yet (%.1f s of INIT, "
                            + "%d frames)", initTimer.seconds(), initFrames));
        }

        int hubResetsAtStart = HubReads.resets();
        boolean driveAim = false;   // A held while the driver drives: heading on the CELL, fire on stopping
        LoopProfiler prof = new LoopProfiler("teleop", "reads", "camera", "control", "follower", "fallback",
                "shooter", "telemetry", "dashboard", "log");
        while (opModeIsActive()) {
            prof.start();
            hubs.clear();
            String event = null;
            if (hubs.resetThisLoop()) {
                event = "EXPANSION HUB RESET (power loss): flywheel, indexer and intakes get their settings again";
            }
            boolean fourthIn = fourthBall.update();   // reads the sensor at most every READ_MS (about 7 ms a read)
            ballLight.show(fourthBall);
            String intakeReset = intake.update();
            if (intakeReset != null) {
                event = event == null ? intakeReset : event + "; " + intakeReset;
            }
            prof.lap("reads");
            // Held buttons run the automated actions; pressed (edge) buttons toggle / step
            boolean shootHeld = gamepad1.a && !gateService;
            boolean relocalizeHeld = gamepad1.back;
            if (gamepad1.startWasPressed() && autoCorrect) {
                autoCorrect = false;
                correctWindow.clear();
                event = "position mode: ODOMETRY (Start; vision corrections off)";
            }
            boolean assistHeld = gamepad1.right_stick_button;
            boolean intakeToggle = gamepad1.leftBumperWasPressed() | gamepad1.rightBumperWasPressed();
            boolean yPressed = gamepad1.yWasPressed(), bPressed = gamepad1.bWasPressed();
            if (gateService) {
                // The driver turns the gate open-loop (right stick up = open) until it hangs vertical down
                shooter.indexer().manual(-deadband(gamepad1.right_stick_y) * GATE_SERVICE_POWER);
                if (yPressed) {
                    double was = shooter.indexer().readDegreesNow();
                    shooter.indexer().rezero();
                    gateService = false;
                    event = String.format(Locale.US, "GATE SERVICE: closed HERE, zeroed by the driver (the old count "
                            + "read %.0f deg)", was);
                } else if (bPressed) {
                    shooter.indexer().endManual();
                    gateService = false;
                    event = "GATE SERVICE cancelled (B): zero unchanged";
                }
            } else {
                if (yPressed) {
                    yPress.reset();
                    yHoldArmed = true;
                    if (shooter.firing()) {
                        event = "indexer back: not while firing";
                    } else {
                        shooter.indexer().step(-1);   // GATE: close; STEPS: one step back; also clears STUCK
                        event = Indexer.MODE == Indexer.Mode.GATE ? "indexer closed (unclog)" : "indexer one step back (unclog)";
                    }
                }
                if (!gamepad1.y) {
                    yHoldArmed = false;
                } else if (yHoldArmed && yPress.milliseconds() >= GATE_SERVICE_HOLD_MS && Indexer.MODE == Indexer.Mode.GATE) {
                    yHoldArmed = false;
                    gateService = true;
                    cancelShot("gate service");
                    shooter.indexer().manual(0.0);
                    event = "GATE SERVICE (Y held): right stick up / down turns the gate; Y = closed here; B = cancel";
                }
            }
            // Right trigger: short press OUT / in, held DEFENDER_BLOCK_HOLD_MS BLOCK (acts on letting go /
            // on the hold time, so a short press is told from a long one)
            boolean defenderTrigger = gamepad1.right_trigger > 0.5;
            if (defenderTrigger && !defenderTriggerDown) {
                defenderPress.reset();
                defenderHeldDone = false;
            }
            // Gate open: this press does nothing, also if let go later. 2026-12-29, r4199 378.3 s: folded out as
            // the gate opened, the brace swung through the first balls of the volley.
            if ((defenderTrigger || defenderTriggerDown) && !defenderHeldDone && !Double.isNaN(shooter.openSeconds())) {
                defenderHeldDone = true;
                event = "defender: right trigger ignored (gate open)";
            }
            if (defenderTrigger && !defenderHeldDone && defenderPress.milliseconds() >= DEFENDER_BLOCK_HOLD_MS) {
                defender.block();
                defenderOut = true;
                defenderHeldDone = true;
                event = "defender BLOCK (right trigger held)";
            }
            if (!defenderTrigger && defenderTriggerDown && !defenderHeldDone) {
                if (Boolean.TRUE.equals(defenderOut) && !defender.isBlocking()) {
                    defender.stow();
                    defenderOut = false;
                } else {
                    defender.deploy();
                    defenderOut = true;
                }
                event = "defender " + (defenderOut ? "OUT" : "in") + " (right trigger)";
            }
            defenderTriggerDown = defenderTrigger;
            if (shootHeld && defender.isBlocking()) {
                defender.deploy();   // straight up it would block the balls
                defenderOut = true;
                event = "defender OUT (A: BLOCK would stop the shots)";
            }
            defender.update();
            shooter.holdGate(defender.isMoving());   // no balls into a swinging brace
            if (gamepad1.leftStickButtonWasPressed()) {
                forwardIsB = !forwardIsB;
                event = "forward = intake " + (forwardIsB ? "B" : "A");
            }
            double ends = forwardIsB ? 1.0 : -1.0;   // robot +X is the intake B end
            boolean trimUp = gamepad1.dpadUpWasPressed(), trimDown = gamepad1.dpadDownWasPressed();
            boolean trimReset = gamepad1.dpadLeftWasPressed() | gamepad1.dpadRightWasPressed();

            double stickFwd = deadband(-gamepad1.left_stick_y);
            double stickLeft = deadband(-gamepad1.left_stick_x);
            double stickTurn = gateService ? 0.0 : deadband(-gamepad1.right_stick_x);   // service: right stick = gate
            boolean sticksMoved = Math.max(Math.abs(stickFwd), Math.max(Math.abs(stickLeft), Math.abs(stickTurn)))
                    > CANCEL_STICK;

            // ---- Odometry state (from the last loop's check) ----
            boolean lost = watchdog.lost();
            boolean degraded = lost || (!watchdog.ok() && shot == Shot.IDLE);
            fallback.update(!watchdog.ok());   // every loop only while the IMU heading is in use

            // ---- Camera: the tracker uses only frames taken standing still ----
            Pose pose = follower.pose();
            HiveCamera.Frame frame = camera.poll();
            boolean imuStill = Math.abs(fallback.turnRate()) < Math.toRadians(VISION_STILL_TURN_DPS);
            boolean usable = lost
                    ? tracker.update(frame, new Pose(lastAim == null ? 0.0 : lastAim.robotX,
                            lastAim == null ? 0.0 : lastAim.robotY, fallback.heading()),
                            imuStill && Math.abs(stickFwd) + Math.abs(stickLeft) < 0.05)
                    : tracker.update(frame, follower);
            vlog.frame(clock.seconds(), frame, pose, follower.velocity(), tracker.still(), usable, autoCorrect,
                    relocalizing, shot.name());
            if (KALMAN_CORRECTION && autoCorrect && !lost && !relocalizing && watchdog.ok()) {
                kalman.update(clock.seconds(), pose, follower.velocity(), tracker.still(), frame);
            }
            if (usable && relocalizing && !lost) {
                relocalizer.add(frame, pose.heading());
                relocalizeWalls.add(frame);
                Pose seen = TagLocalizer.solvePose(frame, POSE_MIN_TAGS, POSE_MIN_SPAN_IN);
                if (seen != null) {
                    relocalizeVision.add(seen);
                }
                for (HiveCamera.Tag tag : frame.tags) {
                    relocalizeIds.add(tag.id);
                }
            }
            if (usable && autoCorrect && !lost && !relocalizing && shot == Shot.IDLE && frame != null
                    && !frame.tags.isEmpty()) {
                // This frame's position with the Pinpoint heading (median over its tags) + its own heading
                List<Double> xs = new ArrayList<>(), ys = new ArrayList<>();
                for (HiveCamera.Tag tag : frame.tags) {
                    double[] xy = TagLocalizer.robotPosition(tag, pose.heading());
                    xs.add(xy[0]);
                    ys.add(xy[1]);
                }
                Pose seen = TagLocalizer.solvePose(frame, POSE_MIN_TAGS, POSE_MIN_SPAN_IN);
                correctWindow.addLast(new double[]{clock.milliseconds(), median(xs), median(ys),
                        seen == null ? Double.NaN : seen.heading()});
            }
            while (!correctWindow.isEmpty() && clock.milliseconds() - correctWindow.peekFirst()[0] > CORRECT_WINDOW_MS) {
                correctWindow.removeFirst();
            }
            if (!tracker.still()) {
                correctWindow.clear();   // samples are only good for where John stood
            }
            if (frame != null && !frame.tags.isEmpty() && !cameraSawTags) {
                cameraSawTags = true;
                event = event == null ? "camera: first HIVE tag seen" : event + "; camera: first HIVE tag seen";
            }
            if (tracker.event() != null) {
                event = event == null ? tracker.event() : event + "; " + tracker.event();
                if (shot == Shot.MOVE || shot == Shot.AIM) {
                    // The other CELL is up: start the shot over for it (A is still held)
                    cancelShot("the " + tracker.upCellName() + " CELL is up");
                    event = event + "; " + requestShot();
                }
            }

            prof.lap("camera");
            // ---- Buttons ----
            if (trimUp || trimDown || trimReset) {
                shooter.setTrimRpm(trimReset ? 0.0 : shooter.trimRpm() + (trimUp ? TRIM_STEP_RPM : -TRIM_STEP_RPM));
                event = String.format(Locale.US, "flywheel trim %+.0f RPM", shooter.trimRpm());
            }
            // Re-localize: runs while X is held, done after RELOCALIZE_MS
            if (relocalizeHeld && !relocalizing && !relocalizeDone && shot == Shot.IDLE && lost) {
                // No odometry: only the heading, against a back wall (+90 audience / -90 far)
                relocalizing = true;
                relocalizeTimer.reset();
                double h = fallback.heading();
                double wallHeading = Math.toRadians(Math.cos(h - Math.PI / 2) >= 0 ? 90.0 : -90.0);
                boolean atWall = Math.abs(Math.toDegrees(normalize(h - wallHeading))) <= WALL_SNAP_DEG;
                relocalizeWall = atWall ? new Pose(0.0, 0.0, wallHeading) : null;
                event = atWall ? "re-align the IMU heading to the wall: keep Back held"
                        : "no odometry: re-align only with the camera wall flush on a back wall";
            }
            if (relocalizeHeld && !relocalizing && !relocalizeDone && shot == Shot.IDLE && !lost) {
                relocalizing = true;
                relocalizer.reset();
                relocalizeWalls.reset();
                relocalizeVision.clear();
                relocalizeIds.clear();
                relocalizeTimer.reset();
                relocalizeTurnsOff = false;
                event = "re-position from vision: keep Back held, stand still";
            }
            if (relocalizing && !relocalizeHeld) {
                relocalizing = false;
                event = "position mode unchanged: Back let go";
            }
            if (!relocalizeHeld) {
                relocalizeDone = false;
            }
            // Shoot: runs while A is held; a new one only after letting go
            if (lost) {
                if (shootHeld && !shotLatched) {
                    shotLatched = true;
                    intakeOn = false;   // a shot stops the intake
                    visionShot = true;
                    visionVolleyDone = false;
                    visionTarget = Double.NaN;
                    event = "vision shot (no odometry): drive into range, the heading locks onto the CELL";
                }
                if (!shootHeld && visionShot) {
                    shooter.cancel();
                    shooter.setPaused(false);
                    visionShot = false;
                    event = "vision shot cancelled: A let go";
                }
            }
            if (shootHeld && shot == Shot.IDLE && !shotLatched && !lost) {
                shotLatched = true;
                intakeOn = false;   // a shot stops the intake
                if (!watchdog.ok()) {
                    shotStatus = "can't aim: odometry " + watchdog.state();
                    event = shotStatus;
                } else {
                    String pick = pickCellIfUnknown(upFromAuto, clock.seconds());
                    event = (pick == null ? "" : pick + "; ") + requestShot();
                }
            }
            if (!shootHeld) {
                if (shot != Shot.IDLE) {
                    cancelShot("cancelled: A let go");
                    event = "shot cancelled: A let go";
                    spinHoldUntilS = clock.seconds() + SPIN_HOLD_AFTER_CANCEL_S;
                }
                shotLatched = false;
            }
            boolean turning = Math.abs(stickTurn) > CANCEL_STICK;
            if (shot != Shot.IDLE && sticksMoved) {
                if (AIM_WHILE_DRIVING && shootHeld && !turning && !lost) {
                    cancelShot("driving: heading on the CELL, stop to fire");
                    driveAim = true;
                    event = "shot paused: driving with A held (heading on the CELL; stop to fire)";
                } else {
                    cancelShot("cancelled: driver took over");
                    event = "shot cancelled: sticks";
                    spinHoldUntilS = clock.seconds() + SPIN_HOLD_AFTER_CANCEL_S;
                }
            }
            if (driveAim) {
                if (!shootHeld || lost || turning) {
                    driveAim = false;
                    event = !shootHeld ? "shot cancelled: A let go" : lost ? "shot cancelled: odometry lost"
                            : "shot cancelled: sticks (turn)";
                    spinHoldUntilS = clock.seconds() + SPIN_HOLD_AFTER_CANCEL_S;
                } else if (stickFwd == 0.0 && stickLeft == 0.0) {
                    // Stopped with A still held: the normal shot from here (moves into range if needed)
                    driveAim = false;
                    event = watchdog.ok() ? "stopped: " + requestShot() : "can't aim: odometry " + watchdog.state();
                }
            }
            if (shot != Shot.IDLE && watchdog.lost()) {
                cancelShot("cancelled: odometry lost");
                event = "shot cancelled: odometry lost";
            }

            // ---- Re-localize ----
            if (relocalizing && lost) {
                if (sticksMoved) {
                    relocalizing = false;
                    event = "re-align cancelled: moved";
                } else if (relocalizeTimer.milliseconds() >= RELOCALIZE_MS) {
                    relocalizing = false;
                    relocalizeDone = true;
                    if (relocalizeWall != null) {
                        double before = fallback.heading();
                        fallback.alignTo(relocalizeWall.heading());
                        event = String.format(Locale.US, "IMU heading re-aligned to the wall: %.1f -> %.1f deg",
                                Math.toDegrees(before), Math.toDegrees(relocalizeWall.heading()));
                    }
                }
            }
            if (relocalizing && !lost) {
                if (sticksMoved) {
                    relocalizing = false;
                    event = "re-localize cancelled: moved";
                } else if (relocalizeTimer.milliseconds() >= RELOCALIZE_MS && relocalizeTurnsOff) {
                    relocalizing = false;
                    relocalizeDone = true;   // once per hold
                    autoCorrect = false;
                    correctWindow.clear();
                    event = "position mode: ODOMETRY (vision corrections off)";
                } else if (relocalizeTimer.milliseconds() >= RELOCALIZE_MS) {
                    relocalizing = false;
                    relocalizeDone = true;   // once per hold
                    // Against a back wall: exact. Else the vision pose (keeping the Pinpoint heading
                    // when it agrees), else the tags with the Pinpoint heading.
                    Pose before = follower.pose();
                    Pose atWall = relocalizeWalls.found(MIN_RELOCALIZE_SAMPLES);
                    Pose vision = relocalizeVision.size() >= MIN_RELOCALIZE_SAMPLES ? medianPose(relocalizeVision) : null;
                    Pose fixed = null;
                    String how = null;
                    if (atWall != null) {
                        fixed = atWall;
                        how = atWall.x() > 0 ? "audience wall" : "far wall";
                    } else if (vision != null) {
                        double dh = Math.toDegrees(normalize(vision.heading() - before.heading()));
                        if (Math.abs(dh) <= KEEP_HEADING_DEG || Math.abs(dh) > FLIP_HEADING_DEG) {
                            // Close: the Pinpoint heading is more exact. Near 180 deg off: the vision
                            // fit is flipped (r0188), so the Pinpoint heading is kept as well.
                            fixed = relocalizer.count() >= MIN_RELOCALIZE_SAMPLES
                                    ? new Pose(relocalizer.x(), relocalizer.y(), before.heading())
                                    : null;
                            how = Math.abs(dh) <= KEEP_HEADING_DEG
                                    ? String.format(Locale.US, "vision, Pinpoint heading kept (vision %+.1f deg)", dh)
                                    : String.format(Locale.US, "tags with the Pinpoint heading; vision heading %+.0f deg "
                                            + "off: ignored (180 deg ambiguity)", dh);
                            if (fixed == null && Math.abs(dh) <= KEEP_HEADING_DEG) {
                                fixed = new Pose(vision.x(), vision.y(), before.heading());
                            }
                        } else {
                            fixed = vision;
                            how = String.format(Locale.US, "vision, heading too (%+.1f deg)", dh);
                        }
                    } else if (relocalizer.count() >= MIN_RELOCALIZE_SAMPLES) {
                        fixed = new Pose(relocalizer.x(), relocalizer.y(), before.heading());
                        how = "tags, Pinpoint heading (too few tags for a vision heading)";
                    }
                    if (fixed != null) {
                        follower.setPose(fixed);
                        watchdog.poseSet();
                        follower.manual(DrivePowers.zero());   // drop a hold in the old coordinates
                        headingHold = Double.NaN;
                        fallback.alignTo(fixed.heading());
                        autoCorrect = true;
                        correctWindow.clear();
                        kalman.reset();
                        startUnknown = false;
                        event = String.format(Locale.US, "re-positioned (%s, %d frames): %s -> %s; vision correction on",
                                how, relocalizeVision.size(), Drawing.format(before), Drawing.format(fixed))
                                + "; tags " + relocalizeIds;
                    } else {
                        event = "re-localize failed: " + relocalizer.count() + " tag readings (standing still? HIVE in "
                                + "view? against a back wall, both HIVEs may be tilted away from it: try the other wall)";
                    }
                }
            }

            // ---- Vision correction: small steps toward the median of the recent tag positions ----
            if (KALMAN_CORRECTION && autoCorrect && !lost && !relocalizing
                    && correctTimer.milliseconds() >= DriftKalman.APPLY_PERIOD_MS) {
                // ---- (or) the Kalman correction: a step toward its estimate, also while driving ----
                correctTimer.reset();
                Pose now = follower.pose();
                double[] est = kalman.estimate(now);
                double before = kalman.remainingIn();
                int[] counts = kalman.takeCounts();
                double[] st = watchdog.ok() && shot == Shot.IDLE ? kalman.step() : null;
                String result = st != null ? "applied" : watchdog.ok() && shot == Shot.IDLE ? "small" : "waiting";
                vlog.kalman(clock.seconds(), now, counts[0], counts[1], est[0], est[1], kalman.sigmaIn(), before,
                        st == null ? 0.0 : st[0], st == null ? 0.0 : st[1], result + "; " + kalman.lastResult());
                if (st != null) {
                    overlay.shift(st[0], st[1]);   // never setPose here: it erased a loop of motion each step
                    watchdog.poseSet();
                    if (velPose != null) {   // the step is not a speed (STRAIGHT HOLD, approach limit)
                        velPose = new Pose(velPose.x() + st[0], velPose.y() + st[1], velPose.heading());
                    }
                    if (stickFwd == 0.0 && stickLeft == 0.0 && stickTurn == 0.0) {
                        follower.manual(DrivePowers.zero());   // re-hold at the corrected pose
                    }
                    correctedIn += Math.hypot(st[0], st[1]);
                }
            }
            if (!KALMAN_CORRECTION && autoCorrect && !lost && watchdog.ok() && !relocalizing && shot == Shot.IDLE
                    && tracker.still()
                    && correctTimer.milliseconds() >= CORRECT_PERIOD_MS && correctWindow.size() >= CORRECT_MIN_SAMPLES) {
                correctTimer.reset();
                List<Double> xs = new ArrayList<>(), ys = new ArrayList<>(), hs = new ArrayList<>();
                Pose now = follower.pose();
                for (double[] w : correctWindow) {
                    xs.add(w[1]);
                    ys.add(w[2]);
                    double dh = Double.isNaN(w[3]) ? Double.NaN : normalize(w[3] - now.heading());
                    if (!Double.isNaN(dh) && Math.abs(Math.toDegrees(dh)) <= CORRECT_HEADING_REJECT_DEG) {
                        hs.add(dh);   // a far-off (flipped) vision heading is never followed
                    }
                }
                double ex = median(xs) - now.x();
                double ey = median(ys) - now.y();
                double off = Math.hypot(ex, ey);
                double hsDeg = hs.isEmpty() ? Double.NaN : Math.toDegrees(median(hs));
                if (off > CORRECT_REJECT_IN) {
                    vlog.correction(clock.seconds(), now, correctWindow.size(), median(xs), median(ys), hs.size(), hsDeg,
                            off, 0.0, 0.0, 0.0, "rejected");
                    if (clock.milliseconds() - lastRejectLogMs > 5000) {
                        lastRejectLogMs = clock.milliseconds();
                        event = String.format(Locale.US, "vision disagrees by %.0f in: not corrected (Start: odometry only)", off);
                    }
                } else {
                    double scale = Math.min(1.0, CORRECT_MAX_STEP_IN / Math.max(1e-9, CORRECT_GAIN * off));
                    double sx = CORRECT_GAIN * ex * scale;
                    double sy = CORRECT_GAIN * ey * scale;
                    double sh = 0.0;
                    if (hs.size() >= CORRECT_MIN_SAMPLES) {
                        double dh = median(hs);
                        if (Math.abs(Math.toDegrees(dh)) > CORRECT_HEADING_DEADBAND_DEG) {
                            double maxStep = Math.toRadians(HEADING_MAX_STEP_DEG);
                            sh = Math.max(-maxStep, Math.min(maxStep, HEADING_GAIN * dh));
                        }
                    }
                    boolean apply = Math.hypot(sx, sy) > 0.02 || sh != 0.0;
                    vlog.correction(clock.seconds(), now, correctWindow.size(), median(xs), median(ys), hs.size(), hsDeg,
                            off, apply ? sx : 0.0, apply ? sy : 0.0, apply ? Math.toDegrees(sh) : 0.0, apply ? "applied" : "small");
                    if (apply) {
                        follower.setPose(new Pose(now.x() + sx, now.y() + sy, normalize(now.heading() + sh)));
                        watchdog.poseSet();
                        follower.manual(DrivePowers.zero());   // re-hold at the corrected pose
                        headingHold = Double.NaN;
                        correctedIn += Math.hypot(sx, sy);
                    }
                }
            }

            // ---- Aim and shoot ----
            String shotEvent = updateShot();
            if (shotEvent != null) {
                event = shotEvent;
            }

            // ---- Drive (while moving / aiming / shooting the follower drives itself) ----
            if (degraded && shot == Shot.IDLE) {
                // Pedro gets no command meanwhile, so it does not drive back to an old hold on RESUMED
                follower.manual(DrivePowers.zero());
            }
            if (shot != Shot.IDLE || degraded) {
                headingHold = Double.NaN;   // aiming / the IMU drive turns John: take the heading again after
            }
            if (shot == Shot.IDLE && !degraded) {
                double[] drv = shapeDrive(stickFwd, stickLeft);   // response curve, times DRIVE_SCALE
                double turnCmd = shapeTurn(stickTurn);
                DrivePowers powers = withFloor(ROBOT_CENTRIC
                        ? new DrivePowers(ends * drv[0], ends * drv[1], turnCmd)
                        : ManualDrive.fieldCentric(drv[0], drv[1], turnCmd,
                                pose.heading(), -driverFacing()));   // Pedro turns the sticks by -(heading + offset)
                // Heading hold: forget it while the driver turns (or aim assist owns the heading); take
                // the heading again once the turn has settled
                boolean translating = stickFwd != 0.0 || stickLeft != 0.0;
                if (!HEADING_HOLD || stickTurn != 0.0 || assistHeld || driveAim) {
                    headingHold = Double.NaN;
                } else if (Double.isNaN(headingHold)
                        && Math.abs(follower.velocity().omega) < Math.toRadians(HEADING_HOLD_SETTLE_DPS)) {
                    headingHold = pose.heading();
                }
                if (!assistHeld && !driveAim && translating && !Double.isNaN(headingHold)) {
                    DrivePowers locked = ManualDrive.headingLock(follower,
                            Controller.proportional(HEADING_HOLD_KP), powers, headingHold);
                    double turn = Math.max(-HEADING_HOLD_MAX_TURN, Math.min(HEADING_HOLD_MAX_TURN, locked.turn()));
                    powers = new DrivePowers(locked.forward(), locked.strafe(), turn);
                } else if (HEADING_HOLD && HEADING_DAMP_KP > 0 && !assistHeld && !driveAim && translating
                        && stickTurn == 0.0) {
                    // Turn stick let go, the turn not settled yet: brake the rotation (heading hold takes over after)
                    double turn = -HEADING_DAMP_KP * follower.velocity().omega;
                    turn = Math.max(-HEADING_HOLD_MAX_TURN, Math.min(HEADING_HOLD_MAX_TURN, turn));
                    powers = new DrivePowers(powers.forward(), powers.strafe(), turn);
                }
                // STRAIGHT HOLD: push back the drift across the commanded field line
                double cmdDir = Double.NaN;
                if (translating && !ROBOT_CENTRIC && !assistHeld && !driveAim) {
                    double h = pose.heading();
                    double dx = powers.forward() * Math.cos(h) - powers.strafe() * Math.sin(h);   // robot -> field
                    double dy = powers.forward() * Math.sin(h) + powers.strafe() * Math.cos(h);
                    double mag = Math.hypot(dx, dy);
                    if (mag > 1e-6) {
                        cmdDir = Math.atan2(dy, dx);
                        boolean steady = !Double.isNaN(lastCmdDir)
                                && Math.abs(normalize(cmdDir - lastCmdDir)) <= Math.toRadians(STRAIGHT_STEADY_DEG);
                        double ux = dx / mag, uy = dy / mag;
                        double along = fieldVel[0] * ux + fieldVel[1] * uy;
                        double cross = -fieldVel[0] * uy + fieldVel[1] * ux;   // + = drifting to the left of the line
                        if (STRAIGHT_HOLD && steady && along >= STRAIGHT_MIN_SPEED_IPS && watchdog.ok()) {
                            double c = Math.max(-STRAIGHT_MAX, Math.min(STRAIGHT_MAX, -STRAIGHT_KP * cross));
                            double cx = -uy * c, cy = ux * c;   // field push across the line
                            double cf = cx * Math.cos(h) + cy * Math.sin(h);   // field -> robot
                            double cs = -cx * Math.sin(h) + cy * Math.cos(h);
                            powers = new DrivePowers(powers.forward() + cf, powers.strafe() + cs, powers.turn());
                        }
                    }
                }
                lastCmdDir = cmdDir;
                if (!startUnknown) {
                    powers = approach.limit(powers, pose, fieldVel);
                    if (approach.limiting() && !approachWas && event == null) {
                        event = approach.status();
                    }
                    approachWas = approach.limiting();
                }
                if (assistHeld || driveAim) {
                    // Aim assist: the driver drives, the heading locks onto the CELL
                    DrivePowers locked = ManualDrive.headingLock(follower,
                            Controller.proportional(AIM_ASSIST_KP), powers, aimer.aimHeading(pose));
                    double turn = Math.max(-AIM_ASSIST_MAX_TURN, Math.min(AIM_ASSIST_MAX_TURN, locked.turn()));
                    follower.manual(new DrivePowers(locked.forward(), locked.strafe(), turn));
                } else if (holdMode) {
                    QuietHold.driveOrHold(follower, powers);   // no hum at a near-miss hold (QuietHold)
                } else {
                    follower.manual(powers);
                }
            }
            prof.lap("control");
            follower.update();
            OdometryWatchdog.State state = watchdog.check(follower);
            prof.lap("follower");
            pose = follower.pose();
            if (pose != null) {   // odometry speed for STRAIGHT HOLD (from the poses: no frame question)
                double tNow = clock.seconds();
                if (velPose != null && tNow - velT > 1e-3) {
                    double k = 0.35;   // low-pass
                    fieldVel[0] += k * ((pose.x() - velPose.x()) / (tNow - velT) - fieldVel[0]);
                    fieldVel[1] += k * ((pose.y() - velPose.y()) / (tNow - velT) - fieldVel[1]);
                }
                velPose = pose;
                velT = tNow;
            }
            if (watchdog.ok() && fallback.fresh()) {
                fallback.alignTo(pose.heading());   // the IMU carries on from here if the Pinpoint fails
            }

            // ---- Without odometry: drive the motors directly, field-centric on the IMU ----
            String visionStatus = null;
            if (degraded) {
                if (lost && (visionShot || assistHeld)) {
                    VisionAim aim = VisionAim.solve(frame, red, tracker.upAudience(), fallback.heading());
                    if (aim != null) {
                        lastAim = aim;
                        lastAimMs = clock.milliseconds();
                        if (imuStill || Double.isNaN(visionTarget)) {
                            visionTarget = normalize(fallback.heading() + aim.turn);
                        }
                    }
                }
                boolean fresh = lastAim != null && clock.milliseconds() - lastAimMs <= VISION_MAX_AGE_MS;
                double turn = shapeTurn(stickTurn);
                double[] drv = shapeDrive(stickFwd, stickLeft);
                double error = Double.NaN;
                if (lost && (visionShot || assistHeld) && !Double.isNaN(visionTarget)) {
                    error = normalize(visionTarget - fallback.heading());
                    turn = Math.max(-FALLBACK_MAX_TURN, Math.min(FALLBACK_MAX_TURN, FALLBACK_KP * error));
                }
                if (ROBOT_CENTRIC) {
                    fallback.drive(ends * drv[0], ends * drv[1], turn);
                } else {
                    fallback.driveFieldCentric(drv[0], drv[1], turn, driverFacing());
                }

                if (lost && visionShot) {
                    String problem = fresh ? lastAim.zoneProblem() : "the camera does not see the "
                            + tracker.upCellName() + " CELL: turn toward it";
                    boolean onAim = !Double.isNaN(error) && Math.abs(error) <= Math.toRadians(Aimer.FIRE_TOLERANCE_DEG);
                    boolean sticksStill = Math.abs(stickFwd) + Math.abs(stickLeft) < 0.05;
                    if (fresh) {
                        shooter.setDistance(lastAim.distance);
                    }
                    if (problem == null && onAim && sticksStill && !shooter.firing() && !visionVolleyDone) {
                        shooter.startVolley();
                        event = String.format(Locale.US, "vision volley at the %s CELL from %.0f in", tracker.upCellName(),
                                lastAim.distance);
                    }
                    shooter.setPaused(!(onAim && sticksStill));
                    if (wasFiring && !shooter.firing()) {
                        visionVolleyDone = true;
                        shooter.setPaused(false);
                    }
                    visionStatus = visionVolleyDone ? "volley done (let go of A)"
                            : problem != null ? problem + (fresh && lastAim.hint() != null ? ": " + lastAim.hint() : "")
                            : !onAim ? String.format(Locale.US, "turning (%.1f deg off)", Math.toDegrees(Math.abs(error)))
                            : !sticksStill ? "in range: stop driving to fire" : shooter.firing() ? "firing" : "ready";
                }
            }
            wasFiring = shooter.firing();

            prof.lap("fallback");
            // ---- Shooter, intakes ----
            double[] target = tracker.target();
            double distance = Math.hypot(target[0] - pose.x(), target[1] - pose.y());
            if (!lost) {
                shooter.setDistance(ShootingZone.shotDistance(pose.x(), pose.y(), tracker.upAudience(), red));
            }
            boolean leftTrigger = gamepad1.left_trigger > 0.5;
            if (leftTrigger && !leftTriggerWas) {
                CURVED_DRIVE = !CURVED_DRIVE;
                event = "sticks " + (CURVED_DRIVE ? "CURVED" : "LINEAR") + " (left trigger)";
            }
            leftTriggerWas = leftTrigger;
            if (gamepad1.xWasPressed()) {
                PRESPIN_IN_ZONE = !PRESPIN_IN_ZONE;
                event = "flywheel pre-spin " + (PRESPIN_IN_ZONE ? "ON" : "OFF") + " (X)";
            }
            String spinEvent = updatePrespin(pose, watchdog.lost(), fourthBall.count(), clock.seconds());
            if (spinEvent != null) {
                event = event == null ? spinEvent : event + "; " + spinEvent;
            }
            boolean spinHold = clock.seconds() < spinHoldUntilS;   // just after a cancel: keep it spinning
            shooter.setSpin(shot != Shot.IDLE || visionShot || prespin || spinHold || driveAim);
            String shooterEvent = shooter.update();
            if (shooterEvent != null) {
                event = event == null ? shooterEvent : event + "; " + shooterEvent;
            }
            if (intakeToggle) {
                intakeOn = !intakeOn;
                event = event == null ? (intakeOn ? "intakes on" : "intakes off") : event;
            }
            // Both intakes whenever on (2026-12-09: no longer only the one the robot drives toward).
            // B held reverses (e.g. to clear a ball).
            boolean feeding = INTAKE_WHILE_FIRING && !Double.isNaN(shooter.openSeconds());   // gate open: feed it
            boolean manualReverse = gamepad1.b && !gateService;
            boolean autoReverse = REVERSE_WHEN_FULL && intakeOn && !feeding && !manualReverse && fourthBall.present()
                    && fourthBall.heldMs() >= REVERSE_DELAY_MS;
            if (autoReverse != fullReverse) {
                fullReverse = autoReverse;
                String e = autoReverse ? "launcher full (4 balls): intakes in reverse" : "intakes forward again (not full)";
                event = event == null ? e : event + "; " + e;
            }
            double intakePower = manualReverse || autoReverse ? -Intake.POWER : intakeOn || feeding ? Intake.POWER : 0.0;
            intake.set(intakePower);
            boolean gateOpen = !Double.isNaN(shooter.openSeconds());
            String volleyCount = fourthBall.volley(gateOpen,   // shots off the count; empty after a full volley
                    shooter.flywheel().targetRpm() - shooter.flywheel().rpm(), gateOpen ? shooter.openSeconds() : 0.0);
            if (volleyCount != null) {
                event = event == null ? volleyCount : event + "; " + volleyCount;
            }
            AutoSettings.saveBallCount(blackboard, fourthBall.count());

            prof.lap("shooter");
            // ---- Telemetry, Dashboard, log ----
            // Short lines for the drivers (the Driver Station wraps past ~40 characters), the most
            // important first; warnings only when something is wrong. TELEMETRY_DETAILS adds the rest.
            double[] zt = zoneTarget();
            String zone = ShootingZone.problem(pose.x(), pose.y(), zt[0], zt[1], tracker.upAudience(),
                    ZONE_TOLERANCE_IN, ZONE_TOLERANCE_DEG);
            if (gateService) {
                telemetry.addLine(String.format(Locale.US, "GATE SERVICE: right stick up/down turns the gate (%.0f deg)",
                        shooter.indexer().degrees()));
                telemetry.addLine("Y = it is CLOSED (vertical down) here;  B = cancel");
            } else if (shooter.indexer().zeroUnsure()) {
                telemetry.addLine("!!! GATE ZERO UNSURE: not vertical down when closed? hold Y");
            }
            if (startUnknown) {
                telemetry.addLine("!!! START POSE UNKNOWN: hold Back on tags");
            }
            if (!cameraSawTags) {
                telemetry.addLine("!!! CAMERA: NO TAG SEEN YET");
            }
            if (HubReads.resets() != hubResetsAtStart) {
                telemetry.addLine("!!! EXP. HUB LOST POWER: battery?");
            }
            if (watchdog.lost()) {
                telemetry.addLine("!!! NO ODOMETRY: IMU drive, A = vision shot");
                telemetry.addLine("Vision shot: " + (visionShot ? (visionStatus == null ? "..." : visionStatus) : "off"));
            } else if (!watchdog.ok()) {
                telemetry.addLine("!!! ODOMETRY PAUSED: IMU drive");
            }
            if (fourthIn) {
                telemetry.addLine("Balls: 4 (launcher full)");
            } else {
                telemetry.addLine("Balls: " + (fourthBall.count() < 0 ? "unknown" : fourthBall.count() + " (estimate)"));
            }
            if (driveAim) {
                telemetry.addLine(">>> AIMING WHILE DRIVING: stop to fire");
            } else if (shot != Shot.IDLE) {
                telemetry.addLine(">>> " + shot + (shotStatus.isEmpty() ? "" : ": " + shotStatus));
            } else if (zone == null) {
                telemetry.addLine(">>> IN RANGE: hold A to shoot");
            } else {
                telemetry.addLine(">>> " + zone);
            }
            telemetry.addData("CELL", "%s up, %.0f in%s", tracker.upCellName(), distance,
                    tracker.recentSightings() > 0 ? "" : " (not seen)");
            Flywheel fw = shooter.flywheel();
            telemetry.addData("Flywheel", "%s%s%s",
                    fw.isOn() ? String.format(Locale.US, "%.0f / %.0f%s", fw.rpm(), fw.targetRpm(), fw.atSpeed() ? " READY" : "")
                            : "off",
                    shooter.trimRpm() == 0 ? "" : String.format(Locale.US, " trim %+.0f", shooter.trimRpm()),
                    PRESPIN_IN_ZONE ? " | pre-spin" : "");
            telemetry.addData("Intakes", intake.status());
            if (defenderOut != null) {
                telemetry.addData("Defender", defender.status() + " (RT)");
            }
            telemetry.addData("Sticks", (CURVED_DRIVE ? "CURVED (LT)" : "linear (LT)")
                    + (HEADING_HOLD ? ", heading hold" : ""));
            if (ROBOT_CENTRIC) {
                telemetry.addData("Drive", "ROBOT-centric, fwd = intake " + (forwardIsB ? "B" : "A"));
            }
            if (autoCorrect) {
                telemetry.addData("Position", KALMAN_CORRECTION ? "VISION-CORRECTED, Kalman (Start: off)"
                        : "VISION-CORRECTED (Start: off)");
            }
            if (relocalizing) {
                telemetry.addData("Re-positioning", "%d readings", relocalizer.count());
            }
            if (TELEMETRY_DETAILS) {
                telemetry.addData("Pose (FTC)", Drawing.format(pose));
                if (approach.limiting()) {
                    telemetry.addLine(approach.status());
                }
                telemetry.addData("Target", "(%.1f, %.1f) %s", target[0], target[1], tracker.source());
                telemetry.addData("Shooter", shooter.status());
                if (autoCorrect) {
                    if (KALMAN_CORRECTION) {
                        telemetry.addData("Corrected", "%.1f in (Kalman: +-%.1f in, %.1f in to go; %s)", correctedIn,
                                kalman.sigmaIn(), kalman.remainingIn(), kalman.lastResult());
                    } else {
                        telemetry.addData("Corrected", "%.1f in, %d samples", correctedIn, correctWindow.size());
                    }
                }
                if (relocalizing) {
                    telemetry.addData("Re-position", "%d vision poses; %s", relocalizeVision.size(),
                            relocalizeWalls.describe(MIN_RELOCALIZE_SAMPLES));
                }
                telemetry.addData("Camera", camera.status());
                telemetry.addData("Pinpoint", "%s, %s", state, watchdog.status());
                telemetry.addData("IMU check", "%s, offset %.1f deg", fallback.status(), fallback.offsetDeg());
                telemetry.addLine("A shoot | RS aim assist | bumpers intake");
                telemetry.addLine("B reverse | Y indexer back | X pre-spin");
                telemetry.addLine("LT sticks linear / curved");
                telemetry.addLine("dpad trim | Back re-position | Start odom");
            }
            telemetry.update();
            prof.lap("telemetry");

            Pose aimPose = shot == Shot.AIM || shot == Shot.FIRE ? aimer.aimPose() : null;
            TelemetryPacket packet = new TelemetryPacket(Drawing.drawDefaultField());
            Drawing.drawField(packet.fieldOverlay());
            Drawing.drawRobot(packet.fieldOverlay(), pose);
            Drawing.drawBallCount(packet.fieldOverlay(), pose, fourthBall);
            Drawing.drawTags(packet.fieldOverlay(), pose, frame);
            Drawing.drawTarget(packet.fieldOverlay(), shot != Shot.IDLE ? pose : null, target[0], target[1], "orange");
            if (aimPose != null) {
                Drawing.drawRobotOutline(packet.fieldOverlay(), aimPose, "orange", null);
            }
            if (moveGoal != null && shot == Shot.MOVE) {
                Drawing.drawRobotOutline(packet.fieldOverlay(), moveGoal, "orange", "shoot here");
            }
            // Numbers for the Dashboard's Graph view (practice only: the Dashboard is off in matches)
            packet.put("flywheelRpm", shooter.flywheel().rpm());
            packet.put("flywheelTargetRpm", shooter.flywheel().isOn() ? shooter.flywheel().targetRpm() : 0.0);
            packet.put("flywheelTrim", shooter.flywheel().trim());
            packet.put("batteryV", shooter.flywheel().voltage());
            packet.put("indexerSteps", shooter.indexer().stepCount());
            dashboard.sendTelemetryPacket(packet);
            prof.lap("dashboard");

            Object[] cam = TagLocalizer.logCheck(frame, pose);   // odometry check (camera position, odometry heading)
            Object[] pods = watchdog.podReadings();   // raw pod counts and Pinpoint velocities (no extra read)
            Object[] drv = org.firstinspires.ftc.teamcode.John.Pedro.DriveLog.readings(follower);   // wheel powers, path errors
            Pose odo = overlay.odometryOnly();
            log.row(clock.seconds(), shot, pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                    aimPose == null ? null : Math.toDegrees(aimPose.heading()), target[0], target[1], tracker.source(),
                    distance, shooter.flywheel().isOn() ? shooter.flywheel().targetRpm() : 0.0, shooter.flywheel().rpm(),
                    shooter.flywheel().mode(), shooter.indexer().stepCount(), shooter.indexer().degrees(),
                    shooter.indexer().gateDegrees(), frame == null ? null : frame.ids(),
                    tracker.upCellName(), tracker.hiveStateName(), Double.isNaN(tracker.upHeight()) ? null : tracker.upHeight(),
                    tracker.tipsSeen(), state, stickFwd, stickLeft, stickTurn,
                    Double.isNaN(headingHold) ? null : Math.toDegrees(headingHold), shooter.flywheel().voltage(),
                    cam[0], cam[1], cam[2], intake.status(), intake.velocityA(), intake.velocityB(), buttonsHeld(),
                    pods[0], pods[1], pods[2], pods[3], pods[4], pods[5],
                    drv[0], drv[1], drv[2], drv[3], drv[4], drv[5],
                    fourthBall.isConfigured() ? (fourthIn ? 1 : fourthBall.passing() ? 2 : 0) : null,   // 2: passing
                    Double.isNaN(fourthBall.alpha()) ? null : fourthBall.alpha(),   // the last raw reading
                    fourthBall.isConfigured() ? fourthBall.count() : null,
                    odo.x(), odo.y(), Math.toDegrees(odo.heading()), fallback.fresh() ? fallback.yawDeg() : null, event);   // -1: unknown, 4: full
            prof.lap("log");
            prof.end();
        }
        prof.close();
        ballLight.off();
        shooter.stop();
        intake.off();
        camera.stop();
        log.close();
        vlog.close();
        watchdog.close();
    }

    // =========================================================================
    // Start position
    // =========================================================================

    /**
     * The pose against the audience wall (X > 0) or the far wall, whichever half John is in: camera
     * wall flush on it, shooter facing the field (audience: heading +90; far: -90); Y kept.
     */
    /**
     * The gamepad1 controls held this loop, for the log ("buttons" column): which controls the drivers
     * use, how often, and presses that did nothing. Triggers count as held over 0.5. Empty = none.
     */
    private String buttonsHeld() {
        StringBuilder b = new StringBuilder();
        if (gamepad1.a) b.append("A ");
        if (gamepad1.b) b.append("B ");
        if (gamepad1.x) b.append("X ");
        if (gamepad1.y) b.append("Y ");
        if (gamepad1.left_bumper) b.append("LB ");
        if (gamepad1.right_bumper) b.append("RB ");
        if (gamepad1.left_trigger > 0.5) b.append("LT ");
        if (gamepad1.right_trigger > 0.5) b.append("RT ");
        if (gamepad1.dpad_up) b.append("DU ");
        if (gamepad1.dpad_down) b.append("DD ");
        if (gamepad1.dpad_left) b.append("DL ");
        if (gamepad1.dpad_right) b.append("DR ");
        if (gamepad1.left_stick_button) b.append("LSB ");
        if (gamepad1.right_stick_button) b.append("RSB ");
        if (gamepad1.back) b.append("BACK ");
        if (gamepad1.start) b.append("START ");
        return b.toString().trim();
    }

    private static Pose backWallPose(Pose pose) {
        boolean audience = pose.x() >= 0;
        double x = (FieldGeometry.WALL - RobotGeometry.WIDTH_IN / 2.0) * (audience ? 1.0 : -1.0);
        return new Pose(x, pose.y(), Math.toRadians(audience ? 90.0 : -90.0));
    }

    /** Start pose for the alliance with the Game Setup tile (or C1): X and heading are the wall's. */
    private Pose wallPose(AutoSettings settings) {
        return AutoSettings.startPose(red ? AutoSettings.Alliance.RED : AutoSettings.Alliance.BLUE, settings.tile());
    }

    // =========================================================================
    // Aim and shoot
    // =========================================================================

    /**
     * If nobody knows which CELL is up (no camera confirmation in UP_CELL_TRUST_S and UP_CELL_TRUST_IN, nor the
     * autonomous' at the start), target the closest CELL of our HIVE. Returns what it did, or null.
     */
    private String pickCellIfUnknown(boolean upFromAuto, double seconds) {
        boolean known = (tracker.msSinceConfirmed() <= UP_CELL_TRUST_S * 1000.0
                && tracker.inchesSinceConfirmed(follower.pose()) <= UP_CELL_TRUST_IN)
                || (upFromAuto && seconds <= UP_CELL_TRUST_S);
        if (known) {
            return null;
        }
        Pose here = follower.pose();
        double y = HiveTags.hiveY(red);
        double toAudience = Math.hypot(HiveTags.cellX(true, true) - here.x(), y - here.y());
        double toFar = Math.hypot(HiveTags.cellX(false, true) - here.x(), y - here.y());
        tracker.setUpAudience(toAudience <= toFar);
        return "up CELL not known recently: the closest, the " + tracker.upCellName() + " CELL";
    }

    /**
     * Where the shooting zone is measured from: the up CELL's NOMINAL place (HiveTags), the same as the
     * shot distance the speed table is fitted on (ShootingZone.shotDistance). Not the camera's CELL
     * (tracker.target()), which only aims: it scattered 11-15 in (p10-p90, r3627), so a spot planned
     * at 48 in read 44.5 once the camera took over, and the volley stopped "too close" (2026-12-09).
     */
    private double[] zoneTarget() {
        return new double[]{HiveTags.cellX(tracker.upAudience(), true), HiveTags.hiveY(red)};
    }

    /** Aim and shoot from here if in the shooting zone, else drive into it first. */
    private String requestShot() {
        Pose here = follower.pose();
        double[] t = zoneTarget();
        String problem = ShootingZone.problem(here.x(), here.y(), t[0], t[1], tracker.upAudience(),
                ZONE_TOLERANCE_IN, ZONE_TOLERANCE_DEG);
        if (problem == null) {
            return startAim();
        }
        // The whole field: the own-half rule is for the autonomous (r0169: from just over the middle
        // line it drove 37" instead of backing up 6")
        Pose spot = ShootingZone.nearestSpot(here, t[0], t[1], tracker.upAudience(), red, false);
        if (spot == null) {
            shotStatus = problem + ", and no spot in range on the field";
            return "no shot: " + shotStatus;
        }
        spot = spot.withHeading(aimer.aimHeading(spot));   // with the trim
        List<double[]> route = ShootingZone.route(here, spot, red);
        follower.follow(routePath(here, route, spot));
        watcher.start();
        moveGoal = spot;
        shot = Shot.MOVE;
        moveTimer.reset();
        double length = 0;
        for (int i = 1; i < route.size(); i++) {
            length += Math.hypot(route.get(i)[0] - route.get(i - 1)[0], route.get(i)[1] - route.get(i - 1)[1]);
        }
        shotStatus = String.format(Locale.US, "%s: driving %.0f in to %s%s", problem, length, Drawing.format(spot),
                ShootingZone.goesUnderHive(route) ? " under the HIVE" : route.size() > 2 ? " around the HIVE" : "");
        return "move to shoot: " + shotStatus;
    }

    /**
     * The route as one path at MOVE_SPEED_IPS, the shooter turning toward the CELL along the way
     * (Aimer.facingTarget, blending from the start heading), so it arrives aimed.
     */
    private Path routePath(Pose start, List<double[]> route, Pose goal) {
        Path[] legs = new Path[route.size() - 1];
        for (int i = 0; i < legs.length; i++) {
            Pose a = new Pose(route.get(i)[0], route.get(i)[1], start.heading());
            Pose b = new Pose(route.get(i + 1)[0], route.get(i + 1)[1], goal.heading());
            legs[i] = line(a, b).heading(aimer.facingTarget(i == 0 ? start.heading() : null));
        }
        Path p = legs.length == 1 ? legs[0] : path(legs);
        return MOVE_SPEED_IPS > 0 ? p.with(foresight.maxVelocityConstraint.at(MOVE_SPEED_IPS)) : p;
    }

    /**
     * Pre-spin: on while John is in or near the shooting zone of either CELL of our HIVE (PRESPIN_IN_ZONE)
     * with PRESPIN_MIN_BALLS or more ({@code balls}; negative: unknown, taken as enough), and PRESPIN_HOLD_S
     * after that; off once the odometry is LOST. Returns an event when it changes.
     */
    private String updatePrespin(Pose pose, boolean noOdometry, int balls, double nowS) {
        boolean near = false;
        if (PRESPIN_IN_ZONE && !noOdometry && (balls < 0 || balls >= PRESPIN_MIN_BALLS)) {
            double y = HiveTags.hiveY(red);
            for (boolean audience : new boolean[]{true, false}) {
                near |= ShootingZone.problem(pose.x(), pose.y(), HiveTags.cellX(audience, true), y, audience,
                        PRESPIN_MARGIN_IN, PRESPIN_MARGIN_DEG) == null;
            }
        }
        if (near) {
            prespinUntilS = nowS + PRESPIN_HOLD_S;
        }
        boolean on = PRESPIN_IN_ZONE && !noOdometry && nowS <= prespinUntilS;
        if (on == prespin) {
            return null;
        }
        prespin = on;
        return on ? "flywheel pre-spin: near the shooting zone, balls " + (balls < 0 ? "unknown" : balls)
                : "flywheel pre-spin off";
    }

    private String startAim() {
        shot = Shot.AIM;
        shotStatus = "turning";
        return aimer.start();
    }

    private void cancelShot(String why) {
        if (shot != Shot.IDLE) {
            follower.manual(DrivePowers.zero());
        }
        shooter.cancel();
        shot = Shot.IDLE;
        moveGoal = null;
        shotStatus = why;
    }

    /** Runs the move / aim / volley; returns an event or null. */
    private String updateShot() {
        Pose pose = follower.pose();
        switch (shot) {
            case MOVE:
                if (moveTimer.milliseconds() > 100 && !follower.following()) {
                    Pose goal = moveGoal;
                    moveGoal = null;
                    return String.format(Locale.US, "at the shooting spot (%.1f in from %s); %s",
                            Math.hypot(pose.x() - goal.x(), pose.y() - goal.y()), Drawing.format(goal), startAim());
                }
                PathWatcher.Trip trip = watcher.check();
                // Stopped short of the spot (BLOCKED, or still in the path's last inches, e.g. against a
                // wall: r4004 pushed 1.5" short until A was let go): shoot from here if in range.
                boolean stuck = trip == PathWatcher.Trip.BLOCKED
                        || (trip == PathWatcher.Trip.NONE && follower.following() && watcher.stalled());
                if (stuck) {
                    String why = trip == PathWatcher.Trip.BLOCKED ? watcher.reason()
                            : String.format(Locale.US, "stuck %.1f in short of %s",
                                    Math.hypot(pose.x() - moveGoal.x(), pose.y() - moveGoal.y()), Drawing.format(moveGoal));
                    double[] t = zoneTarget();
                    if (ShootingZone.problem(pose.x(), pose.y(), t[0], t[1], tracker.upAudience(),
                            ZONE_TOLERANCE_IN, ZONE_TOLERANCE_DEG) == null) {
                        moveGoal = null;
                        return why + "; in range here: " + startAim();
                    }
                    cancelShot("stopped: " + why);
                    return shotStatus;
                }
                if (trip != PathWatcher.Trip.NONE) {
                    cancelShot("stopped: " + watcher.reason());
                    return shotStatus;
                }
                if (moveTimer.milliseconds() > MOVE_TIMEOUT_MS) {
                    cancelShot("could not reach the shooting spot");
                    return shotStatus;
                }
                return null;
            case AIM: {
                Aimer.Result r = aimer.update();
                shotStatus = aimer.status();
                if (r == Aimer.Result.AIMED) {
                    shot = Shot.FIRE;
                    shooter.startVolley();
                    shotStatus = "firing";
                } else if (r == Aimer.Result.FAILED) {
                    cancelShot(aimer.status());
                }
                return aimer.event();
            }
            case FIRE: {
                // Still in range of the (current) up CELL? The zone is checked when A starts the shot; a
                // switch of the up CELL or a push can leave it mid-volley (2026-12-06 r3593, 724 s: the up
                // CELL switched during a pause, and the rest of the volley went at the other CELL from 69 in,
                // past the zone's 64 in). Then stop: A again re-plans (drive into range, aim).
                double[] t = zoneTarget();
                String zone = ShootingZone.problem(pose.x(), pose.y(), t[0], t[1], tracker.upAudience(),
                        ZONE_TOLERANCE_IN, ZONE_TOLERANCE_DEG);
                if (zone != null && shooter.firing()) {
                    String why = "volley stopped, out of range: " + zone + " (A again)";
                    cancelShot(why);
                    return why;
                }
                if (shooter.firing()) {
                    shooter.setPaused(!aimer.keepAim());   // bumped off aim: hold fire
                }
                if (!shooter.firing()) {
                    shooter.setPaused(false);
                    String done = shooter.stuck() ? "indexer stuck: clear the ball, then A again" : "volley done";
                    cancelShot(done);
                    return done;
                }
                shotStatus = shooter.status();
                return aimer.event();
            }
            default:
                return null;
        }
    }

    // =========================================================================
    // Helpers
    // =========================================================================

    private static double median(List<Double> v) {
        List<Double> s = new ArrayList<>(v);
        Collections.sort(s);
        int n = s.size();
        return n == 0 ? Double.NaN : n % 2 == 1 ? s.get(n / 2) : (s.get(n / 2 - 1) + s.get(n / 2)) / 2.0;
    }

    /** Median of each of x, y and heading (the heading around the first one, wrap-safe). */
    private static Pose medianPose(List<Pose> poses) {
        List<Double> xs = new ArrayList<>(), ys = new ArrayList<>(), hs = new ArrayList<>();
        double ref = poses.get(0).heading();
        for (Pose p : poses) {
            xs.add(p.x());
            ys.add(p.y());
            hs.add(normalize(p.heading() - ref));
        }
        return new Pose(median(xs), median(ys), normalize(ref + median(hs)));
    }

    /** Field direction the driver looks along (FTC, radians): red +90 deg, blue -90 deg. */
    private double driverFacing() {
        return Math.toRadians(red ? 90.0 : -90.0);
    }

    /** The response curve: (1 - k) x + k x^3, for x in [0, 1]. */
    private static double curve(double x, double k) {
        return (1.0 - k) * x + k * x * x * x;
    }

    /** {forward, left} sticks after the curve (on the vector's length) and DRIVE_SCALE. */
    private static double[] shapeDrive(double fwd, double left) {
        double len = Math.min(1.0, Math.hypot(fwd, left));
        if (len < 1e-6) {
            return new double[]{0.0, 0.0};
        }
        double f = curve(len, CURVED_DRIVE ? DRIVE_EXPO : 0.0) * DRIVE_SCALE / len;
        return new double[]{fwd * f, left * f};
    }

    private static double shapeTurn(double turn) {
        return Math.signum(turn) * curve(Math.min(1.0, Math.abs(turn)), CURVED_DRIVE ? TURN_EXPO : 0.0) * TURN_SCALE;
    }

    /** Lifts each robot-axis power that is not zero above its friction floor (DRIVE_MIN_*, TURN_MIN). */
    private static DrivePowers withFloor(DrivePowers p) {
        if (!CURVED_DRIVE) {
            return p;   // linear: no floors, as before
        }
        return new DrivePowers(floor(p.forward(), DRIVE_MIN_FORWARD), floor(p.strafe(), DRIVE_MIN_STRAFE),
                floor(p.turn(), TURN_MIN));
    }

    private static double floor(double v, double min) {
        if (Math.abs(v) < 1e-6) {
            return 0.0;
        }
        return Math.signum(v) * (min + (1.0 - min) * Math.min(1.0, Math.abs(v)));
    }

    private static double deadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0.0 : v;
    }

    private static double normalize(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}
