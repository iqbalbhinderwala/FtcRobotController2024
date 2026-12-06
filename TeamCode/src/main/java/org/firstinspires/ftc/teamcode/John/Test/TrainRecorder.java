package org.firstinspires.ftc.teamcode.John.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Hardware.Flywheel;
import org.firstinspires.ftc.teamcode.John.Hardware.Indexer;
import org.firstinspires.ftc.teamcode.John.Hardware.Intake;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;
import org.firstinspires.ftc.teamcode.John.Util.HubReads;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Train Recorder (John v3 plan, steps 6 and 7; the robot does not drive): fires one train of balls
 * through the single-prong gate and records the flywheel as fast as the loop runs (bulk reads,
 * ~5 ms), like Vex's Ball Shooting Recorder. One ball loaded = step 6 (dip and recovery per ball);
 * 2-4 loaded = step 7 (the gap between balls, each ball's speed).
 *
 * A volley (A): the flywheel spins up to TARGET_RPM with the normal control (boost, F, trim); once it
 * has been at speed for STABLE_MS the prong opens (Indexer.open()). Each ball shows as a dip in the
 * speed: a dip starts when the speed falls DIP_START_RPM under the target and ends when it is back
 * within RECOVERED_RPM; a second drop of REDIP_RPM before it is back counts as the next ball (marked
 * "merged": the balls came too close for the flywheel to recover in between). The prong closes once no
 * ball has dipped the speed for QUIET_MS after the last recovery (or after MAX_OPEN_S), and the
 * recording goes on for POST_MS.
 *
 * Logs (run numbers as every John log):
 *  - r<run>_john_train_<time>.csv: one file per volley, every loop: time from the spin-up start,
 *    phase, target, RPM (the hub's velocity) and the encoder ticks (for a speed computed offline over
 *    any window), power, battery, prong angle, event.
 *  - r<run>_john_train_results_<time>.csv: one row per volley: target, balls loaded, battery, time
 *    from open to the first dip, balls found, each dip's depth and recovery, the gaps between balls.
 *
 * gamepad1 (between volleys): A volley (A again during one: stop, close, save); dpad up / down target
 * +/- TARGET_STEP_RPM; dpad right / left balls loaded +/- 1 (for the log); Y flywheel on / off;
 * RB / LB prong open / close by hand (loading); B intakes in on / off; X clears the gap statistics.
 *
 * The Driver Station shows the gaps of the current / last volley (from the gate opening to ball 1, then
 * between balls) and, over the last GAP_STATS_VOLLEYS volleys, each gap's average and range: for
 * comparing changes to the ball path (a drag strip, the intake running) on the spot.
 *
 * Start with the prong vertical down (closed) and the balls behind it.
 */
@Config("JohnTrainRecorder")
@TeleOp(name = "[John] Train Recorder", group = "JohnTest")
public class TrainRecorder extends LinearOpMode {

    public static double TARGET_RPM = 2400;   // 2026-12-05: the new flywheel (two blue wheels) shoots from 2400
    public static double TARGET_STEP_RPM = 100;
    public static int BALLS_LOADED = 3;
    /** At speed (Flywheel.atSpeed) this long before the prong opens. */
    public static double STABLE_MS = 500;
    /** A dip starts this far under the target ... */
    public static double DIP_START_RPM = 150;   // was 80: the new wheels dip ~250 per ball, and 80 caught -86 reading blips (r3498)
    /** ... and ends once back within this (the "at speed" band is +/-100; one encoder step is ~43). */
    public static double RECOVERED_RPM = 50;
    /** Still in a dip, a new drop this deep from where the speed had climbed back to = the next ball. */
    public static double REDIP_RPM = 150;   // was 100 (see DIP_START_RPM)
    /** Close the prong once no new dip came for this long after the last ball recovered. */
    public static double QUIET_MS = 600;
    /** Close anyway after this long open (no ball, or a ball stuck). */
    public static double MAX_OPEN_S = 4.0;
    /** Keep recording this long after closing. */
    public static double POST_MS = 500;
    /** Run the intakes during the volley (pushes the train; off = the balls roll by gravity). */
    public static boolean INTAKE_DURING_VOLLEY = false;
    /** Gap statistics over this many of the last volleys (X clears them). */
    public static int GAP_STATS_VOLLEYS = 10;

    private enum Phase { IDLE, SPIN_UP, OPEN, AFTER }

    private static final String LOG_HEADER = "t_s,phase,target_rpm,rpm,ticks,power,voltage,indexer_deg,event";
    private static final String RESULT_HEADER = "volley,log,target_rpm,balls_loaded,voltage,spin_up_s,"
            + "first_dip_after_open_ms,balls_found,dip_depths_rpm,recoveries_ms,gaps_ms,merged,open_s,closed_by";

    /** One ball's dip: start (ms from the prong opening), lowest speed, back within RECOVERED_RPM. */
    private static class Dip {
        double startMs;
        double minRpm;
        double recoveredMs = Double.NaN;
        boolean merged;   // the next ball came before this one recovered
    }

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        Flywheel flywheel = new Flywheel(hardwareMap);
        Indexer indexer = new Indexer(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        HubReads hubs = new HubReads(hardwareMap);
        CsvLog results = new CsvLog("john_train_results", RESULT_HEADER);

        telemetry.addLine("John Train Recorder: the robot does not drive. Keep hands clear of the flywheel.");
        telemetry.addLine("Prong vertical down (closed), balls behind it. A: volley.");
        telemetry.addData("Results", results.error().isEmpty() ? results.fileName() : "ERROR " + results.error());
        telemetry.update();
        waitForStart();
        gamepad1.resetEdgeDetection();

        Phase phase = Phase.IDLE;
        ElapsedTime clock = new ElapsedTime();
        ElapsedTime volleyTimer = new ElapsedTime();
        ElapsedTime stableTimer = new ElapsedTime();
        ElapsedTime phaseTimer = new ElapsedTime();
        CsvLog log = null;
        int volley = 0;
        boolean intakesOn = false;
        double spinUpS = Double.NaN;
        String closedBy = "";
        List<Dip> dips = new ArrayList<>();
        Dip dip = null;            // the dip under way
        double climbedTo = 0;      // highest speed since the dip's lowest point (for a second drop)
        double lastRecoveredMs = Double.NaN;
        List<String> summary = new ArrayList<>();
        List<double[]> gapHistory = new ArrayList<>();   // per volley: open -> ball 1, then ball-to-ball gaps (ms)

        while (opModeIsActive()) {
            hubs.clear();
            String event = null;
            boolean a = gamepad1.aWasPressed(), y = gamepad1.yWasPressed(), b = gamepad1.bWasPressed();
            boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
            boolean more = gamepad1.dpadRightWasPressed(), fewer = gamepad1.dpadLeftWasPressed();
            boolean openHand = gamepad1.rightBumperWasPressed(), closeHand = gamepad1.leftBumperWasPressed();
            if (gamepad1.xWasPressed()) {
                gapHistory.clear();
            }

            if (phase == Phase.IDLE) {
                if (up) TARGET_RPM += TARGET_STEP_RPM;
                if (down) TARGET_RPM = Math.max(0, TARGET_RPM - TARGET_STEP_RPM);
                if (more) BALLS_LOADED++;
                if (fewer) BALLS_LOADED = Math.max(0, BALLS_LOADED - 1);
                if (y) {
                    flywheel.setOn(!flywheel.isOn());
                    event = flywheel.isOn() ? "flywheel on" : "flywheel off";
                }
                if (openHand) {
                    indexer.open();
                    event = "prong open (by hand)";
                }
                if (closeHand) {
                    indexer.close();
                    event = "prong closed (by hand)";
                }
                if (b) {
                    intakesOn = !intakesOn;
                    event = intakesOn ? "intakes in" : "intakes off";
                }
                if (a) {
                    volley++;
                    log = new CsvLog("john_train", LOG_HEADER);
                    indexer.close();
                    flywheel.setOn(true);
                    dips.clear();
                    dip = null;
                    lastRecoveredMs = Double.NaN;
                    spinUpS = Double.NaN;
                    closedBy = "";
                    volleyTimer.reset();
                    stableTimer.reset();
                    phase = Phase.SPIN_UP;
                    event = String.format(Locale.US, "volley %d: %d balls at %.0f RPM", volley, BALLS_LOADED, TARGET_RPM);
                }
            } else if (a && phase != Phase.AFTER) {
                indexer.close();
                closedBy = "A (stopped)";
                phase = Phase.AFTER;
                phaseTimer.reset();
                event = "stopped: prong closed";
            }

            flywheel.setTargetRpm(TARGET_RPM);
            flywheel.update();
            if (flywheel.event() != null) {
                event = event == null ? flywheel.event() : event + "; " + flywheel.event();
            }
            boolean feed = intakesOn || (INTAKE_DURING_VOLLEY && (phase == Phase.OPEN || phase == Phase.AFTER));
            if (feed) {
                intake.set(Intake.POWER);
            } else {
                intake.off();
            }
            double rpm = flywheel.rpm();
            double target = TARGET_RPM;

            switch (phase) {
                case SPIN_UP:
                    if (!flywheel.atSpeed() || flywheel.boosting()) {
                        stableTimer.reset();
                    } else if (stableTimer.milliseconds() >= STABLE_MS) {
                        spinUpS = volleyTimer.seconds();
                        indexer.open();
                        phase = Phase.OPEN;
                        phaseTimer.reset();
                        event = String.format(Locale.US, "prong open at %.0f RPM (%.2f s after A)", rpm, spinUpS);
                    }
                    if (volleyTimer.seconds() > 10) {
                        closedBy = "never at speed";
                        phase = Phase.AFTER;
                        phaseTimer.reset();
                        event = "not at speed in 10 s: stopped";
                    }
                    break;
                case OPEN:
                case AFTER: {
                    double ms = (phase == Phase.OPEN ? phaseTimer.milliseconds() : Double.NaN);
                    double sinceOpenMs = (volleyTimer.seconds() - (Double.isNaN(spinUpS) ? 0 : spinUpS)) * 1000.0;
                    // Ball dips (also after closing: the last ball may still be going through)
                    if (!Double.isNaN(spinUpS)) {
                        if (dip == null && rpm < target - DIP_START_RPM) {
                            dip = new Dip();
                            dip.startMs = sinceOpenMs;
                            dip.minRpm = rpm;
                            climbedTo = rpm;
                            dips.add(dip);
                            event = String.format(Locale.US, "ball %d: dip starts", dips.size());
                        } else if (dip != null) {
                            if (rpm < dip.minRpm) {
                                dip.minRpm = rpm;   // a new bottom: count any later climb from here
                                climbedTo = rpm;
                            } else {
                                climbedTo = Math.max(climbedTo, rpm);
                            }
                            if (rpm >= target - RECOVERED_RPM) {
                                dip.recoveredMs = sinceOpenMs;
                                lastRecoveredMs = sinceOpenMs;
                                event = String.format(Locale.US, "ball %d: %.0f RPM, back in %.0f ms", dips.size(),
                                        dip.minRpm - target, dip.recoveredMs - dip.startMs);
                                dip = null;
                            } else if (rpm < climbedTo - REDIP_RPM) {
                                dip.merged = true;   // dropping again before it recovered: the next ball
                                Dip next = new Dip();
                                next.startMs = sinceOpenMs;
                                next.minRpm = rpm;
                                climbedTo = rpm;
                                dips.add(next);
                                dip = next;
                                event = String.format(Locale.US, "ball %d: dip starts before ball %d recovered",
                                        dips.size(), dips.size() - 1);
                            }
                        }
                    }
                    if (phase == Phase.OPEN) {
                        boolean quiet = !dips.isEmpty() && dip == null && sinceOpenMs - lastRecoveredMs >= QUIET_MS;
                        if (quiet || ms >= MAX_OPEN_S * 1000.0) {
                            indexer.close();
                            closedBy = quiet ? "quiet" : "max open time";
                            phase = Phase.AFTER;
                            phaseTimer.reset();
                            event = String.format(Locale.US, "prong closed (%s) after %.2f s open", closedBy, ms / 1000.0);
                        }
                    } else if (phaseTimer.milliseconds() >= POST_MS) {
                        String s = summarize(volley, dips, target, closedBy);
                        double openS = Double.isNaN(spinUpS) ? 0.0 : volleyTimer.seconds() - spinUpS - POST_MS / 1000.0;
                        results.row(volley, log == null ? "" : log.fileName(), target, BALLS_LOADED, flywheel.voltage(),
                                spinUpS, dips.isEmpty() ? null : dips.get(0).startMs, dips.size(),
                                join(dips, 0, target), join(dips, 1, target), join(dips, 2, target),
                                countMerged(dips), openS, closedBy);
                        results.flush();
                        summary.add(0, s);
                        while (summary.size() > 3) summary.remove(summary.size() - 1);
                        if (!dips.isEmpty()) {
                            gapHistory.add(gaps(dips));
                            while (gapHistory.size() > Math.max(1, GAP_STATS_VOLLEYS)) gapHistory.remove(0);
                        }
                        event = s;
                        if (log != null) {
                            log.row(volleyTimer.seconds(), phase, target, rpm, flywheel.ticks(), flywheel.power(),
                                    flywheel.voltage(), indexer.degrees(), event);
                            log.close();
                            log = null;
                        }
                        phase = Phase.IDLE;
                    }
                    break;
                }
                default:
                    break;
            }

            indexer.update();
            if (indexer.event() != null) {
                event = event == null ? indexer.event() : event + "; " + indexer.event();
            }
            if (log != null) {
                log.row(volleyTimer.seconds(), phase, target, rpm, flywheel.ticks(), flywheel.power(), flywheel.voltage(),
                        indexer.degrees(), event);
            }

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("flywheelRpm", rpm);
            packet.put("flywheelTargetRpm", flywheel.isOn() ? target : 0.0);
            packet.put("indexerDeg", indexer.degrees());
            dashboard.sendTelemetryPacket(packet);
            telemetry.addData("Phase", "%s%s", phase, phase == Phase.IDLE ? " (A: volley)" : " (A: stop)");
            telemetry.addData("Target / balls loaded", "%.0f RPM (dpad up/down) / %d (dpad right/left)", TARGET_RPM, BALLS_LOADED);
            telemetry.addData("Flywheel", "%s %.0f RPM%s, %.2f V", flywheel.isOn() ? "ON" : "off (Y)", rpm,
                    flywheel.atSpeed() ? " AT SPEED" : "", flywheel.voltage());
            telemetry.addData("Prong", "%s, %.0f deg (RB open / LB close by hand)%s", indexer.isOpen() ? "OPEN" : "closed",
                    indexer.degrees(), indexer.stuck() ? " STUCK: clear the ball" : "");
            telemetry.addData("Intakes", "%s (B)", intakesOn ? "in" : "off");
            telemetry.addData("Balls this volley", "%d", dips.size());
            if (!dips.isEmpty()) {
                telemetry.addData("Gaps (ms)", gapLine(gaps(dips)));
            }
            if (!gapHistory.isEmpty()) {
                telemetry.addData("Last " + gapHistory.size() + " volleys (X: clear)", gapStats(gapHistory));
            }
            for (String s : summary) {
                telemetry.addLine(s);
            }
            telemetry.addData("Results", results.fileName());
            telemetry.update();
        }

        flywheel.stop();
        indexer.close();
        intake.off();
        if (log != null) {
            log.close();
        }
        results.close();
    }

    /** Open -> ball 1, then ball 1 -> 2, 2 -> 3, ... (ms, from the dip starts). */
    private static double[] gaps(List<Dip> dips) {
        double[] g = new double[dips.size()];
        for (int i = 0; i < dips.size(); i++) {
            g[i] = i == 0 ? dips.get(0).startMs : dips.get(i).startMs - dips.get(i - 1).startMs;
        }
        return g;
    }

    private static String gapLine(double[] g) {
        StringBuilder s = new StringBuilder(String.format(Locale.US, "open->1 %.0f", g[0]));
        for (int i = 1; i < g.length; i++) {
            s.append(String.format(Locale.US, " | %d->%d %.0f", i, i + 1, g[i]));
        }
        return s.toString();
    }

    /** Per gap position over the volleys that had it: average (min-max). */
    private static String gapStats(List<double[]> history) {
        int longest = 0;
        for (double[] g : history) longest = Math.max(longest, g.length);
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < longest; i++) {
            double sum = 0, lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
            int n = 0;
            for (double[] g : history) {
                if (g.length > i) {
                    sum += g[i];
                    lo = Math.min(lo, g[i]);
                    hi = Math.max(hi, g[i]);
                    n++;
                }
            }
            if (s.length() > 0) s.append(" | ");
            s.append(i == 0 ? "open->1 " : String.format(Locale.US, "%d->%d ", i, i + 1));
            s.append(String.format(Locale.US, "%.0f (%.0f-%.0f, n%d)", sum / n, lo, hi, n));
        }
        return s.toString();
    }

    private static String summarize(int volley, List<Dip> dips, double target, String closedBy) {
        if (dips.isEmpty()) {
            return String.format(Locale.US, "Volley %d: no ball seen (closed: %s)", volley, closedBy);
        }
        StringBuilder s = new StringBuilder(String.format(Locale.US, "Volley %d: %d balls", volley, dips.size()));
        for (int i = 0; i < dips.size(); i++) {
            Dip d = dips.get(i);
            s.append(String.format(Locale.US, "; #%d %.0f RPM", i + 1, d.minRpm - target));
            s.append(Double.isNaN(d.recoveredMs) ? (d.merged ? " (next came first)" : " (not back)")
                    : String.format(Locale.US, ", back %.0f ms", d.recoveredMs - d.startMs));
            if (i > 0) {
                s.append(String.format(Locale.US, ", %.0f ms after #%d", d.startMs - dips.get(i - 1).startMs, i));
            }
        }
        return s.toString();
    }

    /** 0: depths (RPM under the target), 1: recoveries (ms), 2: gaps between dip starts (ms); ";" separated. */
    private static String join(List<Dip> dips, int what, double target) {
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < dips.size(); i++) {
            Dip d = dips.get(i);
            String v;
            if (what == 0) {
                v = String.format(Locale.US, "%.0f", d.minRpm - target);
            } else if (what == 1) {
                v = Double.isNaN(d.recoveredMs) ? "" : String.format(Locale.US, "%.0f", d.recoveredMs - d.startMs);
            } else {
                if (i == 0) continue;
                v = String.format(Locale.US, "%.0f", d.startMs - dips.get(i - 1).startMs);
            }
            if (s.length() > 0) s.append(';');
            s.append(v);
        }
        return s.toString();
    }

    private static int countMerged(List<Dip> dips) {
        int n = 0;
        for (Dip d : dips) {
            if (d.merged) n++;
        }
        return n;
    }
}
