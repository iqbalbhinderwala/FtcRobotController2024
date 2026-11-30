package org.firstinspires.ftc.teamcode.John.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Hardware.Indexer;
import org.firstinspires.ftc.teamcode.John.Hardware.Intake;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;
import org.firstinspires.ftc.teamcode.John.Util.HubReads;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Intake Recorder (John v3 plan, step 5e; the robot does not drive): records the intakes' encoder
 * speeds and currents every loop while balls are fed in by hand, with the true ball count marked by
 * the operator, so a ball counter can be built and checked offline from the labelled data.
 *
 * How: intakes on (RB), feed balls; after a few went in, set how many with the dpad and press Y. That
 * marks the stretch since the previous mark (Y or X) as "that many balls went in". X marks it as
 * discarded instead (a fumble, a ball that bounced out, a miscount). The prong stays closed, so the
 * balls stack behind it; LB opens / closes it to let them out (no flywheel).
 *
 * gamepad1:
 *   dpad up / down   balls in this stretch, 1..4
 *   Y                mark: that many balls went in since the previous Y / X
 *   X                mark: discard everything since the previous Y / X
 *   RB               intakes in on / off (both)
 *   left / right trigger (hold)  intake A / intake B on its own, as hard as pressed
 *   B (hold)         intakes reverse (spit balls out; the stretch should then be discarded)
 *   LB               prong open / close (let the stacked balls out)
 *   A                stop the intakes
 *
 * Logs:
 *  - r<run>_john_intake_rec_<time>.csv, every loop: time, intakes, power A / B, speed A / B (encoder
 *    ticks per second), current A / B, prong, the stretch's mark (filled in on Y / X), event.
 *  - r<run>_john_intake_marks_<time>.csv, one row per mark: from / to (s), balls or "discard", how
 *    long, which intakes ran.
 */
@Config("JohnIntakeRecorder")
@TeleOp(name = "[John] Intake Recorder", group = "JohnTest")
public class IntakeRecorder extends LinearOpMode {

    /** Read the two currents every this many loops (1 = every loop; each read is a hub round trip). */
    public static int AMPS_EVERY_LOOPS = 1;

    private static final String LOG_HEADER = "t_s,intakes,power_a,power_b,a_tps,b_tps,a_amps,b_amps,prong_deg,stretch,event";
    private static final String MARK_HEADER = "mark,from_s,to_s,balls,seconds,intakes_used,loops";

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        Intake intake = new Intake(hardwareMap);
        Indexer indexer = new Indexer(hardwareMap);
        HubReads hubs = new HubReads(hardwareMap);
        int run = CsvLog.nextRunNumber();
        CsvLog log = new CsvLog("john_intake_rec", LOG_HEADER, run);
        CsvLog marks = new CsvLog("john_intake_marks", MARK_HEADER, run);

        telemetry.addLine("John Intake Recorder: the robot does not drive. Prong closed: balls stack behind it.");
        telemetry.addLine("RB intakes, feed balls, dpad = how many, Y = mark them (X = discard).");
        telemetry.addData("Log", log.error().isEmpty() ? log.fileName() : "ERROR " + log.error());
        telemetry.update();
        waitForStart();
        gamepad1.resetEdgeDetection();
        indexer.close();

        ElapsedTime clock = new ElapsedTime();
        boolean intakesOn = false;
        int balls = 1;
        int mark = 0;
        double fromS = 0.0;
        int loopsInStretch = 0;
        boolean usedA = false, usedB = false;
        int totalBalls = 0, discarded = 0;
        int loops = 0;
        double ampsA = 0, ampsB = 0;
        List<String> history = new ArrayList<>();

        while (opModeIsActive()) {
            hubs.clear();
            String event = null;
            String stretch = null;
            double now = clock.seconds();
            if (gamepad1.dpadUpWasPressed()) balls = Math.min(4, balls + 1);
            if (gamepad1.dpadDownWasPressed()) balls = Math.max(1, balls - 1);
            if (gamepad1.rightBumperWasPressed()) {
                intakesOn = !intakesOn;
                event = intakesOn ? "intakes in" : "intakes off";
            }
            if (gamepad1.aWasPressed()) {
                intakesOn = false;
                event = "intakes stopped";
            }
            if (gamepad1.leftBumperWasPressed()) {
                if (indexer.isOpen()) {
                    indexer.close();
                    event = "prong closed";
                } else {
                    indexer.open();
                    event = "prong open (balls out)";
                }
            }
            boolean y = gamepad1.yWasPressed(), x = gamepad1.xWasPressed();
            if (y || x) {
                mark++;
                String what = y ? String.valueOf(balls) : "discard";
                String used = usedA && usedB ? "A+B" : usedA ? "A" : usedB ? "B" : "none";
                marks.row(mark, fromS, now, what, now - fromS, used, loopsInStretch);
                marks.flush();
                stretch = y ? balls + " balls" : "discard";
                event = String.format(Locale.US, "mark %d: %s (%.1f-%.1f s, intakes %s)", mark, stretch, fromS, now, used);
                if (y) {
                    totalBalls += balls;
                } else {
                    discarded++;
                }
                history.add(0, String.format(Locale.US, "#%d %s, %.1f s, %s", mark, stretch, now - fromS, used));
                while (history.size() > 4) history.remove(history.size() - 1);
                fromS = now;
                loopsInStretch = 0;
                usedA = false;
                usedB = false;
            }

            // Intakes: triggers run one on its own, B held reverses both, else RB's on / off
            double lt = gamepad1.left_trigger, rt = gamepad1.right_trigger;
            String intakes;
            if (gamepad1.b) {
                intake.set(-Intake.POWER);
                intakes = "reverse";
            } else if (lt > 0.05 || rt > 0.05) {
                if (lt >= rt) {
                    intake.only(Intake.Side.A, lt * Intake.POWER);
                    intakes = String.format(Locale.US, "A %.0f%%", lt * 100);
                } else {
                    intake.only(Intake.Side.B, rt * Intake.POWER);
                    intakes = String.format(Locale.US, "B %.0f%%", rt * 100);
                }
            } else if (intakesOn) {
                intake.set(Intake.POWER);
                intakes = "in";
            } else {
                intake.off();
                intakes = "off";
            }
            usedA |= intake.powerA() > 0;
            usedB |= intake.powerB() > 0;
            indexer.update();
            if (indexer.event() != null) {
                event = event == null ? indexer.event() : event + "; " + indexer.event();
            }

            double tpsA = intake.velocityA(), tpsB = intake.velocityB();
            if (loops++ % Math.max(1, AMPS_EVERY_LOOPS) == 0) {
                ampsA = intake.ampsA();
                ampsB = intake.ampsB();
            }
            loopsInStretch++;
            log.row(now, intakes, intake.powerA(), intake.powerB(), tpsA, tpsB, ampsA, ampsB, indexer.degrees(),
                    stretch, event);

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("intakeATps", tpsA);
            packet.put("intakeBTps", tpsB);
            packet.put("intakeAAmps", ampsA);
            packet.put("intakeBAmps", ampsB);
            dashboard.sendTelemetryPacket(packet);
            telemetry.addData("Balls this stretch (dpad)", "%d   -> Y: mark, X: discard", balls);
            telemetry.addData("This stretch", "%.1f s since the last mark", now - fromS);
            telemetry.addData("Intakes", "%s (RB, triggers, B reverse, A stop)", intakes);
            telemetry.addData("Speed A / B", "%.0f / %.0f ticks/s%s", tpsA, tpsB,
                    tpsA == 0 && tpsB == 0 && !intakes.equals("off") ? "  <- 0 while running: encoder cables?" : "");
            telemetry.addData("Current A / B", "%.2f / %.2f A", ampsA, ampsB);
            telemetry.addData("Prong", "%s (LB)", indexer.isOpen() ? "OPEN" : "closed");
            telemetry.addData("Marked", "%d balls in %d marks, %d discarded", totalBalls, mark - discarded, discarded);
            for (String h : history) {
                telemetry.addLine(h);
            }
            telemetry.addData("Log", log.fileName());
            telemetry.update();
        }
        intake.off();
        indexer.close();
        log.close();
        marks.close();
    }
}
