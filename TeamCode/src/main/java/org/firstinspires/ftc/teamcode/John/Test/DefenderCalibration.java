package org.firstinspires.ftc.teamcode.John.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Hardware.Defender;
import org.firstinspires.ftc.teamcode.John.Hardware.Indexer;
import org.firstinspires.ftc.teamcode.John.Hardware.Shooter;
import org.firstinspires.ftc.teamcode.John.Hardware.StatusLights;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Finds the defender servo's STOWED and DEPLOYED positions (Defender), tests shooting with the brace
 * at different angles (does it get in the way of the balls?), and checks the status light
 * (StatusLights: the goBILDA RGB Indicator Light on servo port 0). The robot does not drive. Nothing moves until a button is pressed after START.
 *
 * SERVO mode (gamepad1):
 *   dpad up / down     position +/- 0.01        dpad right / left  +/- 0.05
 *   right / left bumper  +/- 0.002 (fine)
 *   A held  SHOOT: flywheel at SHOT_RPM, then a volley of BALLS + 1 indexer steps; let go: stop
 *   B  toggle between STOWED and DEPLOYED
 *   X  save as STOWED   Y  save as DEPLOYED
 *   Start  EXTENDED_PWM on / off (wider travel for servos that need it)
 *   Right trigger held  SWEEP between 0.3 and 0.7 every second (is it wired and alive?)
 * Back switches to LIGHT mode: A / B next / previous named color (check each looks like its name);
 *   dpad up / down raw position +/- 0.01, right / left +/- 0.05 (find a color's position: JohnStatusLights);
 *   X off.
 *
 * Saved values last until the app restarts: copy them into Defender.java (telemetry shows them).
 * Each volley is logged with the brace position to /sdcard/FIRST/john_v3_logs/r<run>_john_defender_shots_<time>.csv.
 */
@Config("JohnDefenderCalibration")
@TeleOp(name = "[John] Defender Calibration", group = "JohnTest")
public class DefenderCalibration extends LinearOpMode {

    public static double SHOT_RPM = 2275;
    public static int BALLS = 4;

    private static final String LOG_HEADER = "volley,t_s,defender_pos,rpm_set,rpm_at_balls,steps_done,event";
    /** Every loop while firing: the indexer, for jam analysis. */
    private static final String LOOP_HEADER = "t_s,volley,fw_rpm,idx_steps,idx_deg,idx_target_deg,idx_state,event";

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Defender defender = new Defender(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        StatusLights lights = new StatusLights(hardwareMap);
        int run = CsvLog.nextRunNumber();
        CsvLog log = new CsvLog("john_defender_shots", LOG_HEADER, run);
        CsvLog loopLog = new CsvLog("john_defender_loop", LOOP_HEADER, run);
        lights.off();

        while (opModeInInit()) {
            telemetry.addLine("Nothing moves until a button after START.");
            telemetry.addLine("Brace folded in by hand first.");
            telemetry.addData("Saved", "stow %s, deploy %s", fmt(Defender.STOWED_POSITION), fmt(Defender.DEPLOYED_POSITION));
            telemetry.addLine("First dpad press: servo to " + (Double.isNaN(Defender.STOWED_POSITION) ? "0.5" : "stowed"));
            telemetry.update();
        }
        gamepad1.resetEdgeDetection();
        ElapsedTime clock = new ElapsedTime();
        ElapsedTime sweep = new ElapsedTime();
        boolean ledMode = false;
        int lightColor = 0;
        double lightPos = 0;
        // Nothing saved yet: dpad steps start from the middle (the first press moves the servo there)
        double target = Double.isNaN(Defender.STOWED_POSITION) ? 0.5 : Defender.STOWED_POSITION;
        String note = "";
        boolean driven = false;
        // Shooting
        boolean aLatched = false;   // after a volley, A must be let go before the next
        boolean ltWasDown = false;
        boolean volleyOn = false;
        int volley = 0;
        int stepsAtStart = 0, lastSteps = 0;
        List<Long> rpmAtBalls = new ArrayList<>();
        List<String> history = new ArrayList<>();

        while (opModeIsActive()) {
            String event = null;
            if (gamepad1.backWasPressed()) {
                ledMode = !ledMode;
            }
            if (ledMode) {
                StatusLights.Color[] colors = StatusLights.Color.values();
                boolean named = false;
                if (gamepad1.aWasPressed()) { lightColor = (lightColor + 1) % colors.length; named = true; }
                if (gamepad1.bWasPressed()) { lightColor = (lightColor + colors.length - 1) % colors.length; named = true; }
                if (gamepad1.xWasPressed()) { lightColor = 0; named = true; }
                if (named) {
                    lights.set(colors[lightColor]);
                    lightPos = StatusLights.position(colors[lightColor]);
                }
                double step = 0;
                if (gamepad1.dpadUpWasPressed()) step = 0.01;
                if (gamepad1.dpadDownWasPressed()) step = -0.01;
                if (gamepad1.dpadRightWasPressed()) step = 0.05;
                if (gamepad1.dpadLeftWasPressed()) step = -0.05;
                if (step != 0) {
                    lightPos = Math.max(0.0, Math.min(1.0, lightPos + step));
                    lights.setPosition(lightPos);
                }
                telemetry.addLine(">>> LIGHT TEST (Back: servo)");
                telemetry.addLine("A / B next / previous color | dpad raw position | X off");
                telemetry.addData("Color", step != 0 || Math.abs(lightPos - StatusLights.position(colors[lightColor])) > 1e-9
                        ? "(raw position)" : colors[lightColor].toString());
                telemetry.addData("Position", "%.3f", lightPos);
                telemetry.addLine("Does it look like its name? If not, find the position and set it in JohnStatusLights");
            } else {
                // ---- Brace position ----
                double step = 0;
                if (gamepad1.dpadUpWasPressed()) step = 0.01;
                if (gamepad1.dpadDownWasPressed()) step = -0.01;
                if (gamepad1.dpadRightWasPressed()) step = 0.05;
                if (gamepad1.dpadLeftWasPressed()) step = -0.05;
                if (gamepad1.rightBumperWasPressed()) step = 0.002;
                if (gamepad1.leftBumperWasPressed()) step = -0.002;
                if (step != 0) {
                    target = Math.max(0.0, Math.min(1.0, target + step));
                    defender.setPosition(target);
                    driven = true;
                }
                if (gamepad1.xWasPressed()) Defender.STOWED_POSITION = target;
                if (gamepad1.yWasPressed()) Defender.DEPLOYED_POSITION = target;
                if (gamepad1.bWasPressed()) {
                    if (!Defender.calibrated()) {
                        note = "B: save STOWED (X) and DEPLOYED (Y) first";
                    } else {
                        boolean toDeployed = Math.abs(target - Defender.DEPLOYED_POSITION)
                                > Math.abs(target - Defender.STOWED_POSITION);
                        if (toDeployed) defender.deploy(); else defender.stow();
                        target = toDeployed ? Defender.DEPLOYED_POSITION : Defender.STOWED_POSITION;
                        driven = true;
                        note = "";
                    }
                }
                if (gamepad1.right_trigger > 0.5) {
                    // Wiring check: a big, slow back-and-forth
                    target = (sweep.seconds() % 2.0) < 1.0 ? 0.3 : 0.7;
                    defender.setPosition(target);
                    driven = true;
                }
                if (gamepad1.startWasPressed()) {
                    Defender.EXTENDED_PWM = !Defender.EXTENDED_PWM;
                    defender.applyPwmRange();
                }
                // Left trigger: servo signal off (gravity takes the brace) / back on at the last position
                boolean lt = gamepad1.left_trigger > 0.5;
                if (lt && !ltWasDown) {
                    if (defender.relaxed()) {
                        defender.setPosition(target);
                        event = String.format(Locale.US, "servo on again at %.3f", target);
                    } else {
                        defender.relax();
                        event = "servo relaxed: no signal, gravity takes the brace";
                    }
                }
                ltWasDown = lt;

                // ---- Shooting: A held ----
                if (!gamepad1.a) {
                    aLatched = false;
                    if (shooter.firing()) {
                        shooter.cancel();
                        event = "volley cancelled: A let go";
                    }
                }
                if (gamepad1.a && !aLatched && !shooter.firing()) {
                    aLatched = true;
                    volleyOn = true;
                    volley++;
                    stepsAtStart = shooter.indexer().stepCount();
                    lastSteps = stepsAtStart;
                    rpmAtBalls.clear();
                    shooter.startVolley(BALLS + 1);
                    event = String.format(Locale.US, "volley %d at %.0f RPM, defender %s", volley, SHOT_RPM,
                            driven ? String.format(Locale.US, "%.3f", target) : "not driven");
                }
                int steps = shooter.indexer().stepCount();
                if (volleyOn && steps != lastSteps) {
                    lastSteps = steps;
                    rpmAtBalls.add(Math.round(shooter.flywheel().rpm()));
                }
                if (volleyOn && !shooter.firing()) {
                    volleyOn = false;
                    // GATE: 1 = the prong opened (the train went), 0 = it never opened
                    int done = Indexer.MODE == Indexer.Mode.GATE ? (shooter.stepsLeft() == 0 ? 1 : 0)
                            : Math.abs(shooter.indexer().stepCount() - stepsAtStart);
                    log.row(volley, clock.seconds(), driven ? target : null, SHOT_RPM, join(rpmAtBalls), done, event);
                    log.flush();
                    history.add(0, String.format(Locale.US, "#%d brace %s: %d steps", volley,
                            driven ? String.format(Locale.US, "%.3f", target) : "-", done));
                    while (history.size() > 4) history.remove(history.size() - 1);
                }

                telemetry.addLine(shooter.firing() ? ">>> FIRING (let go of A: stop)" : ">>> DEFENDER (Back: LEDs)");
                if (!note.isEmpty()) {
                    telemetry.addLine("!!! " + note);
                }
                telemetry.addData("Brace", defender.relaxed() ? "RELAXED (no signal; LT: back on at %.3f)"
                        : driven ? "%.3f" : "not driven yet", target);
                telemetry.addData("Stowed", "%s (X saves)", fmt(Defender.STOWED_POSITION));
                telemetry.addData("Deployed", "%s (Y saves)", fmt(Defender.DEPLOYED_POSITION));
                telemetry.addData("Flywheel", "%.0f / %.0f", shooter.flywheel().rpm(), SHOT_RPM);
                for (String h : history) {
                    telemetry.addLine(h);
                }
                telemetry.addLine("A hold shoot | B stow/deploy");
                telemetry.addLine("dpad +-0.01/0.05 | bumpers +-0.002");
                telemetry.addLine("X/Y save | RT sweep | Start ext PWM | LT relax");
                telemetry.addData("Port", defender.diagnostics());
            }

            // The shooter runs in both modes (a volley finishes even if Back is pressed)
            shooter.setRpmOverride(SHOT_RPM);
            shooter.setDistance(Double.NaN);   // applies the speed; near fire tolerance
            shooter.setSpin(gamepad1.a && !ledMode);
            defender.update();
            String shooterEvent = shooter.update();
            if (shooterEvent != null) {
                event = event == null ? shooterEvent : event + "; " + shooterEvent;
            }
            if (shooter.firing() || event != null) {
                loopLog.row(clock.seconds(), volley, shooter.flywheel().rpm(), shooter.indexer().stepCount(),
                        shooter.indexer().degrees(), shooter.indexer().targetDegrees(), shooter.indexer().state(), event);
            }
            telemetry.update();
        }
        shooter.stop();
        lights.off();
        log.close();
        loopLog.close();
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "not saved" : String.format(Locale.US, "%.3f", v);
    }

    private static String join(List<Long> values) {
        StringBuilder sb = new StringBuilder();
        for (Long v : values) {
            if (sb.length() > 0) sb.append(' ');
            sb.append(v);
        }
        return sb.toString();
    }
}
