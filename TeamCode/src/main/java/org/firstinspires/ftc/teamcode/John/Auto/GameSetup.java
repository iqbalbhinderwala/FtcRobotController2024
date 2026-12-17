package org.firstinspires.ftc.teamcode.John.Auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.John.Dashboard.Drawing;
import org.firstinspires.ftc.teamcode.John.Util.Battery;

import java.util.Locale;

/**
 * Chooses John's autonomous settings before the match: alliance, start tile, start delay and park end
 * (see AutoSettings for the buttons). Every change is saved to the blackboard right away; [John] Auto
 * only reads the settings and refuses to run without them. The robot does not move: no drive hardware
 * is used, and it does not touch the gate ([John] Auto zeroes it at START; see Indexer, GATE ZERO).
 *
 * How to use: INIT, set it with gamepad 1, then START: a locked summary of the saved settings stays up
 * until STOP (or the 30 s autonomous timer). STOP in INIT works too (the settings are already saved).
 * Then select [John] Auto. (2026-12-12: START used to run the same editable screen under the 30 s timer,
 * which confused the drivers.)
 *
 * The settings last until the Robot Controller app restarts; after a restart, run this again.
 *
 * Battery check (2026-12-17): the voltage at rest is shown on top, with a BIG warning when it is under
 * Battery.LOW_V / CHANGE_V (Interleague P2 ran on a weak battery and sagged to 6.4 V). Read only: the
 * hubs' voltage sensors, nothing moves.
 */
@Autonomous(name = "[John] Game Setup", group = "John")
public class GameSetup extends LinearOpMode {

    private static final String HINT = "#9E9E9E";
    private static final String RED = "#E53935";
    private static final String BLUE = "#1E88E5";

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        AutoSettings settings = new AutoSettings(blackboard);

        while (opModeInInit()) {
            settings.update(gamepad1);
            settings.save(blackboard);
            show(settings, Battery.read(hardwareMap));

            TelemetryPacket packet = new TelemetryPacket(Drawing.drawDefaultField());
            Drawing.drawField(packet.fieldOverlay());
            Drawing.drawRobot(packet.fieldOverlay(), settings.startPose());
            dashboard.sendTelemetryPacket(packet);
        }
        // START: the settings are saved (on every change); show them, locked, until STOP (or the 30 s timer)
        while (opModeIsActive()) {
            summary(settings, Battery.read(hardwareMap));
            sleep(100);
        }
    }

    private void summary(AutoSettings s, double volts) {
        boolean red = s.alliance() == AutoSettings.Alliance.RED;
        telemetry.addLine(Battery.html(volts));
        telemetry.addLine("");
        telemetry.addLine("<big><b>SAVED</b></big>" + hint("  buttons are locked"));
        telemetry.addLine("");
        telemetry.addLine("Alliance: <b><font color='" + (red ? RED : BLUE) + "'>" + s.alliance() + "</font></b>");
        telemetry.addLine("Start tile: <b>" + s.tile().name() + "</b>");
        telemetry.addLine(String.format(Locale.US, "Start delay: <b>%.0f s</b>", s.delayS()));
        telemetry.addLine("Park: <b>" + s.parkEndName() + "</b>");
        telemetry.addLine("");
        telemetry.addLine("<b>Next:</b> press STOP, then select [John] Auto. To change: run Game Setup again.");
        telemetry.update();
    }

    private void show(AutoSettings s, double volts) {
        boolean red = s.alliance() == AutoSettings.Alliance.RED;
        telemetry.addLine(Battery.html(volts));
        telemetry.addLine("");
        telemetry.addLine("<big><b>GAME SETUP</b></big>" + hint("  saved on every change"));
        telemetry.addLine("");
        telemetry.addLine(row("Alliance", "<font color='" + (red ? RED : BLUE) + "'>" + s.alliance() + "</font>",
                "B red · X blue"));
        telemetry.addLine(row("Start tile", s.tile().name(), "dpad left / right"));
        telemetry.addLine(row("Start delay", String.format(Locale.US, "%.0f s", s.delayS()), "bumpers - / +"));
        telemetry.addLine(row("Park", s.parkEndName(), "dpad up / down"));
        telemetry.addLine("");
        telemetry.addLine("<b>Place the robot:</b> camera side flush on the audience wall, shooter facing the field, "
                + "gate closed (pointing down).");
        telemetry.addLine("<b>Done:</b> press START to see the summary, then STOP and select [John] Auto.");
        telemetry.update();
    }

    private static String row(String name, String value, String keys) {
        return name + ": <b>" + value + "</b>" + hint("   " + keys);
    }

    private static String hint(String text) {
        return "<font color='" + HINT + "'>" + text + "</font>";
    }
}
