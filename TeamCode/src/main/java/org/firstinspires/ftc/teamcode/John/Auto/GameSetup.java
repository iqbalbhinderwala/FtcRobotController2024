package org.firstinspires.ftc.teamcode.John.Auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.John.Dashboard.Drawing;
import org.firstinspires.ftc.teamcode.John.Hardware.Indexer;

/**
 * Chooses John's autonomous settings before the match: alliance, start tile and start delay (see
 * AutoSettings for the buttons). Every change is saved to the blackboard right away, so just stop
 * this OpMode when done, then select [John] Auto, which only reads the settings and refuses to run
 * without them. The robot does not move: no drive hardware is used.
 *
 * Listed with the autonomous OpModes, next to [John] Auto. Use it in INIT; START is not needed (the
 * 30 s autonomous timer would just stop it, with the settings already saved).
 *
 * The settings last until the Robot Controller app restarts; after a restart, run this again.
 *
 * It also zeroes the prong (indexer) encoder at INIT: the prong must be vertical down (closed) then.
 * Auto and TeleOp keep this zero for the rest of the app session (the encoder has no absolute position
 * and forgets it at power-off). Y zeroes it again where it stands (turn it down by hand first: it is
 * not held here).
 */
@Autonomous(name = "[John] Game Setup", group = "John")
public class GameSetup extends LinearOpMode {

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        AutoSettings settings = new AutoSettings(blackboard);
        Indexer indexer = new Indexer(hardwareMap);
        indexer.rezero();   // the robot is being set up: the prong is down (closed) now

        while (opModeInInit() || opModeIsActive()) {
            settings.update(gamepad1);
            settings.save(blackboard);
            if (gamepad1.yWasPressed()) {
                indexer.rezero();
            }

            telemetry.addLine("John Game Setup (saved on every change)");
            settings.addTelemetry(telemetry, true);
            telemetry.addLine(String.format(java.util.Locale.US,
                    "Prong: zeroed as closed at INIT, now at %.0f deg. It must be VERTICAL DOWN: if not, turn it down by hand, then Y.",
                    indexer.readDegreesNow()));
            telemetry.addLine("When done: stop this OpMode, then select [John] Auto.");
            telemetry.update();

            TelemetryPacket packet = new TelemetryPacket(Drawing.drawDefaultField());
            Drawing.drawField(packet.fieldOverlay());
            Drawing.drawRobot(packet.fieldOverlay(), settings.startPose());
            dashboard.sendTelemetryPacket(packet);
        }
    }
}
