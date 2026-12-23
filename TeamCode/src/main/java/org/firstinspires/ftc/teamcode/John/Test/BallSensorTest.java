package org.firstinspires.ftc.teamcode.John.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Util.CsvLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The ball pressure sensor (2026-12-22): a force-sensitive resistor on Control Hub ANALOG INPUT port 1, read
 * as a voltage. How does the reading change as balls stack on it? Nothing moves.
 *
 * Configure it first (Driver Station, Configure Robot, the John config, Control Hub, Analog Input Devices,
 * port 1): type "Analog Input", name SENSOR_NAME ("ballSensor").
 *
 * gamepad1, after START:
 *   dpad up / down   the number of balls on the sensor now (the label for A)
 *   A                record SAMPLE_S of readings at that count (mean, spread, min / max)
 *   B                delete the last recorded sample
 *   X                reset the live min / max
 * Suggested run: 0 balls, A; add one ball, dpad up, A; ... up to as many as fit; then take them off one at a
 * time the same way (does it come back the same way: hysteresis?). Drop a ball on it once with nothing
 * recorded: the loop log shows the spike and how long it takes to settle.
 *
 * Resistance: only with DIVIDER_OHMS set (the fixed resistor of the divider, 0 = unknown: voltage only).
 * SENSOR_ON_TOP: the sensor between the supply and the input, the fixed resistor to ground (the voltage
 * rises with pressure); false: the other way round.
 *
 * Logs (/sdcard/FIRST/john_v3_logs): r<run>_john_ball_sensor_<time>.csv every loop (the label, recording or
 * not), r<run>_john_ball_sensor_samples_<time>.csv one row per recorded sample.
 */
@Config("JohnBallSensorTest")
@TeleOp(name = "[John] Ball Sensor Test", group = "JohnTest")
public class BallSensorTest extends LinearOpMode {

    public static String SENSOR_NAME = "ballSensor";
    public static double SAMPLE_S = 2.0;
    /** Smoothing of the live value (0-1: share of the new reading). */
    public static double SMOOTH = 0.2;
    public static double DIVIDER_OHMS = 0.0;
    public static boolean SENSOR_ON_TOP = true;
    public static int MAX_BALLS = 12;

    private static final String LOOP_HEADER = "t_s,volts,smoothed,balls,recording,max_volts";
    private static final String SAMPLE_HEADER = "n,t_s,balls,readings,mean_v,sd_v,min_v,max_v,ohms,step_from_prev_v";

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        AnalogInput sensor = hardwareMap.tryGet(AnalogInput.class, SENSOR_NAME);
        if (sensor == null) {
            while (!isStopRequested()) {
                telemetry.addLine("No analog input named \"" + SENSOR_NAME + "\" in the active config.");
                telemetry.addLine("Configure Robot > John > Control Hub > Analog Input Devices > port 1:");
                telemetry.addLine("type Analog Input, name " + SENSOR_NAME + ". Then restart this OpMode.");
                telemetry.update();
                sleep(200);
            }
            return;
        }
        int run = CsvLog.nextRunNumber();
        CsvLog loopLog = new CsvLog("john_ball_sensor", LOOP_HEADER, run);
        CsvLog sampleLog = new CsvLog("john_ball_sensor_samples", SAMPLE_HEADER, run);
        double maxV = sensor.getMaxVoltage();
        double smoothed = sensor.getVoltage();

        while (opModeInInit()) {
            double v = sensor.getVoltage();
            smoothed += SMOOTH * (v - smoothed);
            telemetry.addLine("Ball sensor: nothing moves. START, then dpad = balls on it, A = record.");
            telemetry.addData("Reading", "%.3f V (smoothed %.3f) of %.2f V max", v, smoothed, maxV);
            telemetry.update();
        }
        gamepad1.resetEdgeDetection();

        ElapsedTime clock = new ElapsedTime();
        int balls = 0;
        double liveMin = Double.POSITIVE_INFINITY, liveMax = Double.NEGATIVE_INFINITY;
        boolean recording = false;
        double recordStart = 0;
        List<Double> current = new ArrayList<>();
        List<double[]> samples = new ArrayList<>();   // {balls, mean, sd, min, max, n}
        String note = "";

        while (opModeIsActive()) {
            double t = clock.seconds();
            double v = sensor.getVoltage();
            smoothed += SMOOTH * (v - smoothed);
            liveMin = Math.min(liveMin, v);
            liveMax = Math.max(liveMax, v);

            if (!recording) {
                if (gamepad1.dpadUpWasPressed()) balls = Math.min(MAX_BALLS, balls + 1);
                if (gamepad1.dpadDownWasPressed()) balls = Math.max(0, balls - 1);
                if (gamepad1.xWasPressed()) {
                    liveMin = Double.POSITIVE_INFINITY;
                    liveMax = Double.NEGATIVE_INFINITY;
                }
                if (gamepad1.bWasPressed() && !samples.isEmpty()) {
                    double[] gone = samples.remove(samples.size() - 1);
                    note = String.format(Locale.US, "deleted the sample at %d balls (still in the log file)", (int) gone[0]);
                }
                if (gamepad1.aWasPressed()) {
                    recording = true;
                    recordStart = t;
                    current.clear();
                    note = "recording " + balls + " balls: hands off";
                }
            }
            if (recording) {
                current.add(v);
                if (t - recordStart >= SAMPLE_S) {
                    recording = false;
                    double[] s = stats(current);
                    double prev = samples.isEmpty() ? Double.NaN : samples.get(samples.size() - 1)[1];
                    samples.add(new double[]{balls, s[0], s[1], s[2], s[3], current.size()});
                    sampleLog.row(samples.size(), t, balls, current.size(), s[0], s[1], s[2], s[3],
                            nanToNull(ohms(s[0], maxV)), nanToNull(s[0] - prev));
                    note = String.format(Locale.US, "%d balls: %.3f V +- %.3f (%d readings)", balls, s[0], s[1], current.size());
                }
            }
            loopLog.row(t, v, smoothed, balls, recording ? 1 : 0, maxV);

            telemetry.addData("Reading", "%.3f V (smoothed %.3f)", v, smoothed);
            double r = ohms(smoothed, maxV);
            if (!Double.isNaN(r)) {
                telemetry.addData("Sensor", "%.0f ohms", r);
            }
            telemetry.addData("Live min / max", "%.3f / %.3f V (X resets)", liveMin, liveMax);
            telemetry.addData("Balls on it", "%d   (dpad up / down)%s", balls, recording ? "   RECORDING" : "");
            if (!note.isEmpty()) {
                telemetry.addLine(note);
            }
            telemetry.addLine("Recorded (balls: mean V, spread, step from the one before):");
            double prev = Double.NaN;
            for (double[] s : samples) {
                telemetry.addLine(String.format(Locale.US, "  %2d: %.3f V  +-%.3f  %s", (int) s[0], s[1], s[2],
                        Double.isNaN(prev) ? "" : String.format(Locale.US, "%+.3f", s[1] - prev)));
                prev = s[1];
            }
            telemetry.update();
        }
        loopLog.close();
        sampleLog.close();
    }

    /** {mean, sd, min, max}. */
    private static double[] stats(List<Double> v) {
        double sum = 0, min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY;
        for (double x : v) {
            sum += x;
            min = Math.min(min, x);
            max = Math.max(max, x);
        }
        double mean = sum / v.size(), ss = 0;
        for (double x : v) {
            ss += (x - mean) * (x - mean);
        }
        return new double[]{mean, Math.sqrt(ss / Math.max(1, v.size() - 1)), min, max};
    }

    /** The sensor's resistance from the divider (NaN without DIVIDER_OHMS or at the rails). */
    private static double ohms(double volts, double maxV) {
        if (DIVIDER_OHMS <= 0 || volts <= 0.001 || volts >= maxV - 0.001) {
            return Double.NaN;
        }
        return SENSOR_ON_TOP ? DIVIDER_OHMS * (maxV - volts) / volts : DIVIDER_OHMS * volts / (maxV - volts);
    }

    private static Double nanToNull(double v) {
        return Double.isNaN(v) ? null : v;
    }
}
