package org.firstinspires.ftc.teamcode.John.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.OpticalDistanceSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.John.Hardware.FourthBallSensor;
import org.firstinspires.ftc.teamcode.John.Hardware.StatusLights;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Ball detection sensors, readings only (2026-12-23): REV 2m Distance Sensors and a REV Color Sensor V3
 * looking at the launcher, one kind at a time: this OpMode reads the distance sensor(s) only, BallColorTest
 * ("[John] Ball Color Test", the same code) the color sensor only. The launcher holds 3 balls in a line behind the gate and a 4th stacked on top; the
 * question is which sensor, where, tells "4th ball there" from "not there", and how fast. Nothing moves.
 *
 * Configure them first (Driver Station, Configure Robot, the John config). Wired now (2026-12-23):
 *   Control Hub, I2C bus 2: "REV 2M ToF Distance Sensor", name DIST_A_NAME ("ballDistA")
 *   Control Hub, I2C bus 3: "REV Color Sensor V3", name COLOR_NAME ("ballColor")
 * A second distance sensor (DIST_B_NAME, "ballDistB") is optional; the two have the same I2C address, so it
 * needs a bus of its own (Expansion Hub 2, I2C bus 0). Any sensor missing is skipped (the screen says which).
 *
 * gamepad1, after START:
 *   dpad up / down   the number of balls in the launcher now, 0-4 (4 = the stacked one is there): the label for A
 *   A                record SAMPLE_S of readings at that count (mean, spread, min / max per sensor)
 *   B                delete the last recorded sample
 *   X                reset the live min / max
 * Suggested run, for each mounting spot: 3 balls, A; put the 4th on, dpad up, A; repeat 3 / 4 a few times
 * (taking it off and putting it back: does it sit the same way each time?); then 0, 1, 2 for the background.
 * Also roll balls in by hand with nothing recorded: the loop log shows how a passing ball looks.
 * The screen shows, per sensor, the gap between the 3-ball and 4-ball samples (worst case: the closest pair),
 * in units of their spread: a gap of many spreads = a clean detector.
 *
 * Notes: the 2m sensor's range is unreliable under about 5 cm (it may read too far or max out); the Color
 * Sensor's distance only works within about 10 cm and depends on the ball's color and shine, so the light and
 * the color channels are logged too. Each I2C read takes a few ms: read_ms per sensor is logged.
 *
 * The Color Test also runs the 4th-ball detector (FourthBallSensor, tunable as JohnFourthBall) on the alpha it
 * reads and shows the ball count on the status light (StatusLights, servo port 0), as the TeleOp: off 0, violet
 * 1, orange 2, yellow 3, green the 4th ball; count unknown (at the start: gamepad1 Y sets it to 0 with the
 * launcher empty): a blue flash per ball seen. Taking the 4th off restarts the count at 0; the
 * screen, the loop log (fourth) and Dashboard (g_fourth) show it too. No light configured: screen only.
 *
 * Logs (/sdcard/FIRST/john_v3_logs): r<run>_john_ball_distance_<time>.csv every loop,
 * r<run>_john_ball_distance_samples_<time>.csv one row per recorded sample and sensor channel (the Color Test:
 * john_ball_color, john_ball_color_samples; same columns, the other sensor's empty).
 */
@Config("JohnBallDistanceTest")
@TeleOp(name = "[John] Ball Distance Test", group = "JohnTest")
public class BallDistanceTest extends LinearOpMode {

    public static String DIST_A_NAME = "ballDistA";
    public static String DIST_B_NAME = "ballDistB";
    public static String COLOR_NAME = "ballColor";
    public static double SAMPLE_S = 2.0;
    /** Smoothing of the live values (0-1: share of the new reading). */
    public static double SMOOTH = 0.3;
    /** Color sensor gain (the SDK default is 2; higher reads dim balls better but saturates sooner). */
    public static double COLOR_GAIN = 2.0;
    public static int MAX_BALLS = 4;

    private org.firstinspires.ftc.robotcore.external.Telemetry dash;

    /** The channels recorded per sample, in this order. */
    private static final String[] CH = {"distA_mm", "distB_mm", "color_mm", "light", "red", "green", "blue", "alpha"};

    private static final String LOOP_HEADER = "t_s,balls,recording,distA_mm,distB_mm,color_mm,light,red,green,blue,alpha,"
            + "distA_read_ms,distB_read_ms,color_read_ms,loop_ms,fourth";
    private static final String SAMPLE_HEADER = "n,t_s,balls,channel,readings,mean,sd,min,max";

    /** true: the color sensor only (BallColorTest); false: the distance sensor(s) only. */
    protected boolean colorOnly() {
        return false;
    }

    @Override
    public void runOpMode() {
        boolean colorOnly = colorOnly();
        String what = colorOnly ? "color" : "distance";
        dash = FtcDashboard.getInstance().getTelemetry();
        telemetry = new MultipleTelemetry(telemetry, dash);
        DistanceSensor distA = colorOnly ? null : hardwareMap.tryGet(DistanceSensor.class, DIST_A_NAME);
        DistanceSensor distB = colorOnly ? null : hardwareMap.tryGet(DistanceSensor.class, DIST_B_NAME);
        NormalizedColorSensor color = colorOnly ? hardwareMap.tryGet(NormalizedColorSensor.class, COLOR_NAME) : null;
        DistanceSensor colorDist = color instanceof DistanceSensor ? (DistanceSensor) color : null;
        if (color != null) {
            color.setGain((float) COLOR_GAIN);
        }
        // DIST_B is optional: only named when neither distance sensor is there
        String missing = colorOnly ? (color == null ? " " + COLOR_NAME : "")
                : (distA == null && distB == null ? " " + DIST_A_NAME : "");

        FourthBallSensor fourth = new FourthBallSensor(color);
        StatusLights light = null;
        if (colorOnly) {
            try {
                light = new StatusLights(hardwareMap);
                light.off();
            } catch (Exception e) {
                missing += " " + StatusLights.NAME + " (light)";
            }
        }

        int run = CsvLog.nextRunNumber();
        CsvLog loopLog = new CsvLog("john_ball_" + what, LOOP_HEADER, run);
        CsvLog sampleLog = new CsvLog("john_ball_" + what + "_samples", SAMPLE_HEADER, run);

        double[] smoothed = new double[CH.length];
        java.util.Arrays.fill(smoothed, Double.NaN);
        double[] liveMin = new double[CH.length], liveMax = new double[CH.length];
        resetMinMax(liveMin, liveMax);
        double[] readMs = new double[3];

        while (opModeInInit()) {
            double[] r = read(distA, distB, color, colorDist, readMs);
            smooth(smoothed, r);
            showFourth(fourth, light, r, colorOnly);
            telemetry.addLine("Ball " + (colorOnly ? "Color" : "Distance")
                    + " Test: nothing moves. START, then dpad = balls, A = record.");
            if (!missing.isEmpty()) {
                telemetry.addLine("Not in the config:" + missing + " (Configure Robot, then restart this OpMode)");
            }
            show(r, smoothed, null, null, readMs);
            graph(r, smoothed, readMs, 0);
            telemetry.update();
        }
        gamepad1.resetEdgeDetection();

        ElapsedTime clock = new ElapsedTime();
        double lastT = 0;
        int balls = 3;
        boolean recording = false;
        double recordStart = 0;
        List<double[]> current = new ArrayList<>();
        List<Sample> samples = new ArrayList<>();
        String note = "";

        while (opModeIsActive()) {
            double t = clock.seconds();
            double[] r = read(distA, distB, color, colorDist, readMs);
            smooth(smoothed, r);
            showFourth(fourth, light, r, colorOnly);
            for (int c = 0; c < CH.length; c++) {
                if (!Double.isNaN(r[c])) {
                    liveMin[c] = Math.min(liveMin[c], r[c]);
                    liveMax[c] = Math.max(liveMax[c], r[c]);
                }
            }

            if (!recording) {
                if (gamepad1.dpadUpWasPressed()) balls = Math.min(MAX_BALLS, balls + 1);
                if (gamepad1.dpadDownWasPressed()) balls = Math.max(0, balls - 1);
                if (gamepad1.xWasPressed()) resetMinMax(liveMin, liveMax);
                if (gamepad1.yWasPressed()) fourth.resetCount();   // launcher empty: count from 0
                if (gamepad1.bWasPressed() && !samples.isEmpty()) {
                    Sample gone = samples.remove(samples.size() - 1);
                    note = "deleted the sample at " + gone.balls + " balls (still in the log file)";
                }
                if (gamepad1.aWasPressed()) {
                    recording = true;
                    recordStart = t;
                    current.clear();
                    note = "recording " + balls + " balls: hands off";
                }
            }
            if (recording) {
                current.add(r.clone());
                if (t - recordStart >= SAMPLE_S) {
                    recording = false;
                    Sample s = new Sample(balls, current);
                    samples.add(s);
                    for (int c = 0; c < CH.length; c++) {
                        if (s.n[c] > 0) {
                            sampleLog.row(samples.size(), t, balls, CH[c], s.n[c], s.mean[c], s.sd[c], s.min[c], s.max[c]);
                        }
                    }
                    note = colorOnly
                            ? String.format(Locale.US, "%d balls: %s mm, light %s (%d loops)", balls,
                            fmt(s.mean[2]), fmt(s.mean[3]), current.size())
                            : String.format(Locale.US, "%d balls: A %s, B %s mm (%d loops)", balls,
                            fmt(s.mean[0]), fmt(s.mean[1]), current.size());
                }
            }
            loopLog.row(t, balls, recording ? 1 : 0, n(r[0]), n(r[1]), n(r[2]), n(r[3]), n(r[4]), n(r[5]), n(r[6]), n(r[7]),
                    readMs[0], readMs[1], readMs[2], (t - lastT) * 1000,
                    colorOnly ? (fourth.present() ? 1 : 0) : null);
            lastT = t;
            graph(r, smoothed, readMs, balls);

            telemetry.addData("Balls", "%d   (dpad up / down)%s", balls, recording ? "   RECORDING" : "");
            if (!missing.isEmpty()) {
                telemetry.addLine("Not in the config:" + missing);
            }
            show(r, smoothed, liveMin, liveMax, readMs);
            if (!note.isEmpty()) {
                telemetry.addLine(note);
            }
            telemetry.addLine(colorOnly ? "Recorded (balls: mean +- spread; mm, light, alpha):"
                    : "Recorded (balls: mean +- spread; A / B mm):");
            for (Sample s : samples) {
                telemetry.addLine(colorOnly
                        ? String.format(Locale.US, "  %d: %s  L %s  a %s", s.balls, pm(s, 2), pm(s, 3), pm(s, 7))
                        : String.format(Locale.US, "  %d: A %s  B %s", s.balls, pm(s, 0), pm(s, 1)));
            }
            for (int c : colorOnly ? new int[]{2, 3, 4, 5, 6, 7} : new int[]{0, 1}) {
                String g = gap(samples, c);
                if (g != null) {
                    telemetry.addData("3 vs 4 " + CH[c], g);
                }
            }
            telemetry.update();
        }
        loopLog.close();
        sampleLog.close();
    }

    /**
     * Plain numbers for FTC Dashboard's Graph view (Dashboard only, the Driver Station screen stays as is):
     * open http://192.168.43.1:8080/dash, Graph, and pick the keys (e.g. g_distA_mm with g_balls). Missing
     * sensors send nothing.
     */
    private void graph(double[] r, double[] sm, double[] readMs, int balls) {
        dash.addData("g_balls", balls);
        for (int c = 0; c < CH.length; c++) {
            if (Double.isNaN(r[c])) continue;
            dash.addData("g_" + CH[c], r[c]);
            if (c < 4) dash.addData("g_" + CH[c] + "_smoothed", sm[c]);
        }
        if (!Double.isNaN(r[0])) dash.addData("g_distA_read_ms", readMs[0]);
        if (!Double.isNaN(r[1])) dash.addData("g_distB_read_ms", readMs[1]);
        if (!Double.isNaN(r[2])) dash.addData("g_color_read_ms", readMs[2]);
    }

    /** The 4th-ball detector on this loop's alpha (Color Test only): the light, a screen line, Dashboard. */
    private void showFourth(FourthBallSensor fourth, StatusLights light, double[] r, boolean colorOnly) {
        if (!colorOnly || Double.isNaN(r[7])) return;
        boolean wasPresent = fourth.present();
        boolean present = fourth.accept(r[7]);
        if (wasPresent && !present) {
            fourth.resetCount();   // the 4th taken off: start counting again (the TeleOp resets at each volley)
        }
        if (light != null) {
            int n = fourth.count();
            light.set(n == 4 ? StatusLights.Color.GREEN : n == 3 ? StatusLights.Color.YELLOW
                    : n == 2 ? StatusLights.Color.ORANGE : n == 1 ? StatusLights.Color.VIOLET
                    : fourth.passing() ? StatusLights.Color.BLUE : StatusLights.Color.OFF);
        }
        telemetry.addData("4th ball", "%s, count %s   (alpha %.3f; on >= %.2f for %.1f s, off < %.2f x%d)",
                present ? "YES" : "no", fourth.count() < 0 ? "unknown (Y: 0)" : String.valueOf(fourth.count()), r[7], FourthBallSensor.ON_ALPHA, FourthBallSensor.ON_HOLD_MS / 1000.0,
                FourthBallSensor.OFF_ALPHA, FourthBallSensor.CONFIRM);
        dash.addData("g_fourth", present ? 1 : 0);
    }

    /** One loop's readings, NaN for a missing sensor; times each sensor's reads. */
    private static double[] read(DistanceSensor a, DistanceSensor b, NormalizedColorSensor color,
                                 DistanceSensor colorDist, double[] readMs) {
        double[] r = new double[CH.length];
        java.util.Arrays.fill(r, Double.NaN);
        long t0 = System.nanoTime();
        if (a != null) r[0] = a.getDistance(DistanceUnit.MM);
        long t1 = System.nanoTime();
        if (b != null) r[1] = b.getDistance(DistanceUnit.MM);
        long t2 = System.nanoTime();
        if (color != null) {
            if (colorDist != null) r[2] = colorDist.getDistance(DistanceUnit.MM);
            if (color instanceof OpticalDistanceSensor) r[3] = ((OpticalDistanceSensor) color).getLightDetected();
            NormalizedRGBA c = color.getNormalizedColors();
            r[4] = c.red;
            r[5] = c.green;
            r[6] = c.blue;
            r[7] = c.alpha;
        }
        long t3 = System.nanoTime();
        readMs[0] = (t1 - t0) / 1e6;
        readMs[1] = (t2 - t1) / 1e6;
        readMs[2] = (t3 - t2) / 1e6;
        return r;
    }

    private void show(double[] r, double[] sm, double[] min, double[] max, double[] readMs) {
        String[] label = {"Dist A", "Dist B", "Color dist", "Color light"};
        String[] unit = {" mm", " mm", " mm", ""};
        double[] ms = {readMs[0], readMs[1], readMs[2], Double.NaN};
        for (int c = 0; c < 4; c++) {
            if (Double.isNaN(r[c])) continue;
            String range = min == null || Double.isInfinite(min[c]) ? ""
                    : String.format(Locale.US, "  [%s - %s]", fmt(min[c]), fmt(max[c]));
            String time = Double.isNaN(ms[c]) ? "" : String.format(Locale.US, "  %.1f ms", ms[c]);
            telemetry.addData(label[c], "%s%s (smoothed %s)%s%s", fmt(r[c]), unit[c], fmt(sm[c]), range, time);
        }
        if (!Double.isNaN(r[4])) {
            telemetry.addData("Color rgba", "%.3f %.3f %.3f  %.3f", r[4], r[5], r[6], r[7]);
        }
    }

    /**
     * The separation between the 3-ball and 4-ball samples on one channel: the closest pair of edges (the
     * highest 3-ball max against the lowest 4-ball min, or the other way round when 4 reads higher), in mm or
     * light units and in multiples of the larger spread. null until both counts are recorded.
     */
    private static String gap(List<Sample> samples, int c) {
        double lo3 = Double.POSITIVE_INFINITY, hi3 = Double.NEGATIVE_INFINITY, lo4 = Double.POSITIVE_INFINITY,
                hi4 = Double.NEGATIVE_INFINITY, m3 = 0, m4 = 0, sd = 0;
        int k3 = 0, k4 = 0;
        for (Sample s : samples) {
            if (s.n[c] == 0) continue;
            if (s.balls == 3) {
                lo3 = Math.min(lo3, s.min[c]); hi3 = Math.max(hi3, s.max[c]); m3 += s.mean[c]; k3++;
            } else if (s.balls == 4) {
                lo4 = Math.min(lo4, s.min[c]); hi4 = Math.max(hi4, s.max[c]); m4 += s.mean[c]; k4++;
            } else {
                continue;
            }
            sd = Math.max(sd, s.sd[c]);
        }
        if (k3 == 0 || k4 == 0) return null;
        m3 /= k3;
        m4 /= k4;
        double edgeGap = m4 > m3 ? lo4 - hi3 : lo3 - hi4;   // > 0: no reading of one count reached the other
        return String.format(Locale.US, "means %s / %s, edge gap %s (%s)", fmt(m3), fmt(m4), fmt(edgeGap),
                sd > 0 ? String.format(Locale.US, "%.1f spreads", Math.abs(m4 - m3) / sd) : "no spread");
    }

    private static void smooth(double[] sm, double[] r) {
        for (int c = 0; c < r.length; c++) {
            if (Double.isNaN(r[c])) continue;
            sm[c] = Double.isNaN(sm[c]) ? r[c] : sm[c] + SMOOTH * (r[c] - sm[c]);
        }
    }

    private static void resetMinMax(double[] min, double[] max) {
        java.util.Arrays.fill(min, Double.POSITIVE_INFINITY);
        java.util.Arrays.fill(max, Double.NEGATIVE_INFINITY);
    }

    private static String pm(Sample s, int c) {
        return s.n[c] == 0 ? "-" : fmt(s.mean[c]) + "+-" + fmt(s.sd[c]);
    }

    private static String fmt(double v) {
        if (Double.isNaN(v)) return "-";
        return Math.abs(v) >= 10 ? String.format(Locale.US, "%.0f", v) : String.format(Locale.US, "%.3f", v);
    }

    private static Double n(double v) {
        return Double.isNaN(v) ? null : v;
    }

    /** One recorded sample: per channel count, mean, sd, min, max (NaN readings left out). */
    private static final class Sample {
        final int balls;
        final int[] n = new int[CH.length];
        final double[] mean = new double[CH.length], sd = new double[CH.length],
                min = new double[CH.length], max = new double[CH.length];

        Sample(int balls, List<double[]> rows) {
            this.balls = balls;
            for (int c = 0; c < CH.length; c++) {
                double sum = 0, lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
                int k = 0;
                for (double[] r : rows) {
                    if (Double.isNaN(r[c])) continue;
                    sum += r[c]; lo = Math.min(lo, r[c]); hi = Math.max(hi, r[c]); k++;
                }
                n[c] = k;
                if (k == 0) continue;
                double m = sum / k, ss = 0;
                for (double[] r : rows) {
                    if (!Double.isNaN(r[c])) ss += (r[c] - m) * (r[c] - m);
                }
                mean[c] = m;
                sd[c] = Math.sqrt(ss / Math.max(1, k - 1));
                min[c] = lo;
                max[c] = hi;
            }
        }
    }
}
