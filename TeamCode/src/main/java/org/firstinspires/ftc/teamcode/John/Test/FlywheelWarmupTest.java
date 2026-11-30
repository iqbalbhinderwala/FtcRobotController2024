package org.firstinspires.ftc.teamcode.John.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Hardware.Flywheel;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Flywheel warm-up test, fully automatic (no balls, the robot does not drive, keep hands clear):
 * press START and wait about a minute (plus HOLD_S); everything is in the log for review. Run it on
 * an external power supply at several voltages to check the voltage compensation (r3012-r3015).
 *
 * 1. COLD F: open-loop at each of LEARN_POWERS (scaled to Flywheel.NOMINAL_VOLTAGE, so a sagging
 *    battery does not change the push), LEARN_SETTLE_S each, the RPM averaged over the last
 *    LEARN_AVERAGE_S; a straight line through (power, RPM) gives the power that holds TARGET_RPM, and
 *    from it F (as FlywheelCalibration). The powers bracket the holding power, so there is little
 *    extrapolation.
 * 2. WARM-UP: open-loop at that cold holding power (voltage-scaled) for HOLD_S. No controller, no
 *    trim: if the flywheel gets easier to turn as it runs, the RPM climbs. An event every
 *    REPORT_EVERY_S gives the average RPM.
 * 3. WARM F: step 1 again, now warm.
 * 4. RESULT: cold F, warm F, the change in %, the RPM climb during the hold, and how long it took to
 *    get 90% of the way (the warm-up time). Shown on the Driver Station and logged as the last event.
 *
 * Logged to /sdcard/FIRST/john_v3_logs/r<run>_john_flywheel_warmup_<time>.csv. A (or STOP) aborts.
 * The Dashboard graph (flywheelRpm, flywheelPower12V, batteryV) is only for watching.
 */
@Config("JohnFlywheelWarmup")
@TeleOp(name = "[John] Flywheel Warm-up Test", group = "JohnTest")
public class FlywheelWarmupTest extends LinearOpMode {

    public static double TARGET_RPM = 2300;
    /**
     * Voltage-scaled powers for the F fit. John v3 (2026-11-29, r3012-r3015 on an external supply at
     * 8.7-13.2 V): 0.5-1.0 covers ~1,800-4,100 RPM. A step the battery cannot give (it would need over
     * full power) is left out of the fit.
     */
    public static String LEARN_POWERS = "0.50,0.60,0.70,0.80,0.90,1.00";
    /**
     * Each step's length; the RPM is averaged over its last LEARN_AVERAGE_S. John v3 (r3012-r3015):
     * a +0.1 step settles within one encoder step (43 RPM) in 0.8-1.5 s, so 4 s leaves ~1.5 s of margin
     * before the averaging window (Vex needed 7 s on its heavier wheel).
     */
    public static double LEARN_SETTLE_S = 4.0;
    public static double LEARN_AVERAGE_S = 1.0;
    /**
     * The first step of each pass is longer by this much: the cold pass starts from rest (settled in
     * 1.8-2.7 s) and the warm pass steps down from the last power to the first (1.6-2.2 s).
     */
    public static double FIRST_STEP_EXTRA_S = 3.0;
    /**
     * Open-loop hold between the cold and the warm pass. 0 for a calibration (the two passes alone, ~60 s;
     * the warm pass still shows the warm-up). 180 to measure the warm-up drift: r1247 (11-28) rose about
     * 30 RPM in the first 35 s, then stayed flat.
     */
    public static double HOLD_S = 0;
    public static double REPORT_EVERY_S = 10;

    private enum Phase { COLD_F, HOLD, WARM_F, DONE }

    private static final String LOG_HEADER = "t_s,phase,power_12v,power,rpm,voltage,amps,event";

    private Flywheel flywheel;
    private CsvLog log;
    private final ElapsedTime clock = new ElapsedTime();

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        flywheel = new Flywheel(hardwareMap);
        log = new CsvLog("john_flywheel_warmup", LOG_HEADER);
        double[] powers = parse(LEARN_POWERS);

        telemetry.addLine("John Flywheel Warm-up Test: no balls, the robot does not drive. Keep hands clear.");
        telemetry.addLine(String.format(Locale.US, "Press START and wait about %.1f min. A aborts.",
                (2 * (powers.length * LEARN_SETTLE_S + FIRST_STEP_EXTRA_S) + HOLD_S) / 60.0));
        telemetry.addData("Log", log.error().isEmpty() ? log.fileName() : "ERROR " + log.error());
        telemetry.update();
        waitForStart();
        clock.reset();
        gamepad1.resetEdgeDetection();

        Phase phase = Phase.COLD_F;
        int step = 0;
        List<double[]> points = new ArrayList<>();   // {power 12 V, rpm}
        List<Double> window = new ArrayList<>();
        boolean fullPower = false;   // this step reached full power during its averaging window
        double coldF = Double.NaN, warmF = Double.NaN, holdPower = Double.NaN;
        List<double[]> holdAverages = new ArrayList<>();   // {t since hold start, avg rpm}
        List<Double> reportWindow = new ArrayList<>();
        String result = "";
        ElapsedTime phaseTimer = new ElapsedTime();
        ElapsedTime reportTimer = new ElapsedTime();
        double power12 = powers[0];
        logEvent(phase, power12, "cold F: open-loop steps " + LEARN_POWERS + " (12 V powers)");

        while (opModeIsActive() && phase != Phase.DONE) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            if (gamepad1.aWasPressed()) {
                logEvent(phase, power12, "aborted");
                break;
            }
            double v = flywheel.voltage();
            double power = v > 1.0 ? Math.min(1.0, power12 * Flywheel.NOMINAL_VOLTAGE / v) : power12;
            flywheel.setManualPower(power);
            flywheel.update();
            double rpm = flywheel.rpm();
            String event = null;

            switch (phase) {
                case COLD_F:
                case WARM_F:
                    double settle = LEARN_SETTLE_S + (step == 0 ? FIRST_STEP_EXTRA_S : 0.0);
                    if (phaseTimer.seconds() >= settle - LEARN_AVERAGE_S) {
                        window.add(rpm);
                        if (power >= 0.999) {
                            fullPower = true;   // the battery could not give the voltage-scaled power
                        }
                    }
                    if (phaseTimer.seconds() >= settle) {
                        double avg = average(window);
                        if (!fullPower) {
                            points.add(new double[]{powers[step], avg});
                        }
                        event = String.format(Locale.US, "%s: power %.2f (12 V) -> %.0f RPM%s",
                                phase == Phase.COLD_F ? "cold" : "warm", powers[step], avg,
                                fullPower ? " (at full power: not used)" : "");
                        fullPower = false;
                        window.clear();
                        step++;
                        phaseTimer.reset();
                        if (step < powers.length) {
                            power12 = powers[step];
                        } else {
                            double[] fit = fit(points);   // {hold power 12 V, F}
                            points.clear();
                            step = 0;
                            if (phase == Phase.COLD_F) {
                                coldF = fit[1];
                                holdPower = fit[0];
                                event += String.format(Locale.US, "; COLD: holding %.0f RPM needs %.3f (12 V) -> F %.2f",
                                        TARGET_RPM, holdPower, coldF);
                                if (Double.isNaN(holdPower) || holdPower <= 0 || holdPower > 1) {
                                    event += "; no usable holding power: stopping";
                                    phase = Phase.DONE;
                                } else {
                                    phase = Phase.HOLD;
                                    power12 = holdPower;
                                    reportTimer.reset();
                                    event += String.format(Locale.US, "; WARM-UP: %.0f s open-loop at %.3f", HOLD_S, holdPower);
                                }
                            } else {
                                warmF = fit[1];
                                event += String.format(Locale.US, "; WARM: holding %.0f RPM needs %.3f (12 V) -> F %.2f",
                                        TARGET_RPM, fit[0], warmF);
                                result = summary(coldF, warmF, holdAverages);
                                event += "; RESULT: " + result;
                                phase = Phase.DONE;
                            }
                        }
                    }
                    break;
                case HOLD:
                    reportWindow.add(rpm);
                    if (reportTimer.seconds() >= REPORT_EVERY_S) {
                        double avg = average(reportWindow);
                        holdAverages.add(new double[]{phaseTimer.seconds(), avg});
                        event = String.format(Locale.US, "warm-up %.0f s: %.0f RPM (%.2f V)", phaseTimer.seconds(), avg, v);
                        reportWindow.clear();
                        reportTimer.reset();
                    }
                    if (phaseTimer.seconds() >= HOLD_S) {
                        phase = Phase.WARM_F;
                        phaseTimer.reset();
                        power12 = powers[0];
                        event = (event == null ? "" : event + "; ") + "warm F: open-loop steps " + LEARN_POWERS;
                    }
                    break;
                default:
                    break;
            }

            log.row(clock.seconds(), phase, power12, power, rpm, v, flywheel.amps(), event);
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("flywheelRpm", rpm);
            packet.put("flywheelPower12V", power12);
            packet.put("batteryV", v);
            dashboard.sendTelemetryPacket(packet);
            telemetry.addData("Phase", phaseText(phase, phaseTimer.seconds(), step, powers.length));
            telemetry.addData("Flywheel", "%.0f RPM at power %.3f (12 V)", rpm, power12);
            telemetry.addData("Battery", "%.2f V", v);
            if (!Double.isNaN(coldF)) telemetry.addData("Cold F", "%.2f", coldF);
            telemetry.addData("Log", log.fileName());
            telemetry.update();
        }

        flywheel.setManualPower(null);
        flywheel.setOn(false);
        flywheel.update();
        log.close();
        while (opModeIsActive()) {
            telemetry.addLine("Done. Send the log for review.");
            telemetry.addData("Result", result.isEmpty() ? "(aborted)" : result);
            telemetry.addData("Log", log.fileName());
            telemetry.update();
            sleep(200);
        }
    }

    private String phaseText(Phase phase, double t, int step, int steps) {
        switch (phase) {
            case COLD_F: return String.format(Locale.US, "1/3 cold F: step %d of %d", step + 1, steps);
            case HOLD: return String.format(Locale.US, "2/3 warm-up: %.0f of %.0f s", t, HOLD_S);
            case WARM_F: return String.format(Locale.US, "3/3 warm F: step %d of %d", step + 1, steps);
            default: return "done";
        }
    }

    /** Cold vs warm F, the RPM climb during the hold, and the time to 90% of it. */
    private static String summary(double coldF, double warmF, List<double[]> avgs) {
        String s = String.format(Locale.US, "F cold %.2f, warm %.2f (%+.1f%%)", coldF, warmF, 100.0 * (warmF - coldF) / coldF);
        if (avgs.size() >= 2) {
            double first = avgs.get(0)[1], last = avgs.get(avgs.size() - 1)[1], climb = last - first;
            double t90 = avgs.get(avgs.size() - 1)[0];
            for (double[] a : avgs) {
                if (Math.abs(climb) > 1 && (a[1] - first) / climb >= 0.9) {
                    t90 = a[0];
                    break;
                }
            }
            s += String.format(Locale.US, "; at the same power the RPM went %.0f -> %.0f (%+.0f) over the warm-up, 90%% of it by %.0f s",
                    first, last, climb, t90);
        }
        return s;
    }

    /** Line through (power, rpm): {power that holds TARGET_RPM, F at 12 V}. */
    private static double[] fit(List<double[]> pts) {
        int n = pts.size();
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double[] p : pts) {
            sx += p[0];
            sy += p[1];
            sxx += p[0] * p[0];
            sxy += p[0] * p[1];
        }
        double den = n * sxx - sx * sx;
        if (n < 2 || Math.abs(den) < 1e-9) {
            return new double[]{Double.NaN, Double.NaN};
        }
        double a = (n * sxy - sx * sy) / den;
        double b = (sy - a * sx) / n;
        double hold = (TARGET_RPM - b) / a;
        double ticksPerS = TARGET_RPM / 60.0 * Flywheel.TICKS_PER_REV * Flywheel.GEARING;
        return new double[]{hold, 32767.0 * hold / ticksPerS};   // already at 12 V: the powers were scaled
    }

    private void logEvent(Phase phase, double power12, String event) {
        log.row(clock.seconds(), phase, power12, null, flywheel.rpm(), flywheel.voltage(), null, event);
    }

    private static double average(List<Double> values) {
        double sum = 0;
        for (double v : values) sum += v;
        return values.isEmpty() ? Double.NaN : sum / values.size();
    }

    private static double[] parse(String csv) {
        String[] parts = csv.split(",");
        double[] out = new double[parts.length];
        for (int i = 0; i < parts.length; i++) out[i] = Double.parseDouble(parts[i].trim());
        return out;
    }
}
