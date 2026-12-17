package org.firstinspires.ftc.teamcode.John.Util;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Locale;

/**
 * Battery check at rest (nothing running: Game Setup, INIT). Interleague 2026-12-13: every dip under
 * 7.5 V came from a flywheel spin-up; P2 started on a weak battery (resting about 12.3 V vs 13.0-13.7 V
 * in the other matches) and spent 1.7 s under 7.5 V, down to 6.4 V. A battery that is low at rest
 * sags deepest under load, so swap it before the match.
 *
 * Thresholds are for the voltage at rest (the hub reads it with no motor running).
 */
@Config("JohnBattery")
public final class Battery {

    /** Under this at rest: CHANGE THE BATTERY (red). */
    public static double CHANGE_V = 12.8;
    /** Under this at rest: low, swap if you can (amber). */
    public static double LOW_V = 13.2;

    private Battery() {
    }

    /** The lowest reading of the hubs' voltage sensors (above 1 V), or NaN if none reads. */
    public static double read(HardwareMap hardwareMap) {
        double v = Double.NaN;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double s = sensor.getVoltage();
            if (s > 1.0 && !(s >= v)) {
                v = s;
            }
        }
        return v;
    }

    public enum Level { OK, LOW, CHANGE, UNKNOWN }

    public static Level level(double volts) {
        if (Double.isNaN(volts)) {
            return Level.UNKNOWN;
        }
        return volts < CHANGE_V ? Level.CHANGE : volts < LOW_V ? Level.LOW : Level.OK;
    }

    /** One line for the log: "battery at rest 13.41 V (OK)". */
    public static String note(double volts) {
        return Double.isNaN(volts) ? "battery at rest: no reading"
                : String.format(Locale.US, "battery at rest %.2f V (%s)", volts, level(volts));
    }

    /** The same warning as plain text (OpModes without the HTML display format). */
    public static String text(double volts) {
        switch (level(volts)) {
            case CHANGE:
                return String.format(Locale.US, "!!!!! CHANGE THE BATTERY: %.1f V at rest (needs %.1f V or more) !!!!!", volts, LOW_V);
            case LOW:
                return String.format(Locale.US, "!!! BATTERY LOW: %.1f V at rest: swap for a fresh one if you can !!!", volts);
            case UNKNOWN:
                return "Battery: no voltage reading";
            default:
                return String.format(Locale.US, "Battery: %.1f V at rest: OK", volts);
        }
    }

    /** Driver Station lines (HTML display format): a BIG warning when low, one quiet line when OK. Text colors
     *  only (no backgrounds), so it reads on the Driver Station's dark screen. */
    public static String html(double volts) {
        switch (level(volts)) {
            case CHANGE:
                return String.format(Locale.US,
                        "<big><big><b><font color='#FF1744'>!!! CHANGE THE BATTERY !!!</font></b></big></big><br>"
                                + "<big><b><font color='#E53935'>%.1f V at rest (needs %.1f V or more)</font></b></big><br>"
                                + "<font color='#E53935'>A low battery sags under 7.5 V when the flywheel spins up (Interleague P2: 6.4 V).</font>",
                        volts, LOW_V);
            case LOW:
                return String.format(Locale.US,
                        "<big><b><font color='#FFB300'>! BATTERY LOW: %.1f V !</font></b></big><br>"
                                + "<font color='#F57C00'>Swap for a fresh one if you can (fresh: %.1f V or more at rest).</font>",
                        volts, LOW_V);
            case UNKNOWN:
                return "<font color='#F57C00'><b>Battery: no voltage reading</b></font>";
            default:
                return String.format(Locale.US, "Battery: <b><font color='#43A047'>%.1f V</font></b> at rest: OK", volts);
        }
    }
}
