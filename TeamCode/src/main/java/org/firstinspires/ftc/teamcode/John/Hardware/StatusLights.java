package org.firstinspires.ftc.teamcode.John.Hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * John's status light (2026-12-28): one goBILDA RGB Indicator Light (PWM controlled, 3118-0808-0002) on a
 * Control Hub servo port ("light", port 0, configured as a Servo). The pulse width picks the color, so the
 * light is driven like a servo: each color is a servo position. It replaces the two REV Digital LED Indicators
 * (led0-led3) John had before.
 *
 * The positions are goBILDA's published values for the SDK's default servo range; each one is tunable here
 * (FTC Dashboard, JohnStatusLights) and can be checked with [John] Defender Calibration's light mode (Back),
 * which steps through the colors and the raw position.
 */
@Config("JohnStatusLights")
public class StatusLights {

    public static String NAME = "light";

    public static double OFF_POS = 0.0;
    public static double RED_POS = 0.279;
    public static double ORANGE_POS = 0.333;
    public static double YELLOW_POS = 0.388;
    public static double SAGE_POS = 0.444;
    public static double GREEN_POS = 0.500;
    public static double AZURE_POS = 0.555;
    public static double BLUE_POS = 0.611;
    public static double INDIGO_POS = 0.666;
    public static double VIOLET_POS = 0.722;
    public static double WHITE_POS = 1.0;

    public enum Color { OFF, RED, ORANGE, YELLOW, SAGE, GREEN, AZURE, BLUE, INDIGO, VIOLET, WHITE }

    private final Servo light;
    private double lastPos = Double.NaN;
    private Color color = Color.OFF;

    public StatusLights(HardwareMap hardwareMap) {
        light = hardwareMap.get(Servo.class, NAME);
    }

    public void set(Color c) {
        color = c;
        write(position(c));
    }

    public Color color() {
        return color;
    }

    /** A raw servo position (0-1), for finding the colors. */
    public void setPosition(double pos) {
        write(Math.max(0.0, Math.min(1.0, pos)));
    }

    public double position() {
        return lastPos;
    }

    public void off() {
        set(Color.OFF);
    }

    public static double position(Color c) {
        switch (c) {
            case RED: return RED_POS;
            case ORANGE: return ORANGE_POS;
            case YELLOW: return YELLOW_POS;
            case SAGE: return SAGE_POS;
            case GREEN: return GREEN_POS;
            case AZURE: return AZURE_POS;
            case BLUE: return BLUE_POS;
            case INDIGO: return INDIGO_POS;
            case VIOLET: return VIOLET_POS;
            case WHITE: return WHITE_POS;
            default: return OFF_POS;
        }
    }

    /** Only writes on a change (a servo write is a hub command every loop otherwise). */
    private void write(double pos) {
        if (pos != lastPos) {
            light.setPosition(pos);
            lastPos = pos;
        }
    }
}
