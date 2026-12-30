package org.firstinspires.ftc.teamcode.John.Hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The ball count (FourthBallSensor.count()) on the status light, the same in Auto and TeleOp: off 0,
 * ONE_BALL_COLOR 1, TWO_BALLS_COLOR 2, THREE_BALLS_COLOR 3, FOURTH_BALL_COLOR full (the 4th ball in view).
 * Count unknown: off, with a PASSING_BALL_COLOR flash for each ball the sensor sees. No light configured:
 * nothing happens. Colors since 2026-12-30: violet, blue, orange, green (3 was yellow, too close to green on the light).
 */
@Config("JohnBallLight")
public class BallLight {

    public static StatusLights.Color ONE_BALL_COLOR = StatusLights.Color.VIOLET;
    public static StatusLights.Color TWO_BALLS_COLOR = StatusLights.Color.BLUE;
    public static StatusLights.Color THREE_BALLS_COLOR = StatusLights.Color.ORANGE;
    public static StatusLights.Color FOURTH_BALL_COLOR = StatusLights.Color.GREEN;
    public static StatusLights.Color PASSING_BALL_COLOR = StatusLights.Color.WHITE;

    private StatusLights light;   // null: not configured

    public BallLight(HardwareMap hardwareMap) {
        try {
            light = new StatusLights(hardwareMap);
            light.off();
        } catch (Exception e) {
            light = null;
        }
    }

    public boolean isConfigured() {
        return light != null;
    }

    /** Every loop, after the sensor's update() (the light is only written when the color changes). */
    public void show(FourthBallSensor balls) {
        if (light != null) light.set(color(balls));
    }

    public void off() {
        if (light != null) light.off();
    }

    /** The light's color for the count (also the number on the Dashboard field, Drawing.drawBallCount). */
    public static StatusLights.Color color(FourthBallSensor balls) {
        switch (balls.count()) {
            case 4: return FOURTH_BALL_COLOR;
            case 3: return THREE_BALLS_COLOR;
            case 2: return TWO_BALLS_COLOR;
            case 1: return ONE_BALL_COLOR;
            case 0: return StatusLights.Color.OFF;
            default: return balls.passing() ? PASSING_BALL_COLOR : StatusLights.Color.OFF;
        }
    }
}
