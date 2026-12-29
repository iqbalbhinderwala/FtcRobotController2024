package org.firstinspires.ftc.teamcode.John.Test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * The Ball Distance Test with the REV Color Sensor V3 only (Control Hub I2C bus 3, "ballColor"): its distance,
 * light and red / green / blue / alpha, 3 vs 4 balls on each. Everything else, the buttons and the tunables
 * (FTC Dashboard JohnBallDistanceTest), is BallDistanceTest's. Logs: john_ball_color, john_ball_color_samples.
 */
@TeleOp(name = "[John] Ball Color Test", group = "JohnTest")
public class BallColorTest extends BallDistanceTest {

    @Override
    protected boolean colorOnly() {
        return true;
    }
}
