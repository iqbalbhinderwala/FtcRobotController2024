package org.firstinspires.ftc.teamcode.John.Hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;

/**
 * Is the 4th ball stacked on top of the three in the launcher? (2026-12-28.) A REV Color Sensor V3 ("ballColor",
 * Control Hub I2C bus 3) looks at the spot where the 4th ball sits; its alpha (overall brightness of the
 * reflected light) jumps when a ball is there. Logged 12-23 (r4143, r4148: 19 recordings without the 4th ball,
 * 23 with it): alpha 0.113-0.146 without, 0.575-0.780 with; the 3 balls in line are out of its view.
 *
 * Present once alpha has stayed at or above ON_ALPHA for ON_HOLD_MS (every new value in that time; one under
 * ON_ALPHA starts it over); gone after CONFIRM new values in a row under OFF_ALPHA (between the two: no
 * change). The sensor measures every 100 ms and a read costs about 7 ms of the loop, so update() reads at most
 * every READ_MS.
 *
 * ON_HOLD_MS: the balls on their way to the launcher pass the sensor too. 2026-12-28 r4158 (TeleOp, 610 s, the
 * earlier rule of 2 values in a row): 71 times on, 50 of them under 1 s (passing balls: 0.16-0.52 s, a few
 * 0.74-0.95 s next to a wall or the FLOWER); a stacked 4th ball stayed 1.3-16 s, until the volley. Those
 * times are after the old 2-value confirm, so a pass was really in view up to about 0.2 s longer. 1.2 s left out
 * every pass but was too slow for the drivers; 0.7 s leaves out the usual passes (up to about 0.7 s in view),
 * and the few long ones next to a wall or the FLOWER can still show green for a moment. passing(): a
 * ball in view but not (yet) the 4th, held FLASH_MS after it leaves so a short pass is visible on the light.
 */
@Config("JohnFourthBall")
public class FourthBallSensor {

    public static String NAME = "ballColor";
    public static double ON_ALPHA = 0.36;
    public static double OFF_ALPHA = 0.30;
    public static int CONFIRM = 2;
    public static double ON_HOLD_MS = 700;
    /** passing() stays true this long after the ball leaves the view (a 0.2 s pass would be hard to see). */
    public static double FLASH_MS = 300;
    public static double READ_MS = 50;

    private final NormalizedColorSensor sensor;
    private boolean present;
    private int offCount;
    private long aboveSinceNs = -1;   // first value of the current run at or above ON_ALPHA, -1: none
    private long lastAboveNs = -1;    // the last time a value at or above ON_ALPHA was seen
    private double lastAlpha = Double.NaN;
    private long lastReadNs;

    /** null sensor = not configured: never present. */
    public FourthBallSensor(HardwareMap hardwareMap) {
        this(hardwareMap.tryGet(NormalizedColorSensor.class, NAME));
    }

    public FourthBallSensor(NormalizedColorSensor sensor) {
        this.sensor = sensor;
    }

    public boolean isConfigured() {
        return sensor != null;
    }

    /** Reads the sensor if READ_MS has passed; call every loop. Returns present(). */
    public boolean update() {
        if (sensor == null) return false;
        long now = System.nanoTime();
        if ((now - lastReadNs) / 1e6 >= READ_MS) {
            lastReadNs = now;
            accept(sensor.getNormalizedColors().alpha);
        }
        return present;
    }

    /**
     * One alpha reading from somewhere else (a test that reads the sensor itself). A value equal to the last
     * one is the sensor's old measurement read again and is not counted.
     */
    public boolean accept(double alpha) {
        if (Double.isNaN(alpha)) return present;
        long now = System.nanoTime();
        if (alpha != lastAlpha) {   // a new measurement (the same value again is the old one re-read)
            lastAlpha = alpha;
            if (alpha >= ON_ALPHA) {
                if (aboveSinceNs < 0) aboveSinceNs = now;
                lastAboveNs = now;
            } else {
                aboveSinceNs = -1;
            }
            offCount = alpha < OFF_ALPHA ? offCount + 1 : 0;
        }
        if (!present && aboveSinceNs >= 0 && (now - aboveSinceNs) / 1e6 >= ON_HOLD_MS) present = true;
        if (present && offCount >= CONFIRM) present = false;
        return present;
    }

    public boolean present() {
        return present;
    }

    /** A ball in view (or within FLASH_MS) that has not been there ON_HOLD_MS: on its way past, or just arriving. */
    public boolean passing() {
        return !present && lastAboveNs >= 0 && (System.nanoTime() - lastAboveNs) / 1e6 <= FLASH_MS;
    }

    public double alpha() {
        return lastAlpha;
    }
}
