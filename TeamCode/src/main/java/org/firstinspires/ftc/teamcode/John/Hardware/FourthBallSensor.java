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
 * Present after CONFIRM new sensor values in a row at or above ON_ALPHA; gone after CONFIRM in a row under
 * OFF_ALPHA (between the two: no change). The sensor measures every 100 ms and a read costs about 7 ms of the
 * loop, so update() reads at most every READ_MS; CONFIRM 2 = about 200 ms, enough to ignore a hand passing by
 * (those lasted 0.1-0.4 s on 12-23, some longer: a hand held in front still reads as a ball).
 */
@Config("JohnFourthBall")
public class FourthBallSensor {

    public static String NAME = "ballColor";
    public static double ON_ALPHA = 0.36;
    public static double OFF_ALPHA = 0.30;
    public static int CONFIRM = 2;
    public static double READ_MS = 50;

    private final NormalizedColorSensor sensor;
    private boolean present;
    private int onCount, offCount;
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
        if (Double.isNaN(alpha) || alpha == lastAlpha) return present;
        lastAlpha = alpha;
        onCount = alpha >= ON_ALPHA ? onCount + 1 : 0;
        offCount = alpha < OFF_ALPHA ? offCount + 1 : 0;
        if (!present && onCount >= CONFIRM) present = true;
        if (present && offCount >= CONFIRM) present = false;
        return present;
    }

    public boolean present() {
        return present;
    }

    public double alpha() {
        return lastAlpha;
    }
}
