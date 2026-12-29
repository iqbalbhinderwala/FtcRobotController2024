package org.firstinspires.ftc.teamcode.John.Hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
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
 * change). The sensor measures every MEASURE_MS and a read costs about 7 ms of the loop, so update() reads at most
 * every READ_MS. MEASURE_MS: 50 since 2026-12-28 (the SDK's default is 100: balls in view for 0.03-0.16 s could
 * pass between two measurements); each measurement is as long as before, so the alpha levels are the same. The
 * rules that count readings (CONFIRM, END_READINGS) now take about half the time. The logs quoted below are at 100.
 *
 * ON_HOLD_MS: the balls on their way to the launcher pass the sensor too. 2026-12-28 r4158 (TeleOp, 610 s, the
 * earlier rule of 2 values in a row): 71 times on, 50 of them under 1 s (passing balls: 0.16-0.52 s, a few
 * 0.74-0.95 s next to a wall or the FLOWER); a stacked 4th ball stayed 1.3-16 s, until the volley. Those
 * times are after the old 2-value confirm, so a pass was really in view up to about 0.2 s longer. 1.2 s left out
 * every pass but was too slow for the drivers; 0.7 s leaves out the usual passes (up to about 0.7 s in view),
 * and the few long ones next to a wall or the FLOWER can still show green for a moment.
 *
 * BALL COUNT (2026-12-28, r4179 with the raw reading logged): the balls on their way in are in view for as little
 * as 0.03-0.16 s (one reading), which the old 2-readings rule missed (r4158: 3 passes seen before the 4th ball in
 * only 3 of 26 volleys); counted from single readings, 4 of 6 volleys in r4179 showed the 3 passes. So: every
 * reading at or above ON_ALPHA starts a ball in view; it has passed after END_READINGS new readings in a row
 * under OFF_ALPHA (r4179 41.3 s: two balls with two dark readings, 0.2 s, between them; a time window of 0.3 s
 * had merged them) and adds 1 to count() (up to 3). With 3 counted, the next ball in view is the 4th at once
 * (FOURTH_READINGS new readings; passes run up to 0.86 s and a 4th ball stayed as little as 1.07 s before the
 * volley, so no time rule fits both). The hold rule stays as the fallback for a miscount: ON_HOLD_MS with the
 * count unknown, KNOWN_HOLD_MS with it known (a long pass, r4179 14.8 s 0.86 s, is not the 4th).
 *
 * SHOTS (volley(), every loop): while the gate is open each flywheel dip (more than SHOT_DIP_RPM under the
 * target, after being within SHOT_REARM_RPM) takes one ball off the count, so the light counts down. Two balls
 * often leave 0.2 s apart as one dip (r4179 / r4171: 3 dips for most volleys of 4), so when the gate closes a
 * volley open FULL_VOLLEY_S or more (or with as many dips as balls) empties the count; a shorter one (A let go)
 * leaves the start count minus the dips. The ball sensor is ignored while the gate is open. resetCount() at each volley (the gate open); countUnknown() after the intakes ran in
 * reverse (balls may have left). startWith() sets the count at the start: the Auto starts with its preload and hands
 * its count to the TeleOp (AutoSettings.saveBallCount); without an Auto it is unknown until the first volley. passing(): a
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
    /** A ball has passed after this many new readings in a row under OFF_ALPHA. */
    public static int END_READINGS = 2;
    /** The hold fallback with the count known (under 3): longer than the longest pass seen (0.95 s, r4158). */
    public static double KNOWN_HOLD_MS = 1000;
    /** A shot: the flywheel this far under its target while the gate is open ... */
    public static double SHOT_DIP_RPM = 170;
    /** ... after being back within this (the next dip counts only after a recovery). */
    public static double SHOT_REARM_RPM = 90;
    /** The gate open this long: the volley emptied the launcher, whatever the dips say. */
    public static double FULL_VOLLEY_S = 2.0;
    /** With 3 passes counted: this many new readings in view = the 4th ball. */
    public static int FOURTH_READINGS = 1;
    public static double READ_MS = 50;
    /** How often the sensor measures: 25, 50 or 100 ms (the SDK's default). Set at INIT. */
    public static int MEASURE_MS = 50;

    private final NormalizedColorSensor sensor;
    private boolean present;
    private int offCount;
    private long aboveSinceNs = -1;   // first value of the current run at or above ON_ALPHA, -1: none
    private long lastAboveNs = -1;    // the last time a value at or above ON_ALPHA was seen
    private double lastAlpha = Double.NaN;
    private int count = -1;               // balls counted past the sensor since the last volley; -1: unknown
    private boolean inPass;               // a ball in view, not yet END_READINGS dark readings after it
    private int passReadings;             // new readings in view during this pass
    private boolean inVolley;             // the gate is open
    private int volleyStart = -1;         // the count when the gate opened (4: full), -1: unknown
    private int shots;                    // flywheel dips in this volley
    private boolean shotArmed;
    private double openSeconds;
    private long lastReadNs;

    /** null sensor = not configured: never present. */
    public FourthBallSensor(HardwareMap hardwareMap) {
        this(hardwareMap.tryGet(NormalizedColorSensor.class, NAME));
    }

    public FourthBallSensor(NormalizedColorSensor sensor) {
        this.sensor = sensor;
        setMeasureRate();
    }

    /** MEASURE_MS into the sensor; everything else stays as the SDK sets it up. */
    private void setMeasureRate() {
        if (!(sensor instanceof BroadcomColorSensor)) return;   // not a Color Sensor V3 (or none)
        BroadcomColorSensor v3 = (BroadcomColorSensor) sensor;
        BroadcomColorSensor.Parameters p = v3.getParameters();
        p.lightSensorMeasRate = MEASURE_MS <= 25 ? BroadcomColorSensor.LSMeasurementRate.R25ms
                : MEASURE_MS <= 50 ? BroadcomColorSensor.LSMeasurementRate.R50ms
                : BroadcomColorSensor.LSMeasurementRate.R100ms;
        v3.initialize(p);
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
        if (inVolley) {   // balls are leaving: the count comes from the shots
            lastAlpha = alpha;
            return false;
        }
        long now = System.nanoTime();
        if (alpha != lastAlpha) {   // a new measurement (the same value again is the old one re-read)
            lastAlpha = alpha;
            if (alpha >= ON_ALPHA) {
                if (aboveSinceNs < 0) aboveSinceNs = now;
                lastAboveNs = now;
                if (!inPass) {
                    inPass = true;
                    passReadings = 0;
                }
                passReadings++;
            } else {
                aboveSinceNs = -1;
            }
            offCount = alpha < OFF_ALPHA ? offCount + 1 : 0;
        }
        if (inPass && !present && count >= 3 && passReadings >= FOURTH_READINGS) present = true;   // the 4th
        double hold = count >= 0 ? KNOWN_HOLD_MS : ON_HOLD_MS;
        if (!present && aboveSinceNs >= 0 && (now - aboveSinceNs) / 1e6 >= hold) present = true;   // fallback
        if (inPass && offCount >= END_READINGS) {   // the ball has gone: one more past the sensor
            inPass = false;
            if (!present && count >= 0 && count < 3) count++;
        }
        if (present && offCount >= CONFIRM) {
            present = false;
            inPass = false;   // the 4th left: not one more ball in
        }
        return present;
    }

    public boolean present() {
        return present;
    }

    /** Balls counted past the sensor since the last volley (0-3), 4 with the 4th in view; -1: unknown (or no sensor). */
    public int count() {
        return sensor == null ? -1 : present ? 4 : count;
    }

    /**
     * Start from a known count (the Auto's preload, or the count the Auto handed over); -1: unknown. 4 starts
     * as 3: the sensor sees the 4th ball itself, at its first reading.
     */
    public void startWith(int balls) {
        count = balls < 0 ? -1 : Math.min(3, balls);
        present = false;
        inPass = false;
        aboveSinceNs = -1;
    }

    /**
     * Every loop: the gate open or not, the flywheel's RPM under its target, how long the gate has been open.
     * Returns an event when a volley ends (the shots counted and the count left), else null.
     */
    public String volley(boolean gateOpen, double belowRpm, double gateOpenSeconds) {
        return volley(gateOpen, belowRpm, gateOpenSeconds, FULL_VOLLEY_S);
    }

    /** The same with another FULL_VOLLEY_S (the Auto closes the gate sooner than the drivers do). */
    public String volley(boolean gateOpen, double belowRpm, double gateOpenSeconds, double fullVolleyS) {
        if (sensor == null) return null;
        if (gateOpen) {
            if (!inVolley) {
                inVolley = true;
                volleyStart = count();
                shots = 0;
                shotArmed = belowRpm < SHOT_REARM_RPM;
                present = false;
                inPass = false;
                aboveSinceNs = -1;
            }
            openSeconds = gateOpenSeconds;
            if (shotArmed && belowRpm > SHOT_DIP_RPM) {
                shots++;
                shotArmed = false;
            } else if (!shotArmed && belowRpm < SHOT_REARM_RPM) {
                shotArmed = true;
            }
            count = volleyStart >= 0 ? Math.max(0, volleyStart - shots) : -1;
            return null;
        }
        if (!inVolley) return null;
        inVolley = false;
        boolean full = openSeconds >= fullVolleyS || (volleyStart >= 0 && shots >= volleyStart);
        // At most 3: a 4th ball still there is seen by the sensor again at its next reading (r4191 136.9 s: open
        // 0.3 s, no dip, the 4th gone from view)
        count = full ? 0 : volleyStart >= 0 ? Math.max(0, Math.min(3, volleyStart - shots)) : -1;
        offCount = 0;
        return String.format(java.util.Locale.US, "volley: %d shot%s counted in %.1f s, ball count %s -> %s%s", shots,
                shots == 1 ? "" : "s", openSeconds, volleyStart < 0 ? "unknown" : String.valueOf(volleyStart),
                count < 0 ? "unknown" : String.valueOf(count), full ? " (full volley: empty)" : "");
    }

    /** The launcher is empty (a test, or a volley outside volley()). */
    public void resetCount() {
        count = 0;
        inPass = false;
    }

    /** Balls may have left (the intakes ran in reverse): the count is not known until the next volley. */
    public void countUnknown() {
        count = -1;
    }

    /** A ball in view (or within FLASH_MS) that has not been there ON_HOLD_MS: on its way past, or just arriving. */
    public boolean passing() {
        return !present && lastAboveNs >= 0 && (System.nanoTime() - lastAboveNs) / 1e6 <= FLASH_MS;
    }

    public double alpha() {
        return lastAlpha;
    }
}
