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
 * PRESS / RELEASE (2026-12-29): the sensor works like a button. Press: the first new value at or above ON_ALPHA.
 * Release: END_READINGS new values in a row under OFF_ALPHA (so a flicker is not two balls; between the two levels: no
 * change). The sensor measures every MEASURE_MS and a read costs about 7 ms of the loop, so update() reads at most
 * every READ_MS. MEASURE_MS: 25 since 2026-12-29, on trial (at 50, r4199, 11 of 34
 * full loads missed a ball that came in almost touching the next; with an 18 ms loop it is read every ~36 ms); 50
 * from 2026-12-28 (the SDK's default is 100: balls in view for 0.03-0.16 s could
 * pass between two measurements); each measurement is as long as before, so the alpha levels are the same. The logs
 * quoted below are at 100.
 *
 * BALL COUNT:
 *  - Press: one more ball, up to 3; with 3 already counted it is the 4th at once (present(), count() 4).
 *  - Held KNOWN_HOLD_MS (ON_HOLD_MS with the count unknown): the 4th too, some balls were missed on the way in.
 *    Passing balls are in view for 0.03-0.95 s (r4158, r4179); a stacked 4th ball stays until the volley.
 *  - Release: back to the count of the press. A real 4th ball cannot leave by reversing the intakes, only a 5th can
 *    (mechanics, team 12-29), so when it goes dark without a volley it was only a passing ball. r4179, r4187, r4191:
 *    20 such 4s, most 0.2-0.5 s long, and the next ball made it 4 again.
 *  - Reversing the intakes changes nothing, for the same reason: what the sensor has seen stays in.
 *
 * SHOTS (volley(), every loop): while the gate is open each flywheel dip (more than SHOT_DIP_RPM under the
 * target, after being within SHOT_REARM_RPM) takes one ball off the count, so the light counts down. Ball 2 comes
 * about 0.17 s after ball 1, before the flywheel is back near the target, so a new fall of SHOT_AGAIN_RPM after a rise
 * of SHOT_RISE_RPM is a shot too (2026-12-30; four TeleOps of 12-28 / 12-29: 4 shots in 54 of 57 volleys of 4, was 8,
 * and no change with 3 balls or fewer). When the gate closes a volley open FULL_VOLLEY_S or more (or with as many dips as balls) empties the count; a shorter one (A let go)
 * leaves the start count minus the dips, 3 at most. The ball sensor is ignored while the gate is open. startWith()
 * sets the count at the start: the Auto starts with its preload and hands its count to the TeleOp
 * (AutoSettings.saveBallCount); without an Auto it is unknown until the first volley. passing(): a ball in view but
 * not (yet) the 4th, held FLASH_MS after it leaves so a short pass is visible on the light.
 */
@Config("JohnFourthBall")
public class FourthBallSensor {

    public static String NAME = "ballColor";
    public static double ON_ALPHA = 0.36;
    public static double OFF_ALPHA = 0.30;
    /** Held this long with the count unknown: the 4th ball. */
    public static double ON_HOLD_MS = 700;
    /** passing() stays true this long after the ball leaves the view (a 0.2 s pass would be hard to see). */
    public static double FLASH_MS = 300;
    /** Release: this many new readings in a row under OFF_ALPHA. */
    public static int END_READINGS = 2;
    /** Held this long with the count known (under 3): the 4th ball. Longer than the longest pass seen (0.95 s, r4158). */
    public static double KNOWN_HOLD_MS = 1000;
    /** A shot: the flywheel this far under its target while the gate is open ... */
    public static double SHOT_DIP_RPM = 170;
    /** ... after being back within this; or, without that, after the two below. */
    public static double SHOT_REARM_RPM = 90;
    /** The next ball before the flywheel has recovered: up by this much from the bottom of the dip ... */
    public static double SHOT_RISE_RPM = 60;
    /** ... then down again by this much (and still more than SHOT_DIP_RPM under the target). */
    public static double SHOT_AGAIN_RPM = 100;
    /**
     * The gate open this long: the volley emptied the launcher, whatever the dips say. 2026-12-29: 2.0 -> 1.7 (4 balls
     * are out in 1.41-1.63 s; in r4191 six volleys of 4, open 1.80-1.98 s, would have left 1 or 2 on the count).
     */
    public static double FULL_VOLLEY_S = 1.7;
    public static double READ_MS = 25;
    /** How often the sensor measures: 25, 50 or 100 ms (the SDK's default). Set at INIT. */
    public static int MEASURE_MS = 25;
    /**
     * One I2C read per reading instead of the SDK's two (it first asks if there is a new measurement; here a repeated
     * value is ignored anyway). 2026-12-30: the two cost about 7 ms, 2.3 ms per loop on average (r4201). Same alpha.
     */
    public static boolean SHORT_READ = true;

    private final NormalizedColorSensor sensor;
    private boolean present;
    private int offCount;             // new readings in a row under OFF_ALPHA
    private long pressedNs;           // when the ball now in view came in
    private long lastAboveNs = -1;    // the last time a value at or above ON_ALPHA was seen
    private double lastAlpha = Double.NaN;
    private int count = -1;               // balls counted past the sensor since the last volley; -1: unknown
    private boolean pressed;              // a ball in view, not yet released
    private boolean inVolley;             // the gate is open
    private int volleyStart = -1;         // the count when the gate opened (4: full), -1: unknown
    private int shots;                    // flywheel dips in this volley
    private boolean shotArmed;            // back near the target: the next dip is a shot
    private double dipBottom;             // the most RPM under the target since the last shot (NaN: no shot yet)
    private double partPeak;              // partly recovered: the least RPM under the target since (NaN: not)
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
            accept(readAlpha());
        }
        return present;
    }

    /** The alpha of getNormalizedColors(); NaN when the read failed. */
    private double readAlpha() {
        if (!SHORT_READ || !(sensor instanceof BroadcomColorSensor)) return sensor.getNormalizedColors().alpha;
        byte[] d = ((BroadcomColorSensor) sensor).read(BroadcomColorSensor.Register.LS_DATA_GREEN, 9);
        return d == null || d.length < 9 ? Double.NaN : alphaOf(word(d, 0), word(d, 3), word(d, 6));
    }

    private static int word(byte[] d, int i) {
        return (d[i] & 0xFF) | (d[i + 1] & 0xFF) << 8;
    }

    /** BroadcomColorSensorImpl.updateColors()'s alpha from the raw counts (SDK 12.0.0). */
    static double alphaOf(int green, int blue, int red) {
        // A failed I2C read comes back as zeros (the SDK then keeps its last value); an empty view is alpha 0.11+
        if (green == 0 && blue == 0 && red == 0) return Double.NaN;
        int b = Math.min(65535, (int) (1.55 * blue)), r = Math.min(65535, (int) (1.07 * red));
        float avg = (float) (r + green + b) / 3;
        return (float) (-(65535f / (Math.pow(avg, 2) + 65535)) + 1);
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
                lastAboveNs = now;
                if (!pressed) {
                    pressed = true;
                    pressedNs = now;
                    if (count >= 3) {
                        present = true;   // 3 are in: this is the 4th
                    } else if (count >= 0) {
                        count++;
                    }
                }
            }
            offCount = alpha < OFF_ALPHA ? offCount + 1 : 0;
        }
        double hold = count >= 0 ? KNOWN_HOLD_MS : ON_HOLD_MS;
        if (pressed && !present && offCount == 0 && (now - pressedNs) / 1e6 >= hold) {
            present = true;   // it stays: the 4th, some were missed
        }
        if (pressed && offCount >= END_READINGS) {
            pressed = false;
            present = false;   // a real 4th cannot leave without a volley: it was only passing
        }
        return present;
    }

    public boolean present() {
        return present;
    }

    /** How long the ball now in view has been there (ms); 0 with none in view. */
    public double heldMs() {
        return pressed ? (System.nanoTime() - pressedNs) / 1e6 : 0;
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
        pressed = false;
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
                dipBottom = Double.NaN;
                partPeak = Double.NaN;
                present = false;
                pressed = false;
            }
            openSeconds = gateOpenSeconds;
            if (isShot(belowRpm)) {
                shots++;
                shotArmed = false;
                dipBottom = belowRpm;
                partPeak = Double.NaN;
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

    /** A ball leaving, from the flywheel's RPM under its target (see SHOTS); keeps the dip's bottom and peak. */
    private boolean isShot(double belowRpm) {
        if (belowRpm < SHOT_REARM_RPM) {
            shotArmed = true;
            return false;
        }
        if (shotArmed) return belowRpm > SHOT_DIP_RPM;
        if (Double.isNaN(dipBottom)) return false;   // the gate opened with the flywheel slow: wait for the target
        if (Double.isNaN(partPeak)) {
            dipBottom = Math.max(dipBottom, belowRpm);
            if (dipBottom - belowRpm >= SHOT_RISE_RPM) partPeak = belowRpm;
            return false;
        }
        partPeak = Math.min(partPeak, belowRpm);
        return belowRpm - partPeak >= SHOT_AGAIN_RPM && belowRpm > SHOT_DIP_RPM;
    }

    /** The launcher is empty (a test, or a volley outside volley()). */
    public void resetCount() {
        count = 0;
        pressed = false;
    }

    /** A ball in view (or within FLASH_MS) that is not the 4th. */
    public boolean passing() {
        return !present && lastAboveNs >= 0 && (System.nanoTime() - lastAboveNs) / 1e6 <= FLASH_MS;
    }

    public double alpha() {
        return lastAlpha;
    }
}
