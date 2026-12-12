package org.firstinspires.ftc.teamcode.John.Pedro;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.Locale;

/**
 * Does the Pinpoint remember John's position from one OpMode to the next? (Test, 2026-12-07.)
 *
 * The Pinpoint keeps tracking while it has power, and Pedro's PinpointLocalizer only recalibrates its
 * IMU at INIT (ResetMode.RECALIBRATE_IMU, the default), not the position; then every OpMode overwrites
 * the position with its own start (follower.setPose). Pedro writes poses straight into the Pinpoint,
 * so its raw pose is in FTC field inches / radians, comparable with the last OpMode's.
 *
 * Use: construct BEFORE Constants.create (reads the Pinpoint before Pedro recalibrates the IMU);
 * afterSetup() right after it; initLoop(seconds) every INIT loop (reads once at INIT_READ_S); note()
 * into the log at START; telemetryLine() in INIT. OdometryWatchdog calls remember() with every good
 * pose, so the next OpMode can compare (a static: lost when the Robot Controller app restarts).
 *
 * Questions it answers: does the position survive a stop / restart (and an app restart)? Does the IMU
 * recalibration keep the heading? What does the Pinpoint read after STOP's NOT_READY (0, 0, 0)?
 */
public class PinpointMemory {

    /** When in INIT to read again (after the IMU recalibration has settled). */
    public static double INIT_READ_S = 1.0;

    private static Pose lastGood;
    private static long lastGoodAtMs;

    private final GoBildaPinpointDriver pinpoint;
    private final String before;
    private String after = "";
    private String later;
    private Pose latest;
    private boolean latestReady;
    private String latestDiff = "";

    /** Call before Constants.create(): the Pinpoint as the last OpMode left it. */
    public PinpointMemory(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        before = read("before setup");
    }

    /** Call right after Constants.create() (Pedro recalibrated the IMU and waited 0.5 s). */
    public void afterSetup() {
        after = read("after the IMU recalibration");
    }

    /** Call every INIT loop: one more read INIT_READ_S into INIT. */
    public void initLoop(double initSeconds) {
        if (later == null && initSeconds >= INIT_READ_S) {
            later = read(String.format(Locale.US, "%.1f s into INIT", initSeconds));
        }
    }

    /** For the log at START (no commas: one CSV field). */
    public String note() {
        return "Pinpoint memory: " + before + " | " + after + (later == null ? "" : " | " + later);
    }

    /** For the INIT telemetry. */
    public String telemetryLine() {
        return latest == null ? "Pinpoint: no read"
                : String.format(Locale.US, "Pinpoint remembers x %.1f y %.1f h %.1f deg%s", latest.x(), latest.y(),
                Math.toDegrees(latest.heading()), latestDiff);
    }

    /**
     * True when the Pinpoint is READY and its latest read is within inches / degrees of this pose: it
     * kept tracking since that pose was saved and the robot has not moved (2026-12-12: the TeleOp then
     * starts from the autonomous pose even when the camera check disagrees; r3767 rejected a right
     * autonomous pose and started 46 deg off).
     */
    public boolean unmovedFrom(Pose pose, double inches, double degrees) {
        return pose != null && latest != null && latestReady
                && Math.hypot(latest.x() - pose.x(), latest.y() - pose.y()) <= inches
                && Math.abs(headingDiffDeg(latest, pose)) <= degrees;
    }

    /** The latest read vs this pose, for telemetry and the log. */
    public String distanceTo(Pose pose) {
        return pose == null || latest == null ? "no read"
                : String.format(Locale.US, "%.1f in / %.1f deg%s", Math.hypot(latest.x() - pose.x(), latest.y() - pose.y()),
                headingDiffDeg(latest, pose), latestReady ? "" : " (Pinpoint not READY)");
    }

    /** A good odometry pose (field frame): what the next OpMode compares with. */
    public static void remember(Pose pose) {
        lastGood = pose;
        lastGoodAtMs = System.currentTimeMillis();
    }

    private String read(String when) {
        pinpoint.update();
        Pose p = new Pose(pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                pinpoint.getHeading(AngleUnit.RADIANS));
        latest = p;
        latestReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        latestDiff = lastGood == null ? " (no earlier OpMode this app session)"
                : String.format(Locale.US, " (%.1f in / %.1f deg from the last OpMode's end)",
                Math.hypot(p.x() - lastGood.x(), p.y() - lastGood.y()), headingDiffDeg(p, lastGood));
        String s = String.format(Locale.US, "%s x %.1f y %.1f h %.1f deg %s", when, p.x(), p.y(),
                Math.toDegrees(p.heading()), pinpoint.getDeviceStatus());
        if (lastGood == null) {
            return s + " (no earlier good pose this app session)";
        }
        return s + String.format(Locale.US, "; %.1f in / %.1f deg from the last good pose x %.1f y %.1f h %.1f deg "
                        + "%.0f s earlier", Math.hypot(p.x() - lastGood.x(), p.y() - lastGood.y()),
                headingDiffDeg(p, lastGood), lastGood.x(), lastGood.y(), Math.toDegrees(lastGood.heading()),
                (System.currentTimeMillis() - lastGoodAtMs) / 1000.0);
    }

    private static double headingDiffDeg(Pose a, Pose b) {
        double d = Math.toDegrees(a.heading() - b.heading());
        while (d > 180.0) d -= 360.0;
        while (d <= -180.0) d += 360.0;
        return d;
    }
}
