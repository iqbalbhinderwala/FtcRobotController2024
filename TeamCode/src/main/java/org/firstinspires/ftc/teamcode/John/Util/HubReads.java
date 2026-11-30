package org.firstinspires.ftc.teamcode.John.Util;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

/**
 * Bulk reads for the John OpModes: with MANUAL bulk caching, every encoder position and velocity on a
 * hub comes from ONE read of that hub per loop instead of one round trip each. Call clear() once at the
 * top of every loop (INIT loops too); without it the values stay frozen at the last read.
 *
 * Why (2026-11-29): Auto looped every ~24 ms and TeleOp ~32 ms (day 2), the Mechanism Test ~39 ms,
 * against ~5-9 ms for Flywheel Calibration / Warm-up Test, which already used bulk reads on the same
 * wiring. The slow loop let the flywheel run ~170 RPM past the boost hand-off per loop, and Pedro's
 * hold control was tuned at 9-12 ms (Hold Test) but ran at 24-32 ms in the matches.
 *
 * Motor current is not part of the bulk data: each getCurrent() is still its own round trip, so the
 * hardware classes read it only when they need it. BULK = false (Dashboard, before INIT) turns this
 * off: each read live, as before.
 */
@Config("JohnHubReads")
public class HubReads {

    public static boolean BULK = true;

    private final List<LynxModule> hubs;
    private final boolean bulk;

    public HubReads(HardwareMap hardwareMap) {
        hubs = hardwareMap.getAll(LynxModule.class);
        bulk = BULK;
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(bulk ? LynxModule.BulkCachingMode.MANUAL : LynxModule.BulkCachingMode.OFF);
        }
    }

    /** Start of a loop: the next read of each hub fetches fresh data. */
    public void clear() {
        if (!bulk) {
            return;
        }
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }
}
