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
    /**
     * Expansion Hub power loss: all four of its encoder counts drop at once from above this (the largest
     * magnitude) to under RESET_BELOW_TICKS. A hub that loses power restarts counting from 0; nothing in
     * normal running moves every encoder back to ~0 in one loop.
     */
    public static int RESET_FROM_TICKS = 500;
    public static int RESET_BELOW_TICKS = 200;

    /**
     * Expansion Hub resets seen since the app started. The hardware classes compare it with the value
     * they last saw and, when it moved, send their settings again (2026-11-30, r3074 / r3076: the old
     * battery sagged to 6.2 V, the hub restarted with its motors in their defaults, and because we only
     * write on a change the prong stayed dead and the flywheel stuck in open-loop for the rest of the run).
     */
    private static int resets;

    private final List<LynxModule> hubs;
    private final boolean bulk;
    private LynxModule expansion;
    private int lastMaxTicks = -1;
    private boolean resetThisLoop;

    public HubReads(HardwareMap hardwareMap) {
        hubs = hardwareMap.getAll(LynxModule.class);
        bulk = BULK;
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(bulk ? LynxModule.BulkCachingMode.MANUAL : LynxModule.BulkCachingMode.OFF);
            if (!hub.isParent()) {
                expansion = hub;   // the Expansion Hub (RS-485): flywheel, indexer, intakes
            }
        }
    }

    /** Expansion Hub resets seen since the app started (see resets). */
    public static int resets() {
        return resets;
    }

    /** An Expansion Hub reset was found at the top of this loop. */
    public boolean resetThisLoop() {
        return resetThisLoop;
    }

    /** Start of a loop: the next read of each hub fetches fresh data. */
    public void clear() {
        resetThisLoop = false;
        if (!bulk) {
            return;
        }
        for (LynxModule hub : hubs) {
            if (hub == expansion) {
                // Read it now rather than at its first encoder read: still one read per loop, and the
                // counts tell whether the hub restarted
                LynxModule.BulkData data = hub.getBulkData();
                if (!data.isFake()) {
                    int max = 0;
                    for (int port = 0; port < 4; port++) {
                        max = Math.max(max, Math.abs(data.getMotorCurrentPosition(port)));
                    }
                    if (lastMaxTicks > RESET_FROM_TICKS && max < RESET_BELOW_TICKS) {
                        resets++;
                        resetThisLoop = true;
                    }
                    lastMaxTicks = max;
                }
            } else {
                hub.clearBulkCache();
            }
        }
    }
}
