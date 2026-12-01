package org.firstinspires.ftc.teamcode.John.Util;

import com.acmerobotics.dashboard.config.Config;

/**
 * Where the loop time goes: the time between lap() calls, one row per loop in its own log
 * (r<run>_john_loop_<name>_<time>.csv: t_s, loop_ms, then one column per part, ms).
 *
 * Why (2026-11-30): with bulk reads the Mechanism Test loops every 8 ms, but Auto takes 15 ms and
 * TeleOp 27 ms on the same hubs. Pedro's drive hold and the flywheel's boost hand-off both run in the
 * loop, so the slowest parts are worth finding before tuning either (v3 plan, Step 5b).
 *
 * Use: start() at the top of the loop, lap("part") after each part, end() at the bottom. PROFILE =
 * false (Dashboard, before INIT) writes nothing.
 */
@Config("JohnLoopProfile")
public class LoopProfiler {

    public static boolean PROFILE = true;

    private final String[] parts;
    private final double[] ms;
    private final CsvLog log;
    private final long startNs = System.nanoTime();
    private long loopStartNs;
    private long lapNs;

    /** The parts in the order the loop runs them (lap() names outside this list go to the last one). */
    public LoopProfiler(String name, String... parts) {
        this.parts = parts;
        this.ms = new double[parts.length];
        log = PROFILE ? new CsvLog("john_loop_" + name, "t_s,loop_ms," + String.join(",", parts)) : null;
    }

    public void start() {
        loopStartNs = System.nanoTime();
        lapNs = loopStartNs;
        java.util.Arrays.fill(ms, 0.0);
    }

    /** The time since the last lap (or start) belongs to this part. */
    public void lap(String part) {
        long now = System.nanoTime();
        int i = parts.length - 1;
        for (int k = 0; k < parts.length; k++) {
            if (parts[k].equals(part)) {
                i = k;
                break;
            }
        }
        ms[i] += (now - lapNs) / 1e6;
        lapNs = now;
    }

    /** End of the loop: one row. */
    public void end() {
        if (log == null) {
            return;
        }
        long now = System.nanoTime();
        Object[] row = new Object[parts.length + 2];
        row[0] = Math.round((now - startNs) / 1e6) / 1000.0;
        row[1] = Math.round((now - loopStartNs) / 1e4) / 100.0;
        for (int k = 0; k < parts.length; k++) {
            row[k + 2] = Math.round(ms[k] * 100.0) / 100.0;
        }
        log.row(row);
    }

    public void close() {
        if (log != null) {
            log.close();
        }
    }
}
