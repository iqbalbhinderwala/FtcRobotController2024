package org.firstinspires.ftc.teamcode.John.Util;

/**
 * End-of-OpMode hub writes that must reach the hub.
 *
 * STOP interrupts the OpMode thread at once (LinearOpMode: executorService.shutdownNow()). Every hub
 * command sent from an interrupted thread is then dropped without an error: the SDK swallows the
 * InterruptedException (reads return a placeholder 0, the "last read is 0" at every STOP).
 *
 * 2026-12-12 (r3701-r3719): so the gate's stop() never reached the hub; it stayed in RUN_TO_POSITION
 * with its last power stored as a target velocity. At the next INIT the SDK switches every motor to
 * RUN_WITHOUT_ENCODER, reads that velocity back as a power and re-sends it open-loop with the motor
 * enabled: the gate drove 35-60 deg open before our code ran. After Restart Robot the hub is reset,
 * so the first OpMode was always fine.
 *
 * run() clears the interrupt flag, sends the writes, and interrupts the thread again.
 */
public final class StopWrites {
    /** True when the last run() found the thread interrupted (the writes would have been lost). */
    private static volatile boolean lastWasInterrupted;

    private StopWrites() {
    }

    public static void run(Runnable writes) {
        boolean interrupted = Thread.interrupted();   // reads AND clears the flag
        lastWasInterrupted = interrupted;
        try {
            writes.run();
        } finally {
            if (interrupted) {
                Thread.currentThread().interrupt();
            }
        }
    }

    public static boolean lastWasInterrupted() {
        return lastWasInterrupted;
    }
}
