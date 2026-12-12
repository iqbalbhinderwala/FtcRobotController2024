package org.firstinspires.ftc.teamcode.John.Hardware;

import org.firstinspires.ftc.teamcode.John.Util.HubReads;
import org.firstinspires.ftc.teamcode.John.Util.StopWrites;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * John's gate / indexer ("indexer" in John.xml, Expansion Hub port 3): a REV Core Hex motor, 288
 * counts per output revolution. Call update() every loop. Two modes (MODE):
 *  - GATE (John v3, 2026-11-29): a single prong holds the whole train of balls. It starts CLOSED
 *    (vertical down, 0 deg: put it there before INIT, the encoder counts from where it is). open()
 *    turns it to OPEN_DEG and the train rolls through; close() turns it back to CLOSED_DEG. The
 *    OpMode decides when to close. step(+n) = open(), step(-n) = close(), so callers written for
 *    steps (Mechanism Test bumpers, Hardware Check, TeleOp's back-step) still work.
 *  - STEPS (John v1/v2, 4 prongs): each step turns it STEP_DEG (90) to the next absolute position, so
 *    steps never add up errors; one step releases one ball.
 * The jam handling below was built for STEPS; in GATE it works both ways: a jam while closing (a
 * ball still under the prong) backs off to open, waits, and closes again.
 *
 * Jams: a ball that arrives late gets caught by the indexer instead of rolling into place. In r0039
 * (2026-10-23) that stopped it dead at 3-4.7 A (about 0.2 A when turning freely) for 6-11 s while the
 * shoot sequence kept adding steps, up to 5 steps ahead; once the ball was freed by hand it spun
 * through all of them. Now:
 *  - JAM: still more than JAM_MIN_ERROR_DEG short of the target and less than JAM_PROGRESS_DEG of
 *    progress in JAM_MS (after JAM_GRACE_MS from a new target). Forward steps only: a normal step
 *    overshoots by ~20 deg and creeps back slowly, which must not count. On the r0039-r0051 logs
 *    this finds exactly the 4 jams of r0039 (2 cleared by themselves within 0.3 s) and nothing else.
 *  - BACK OFF: turn back BACKOFF_DEG (at most BACKOFF_MS), then wait SETTLE_MS so the ball can roll
 *    into place, then try the step again. After MAX_RETRIES jams in a row on the same step it gives
 *    up (STUCK): the motor is unpowered until the next step() call, so the ball can be freed by hand.
 *  - Steps do not pile up: the target is never more than MAX_AHEAD_STEPS ahead of where the indexer
 *    really is, so after a jam it only goes to the next position.
 *
 * 2026-11-08, from every log since Oct 22 (15 jams, 32 back-offs, 57 logged steps):
 *  - A jammed indexer draws 2.1-4.0 A, a turning one at most 0.67 A in its first 100 ms and 0.37 A
 *    after: JAM_AMPS over JAM_AMPS_MS catches a jam in about 0.2 s at any angle (the progress check
 *    needed 0.4 s and missed a ball stopping it 20-30 deg short). The progress check stays as a
 *    backup (one jam drew only 0.3 A), now from JAM_MIN_ERROR_DEG 12.
 *  - A 45 deg back-off freed 3 of 28 jams and the 3rd try never did: each try stopped at the same
 *    angle. Now the 1st back-off is a full step (BACKOFF_DEG 90), the 2nd deeper (BACKOFF2_DEG) with
 *    a longer wait, then STUCK (MAX_RETRIES 2).
 *  - 51 of 57 steps overshot by about 21 deg and crept back: the step reached its target in 0.33 s
 *    but counted as done only after the creep (next step after 0.80 s). arrived(): done once it is
 *    within ARRIVE_DEG of the target or past it (the shooter moves on; the motor still settles).
 */
@Config("JohnIndexer")
public class Indexer {

    public enum Mode { GATE, STEPS }

    /** GATE: the v3 single prong (open / closed); STEPS: the v2 4-prong indexer (90 deg per ball). */
    public static Mode MODE = Mode.GATE;
    /**
     * GATE: the prong's open angle from closed (vertical down). 2026-11-30 (Mechanism Test r3030):
     * the ball starts to roll past at 50 deg; 70 gives 20 deg of margin so a train clears quickly.
     * Find it with the Mechanism Test (right stick jogs the angle, B makes the current angle OPEN_DEG).
     */
    public static double OPEN_DEG = 70;
    public static double CLOSED_DEG = 0;

    /** Encoder counts per output revolution (REV Core Hex). */
    public static double TICKS_PER_REV = 288;
    /**
     * The hub's RUN_TO_POSITION gain (SDK default 10) and its "close enough" band in encoder counts
     * (SDK default 5 = 6 deg). 2026-11-30 (r3030, r3032, single prong): a 75 deg close took 0.43 s
     * (it slows down long before the target), and held targets wandered +-5-14 deg, the balls pushing
     * the prong inside the band before the hub reacted. A stiffer gain and a 2-count band (2.5 deg)
     * to start; tune live (Dashboard JohnIndexer), NaN / -1 keep the SDK's.
     */
    public static double POSITION_P = 20;
    /**
     * GATE, opening only: full power (no position control) from closed until FAST_OPEN_UNTIL_DEG, then
     * position control finishes to OPEN_DEG and holds. 2026-11-30 (31 opens): position control took 0.31 s
     * to the 50 deg release, ramping the Core Hex that could turn it in well under 0.1 s. The momentum
     * carries it past the release; position control stops it (its overshoot is harmless: more open).
     * Closing stays as it is. FAST_OPEN_MAX_MS: position control takes over anyway (a jammed ball).
     * 2026-12-02 (Mechanism Test, r3091/r3092/r3097): 50 deg in about 86 ms at power 1.0 until 35 deg, peak
     * 70-74 deg (1 of 7 to 98). Until 45 deg overshot to 80-108 about half the time; power 0.8 released
     * 94 ms and 0.6 122 ms without less overshoot than 1.0.
     */
    public static boolean FAST_OPEN = true;
    public static double FAST_OPEN_POWER = 1.0;
    public static double FAST_OPEN_UNTIL_DEG = 35;
    public static double FAST_OPEN_MAX_MS = 250;
    public static int TOLERANCE_TICKS = 2;
    public static double STEP_DEG = 90;
    public static double POWER = 1.0;
    public static boolean REVERSED = true;

    // ---- Jam handling ----
    public static boolean JAM_DETECTION = true;
    public static double JAM_MIN_ERROR_DEG = 12;
    /** Current-based jam: above JAM_AMPS for JAM_AMPS_MS, after JAM_AMPS_GRACE_MS of a step (start-up surge). */
    public static boolean JAM_BY_CURRENT = true;
    public static double JAM_AMPS = 1.5;
    public static double JAM_AMPS_MS = 100;
    public static double JAM_AMPS_GRACE_MS = 100;
    public static double JAM_PROGRESS_DEG = 5;
    public static double JAM_MS = 250;
    public static double JAM_GRACE_MS = 150;
    /** 1st back-off: a full step back (45 deg freed 3 of 28 jams). */
    public static double BACKOFF_DEG = 90;
    /** 2nd and later back-offs: deeper, and a longer wait for the ball to roll into place. */
    public static double BACKOFF2_DEG = 135;
    /**
     * 1.0 (was 0.6): in every logged jam (32 back-offs) the 0.6 back-off ran out its time limit, and
     * the retry made no progress at all: the pinched ball held the indexer both ways.
     */
    public static double BACKOFF_POWER = 1.0;
    public static double BACKOFF_MS = 450;
    public static double SETTLE_MS = 300;
    public static double SETTLE2_MS = 500;
    public static int MAX_RETRIES = 2;
    /** arrived(): within this of the target, or past it. */
    public static double ARRIVE_DEG = 10;
    /** The target may be at most this many steps ahead of the indexer's real position. */
    public static int MAX_AHEAD_STEPS = 1;

    public enum State { RUNNING, BACKING_OFF, SETTLING, STUCK }

    private final DcMotorEx motor;
    private final ElapsedTime timer = new ElapsedTime();
    private int step;
    /** GATE: the angle it is driving to (CLOSED_DEG, OPEN_DEG, or a jogged angle). */
    private double gateDeg = CLOSED_DEG;
    private boolean open;
    /** +1 when the current move goes up in angle, -1 when down (jams are checked in that direction). */
    private int dir = 1;
    private State state = State.RUNNING;
    private double degrees;
    // Progress check
    private int checkedTarget = Integer.MIN_VALUE;
    private double targetSetMs;
    private double checkDeg;
    private double checkMs = -1;
    private double highAmpsSinceMs = -1;
    private double jamDeg;
    // Recovery
    private int retries;
    private int jams;
    private double backoffTargetDeg;
    private double phaseStartMs;
    private String event;
    // What was last sent to the hub, so drive() writes only on a change (each write is a hub round trip)
    private int targetSent = Integer.MIN_VALUE;
    private double powerSent = Double.NaN;
    private boolean runToPosition = true;
    private double lastAmps = Double.NaN;
    private double appliedP = Double.NaN;
    private int appliedTolerance = Integer.MIN_VALUE;
    private int hubResetsSeen = HubReads.resets();
    /** Encoder counts lost in an Expansion Hub power loss (it counts from 0 again where the prong is). */
    private int offsetTicks;
    private int lastRawTicks;
    private boolean fastOpening;
    private double fastStartMs;

    /**
     * GATE ZERO (2026-12-07). The encoder only counts movement (no absolute position, no hard stop),
     * so "closed = 0" is only as good as the gate's position when it was zeroed. Rules:
     *  - Auto zeroes at START, always (preloaded = closed): it calls rezero().
     *  - Any other OpMode: the count of the last OpMode of this app session is kept, whether the gate
     *    moved since or not (the encoder counted it; "MOVED" in the log when more than TOUCHED_DEG),
     *    and the gate closes at START. With NO RECORD (first OpMode since the app started), it is
     *    zeroed at START as closed: the drivers' rule is "the gate is closed at START". That zero
     *    is assumed, so zeroUnsure() says so until it is confirmed (rezero(), e.g. the TeleOp's gate
     *    service).
     *  - An Expansion Hub reset with the gate away from closed also makes it unsure.
     *  - The very last read of an OpMode (during STOP) often comes back 0: a jump to 0 of more than
     *    FAKE_ZERO_TICKS in one loop is not recorded.
     *  - Zeroing never resets the hub's encoder (2026-12-09): rezero() keeps the count and sets an
     *    offset, so the hub count runs on across OpModes and "untouched" compares like with like.
     * Before (2026-12-02 .. 12-06): one zero per app session, at the first INIT, wherever the gate was;
     * an OpMode zeroed with the gate open, then closed by hand, swung it open at the next START.
     */
    public static double TOUCHED_DEG = 10;
    public static int FAKE_ZERO_TICKS = 8;
    /** The last real hub count of any OpMode this app session (MIN_VALUE: none), its offset, and when. */
    private static int sessionLastRaw = Integer.MIN_VALUE;
    private static int sessionOffset;
    private static long sessionLastAtMs;
    /** The last OpMode's stop() ran on an interrupted thread (STOP): its writes needed StopWrites. */
    private static boolean sessionStopInterrupted;
    private String startNote;
    private boolean started;
    private boolean zeroAtStart;
    private boolean unsure;
    private String unsureWhy = "";
    /** Gate service (TeleOp): the motor runs open-loop at manualPower, no position control. */
    private boolean manual;
    private double manualPower;

    public Indexer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "indexer");
        // First thing: no power, braked. The gate swings 40-180 deg open during the OpMode switch at INIT,
        // before any of our code runs (2026-12-04 .. 12-09, ~40% of INITs, old and new gate code alike),
        // and kept turning until START: a stale power from the last OpMode is the suspect
        motor.setPower(0.0);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setDirection(REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        int initRaw = motor.getCurrentPosition();   // before any reset: how far the count moved since the last OpMode
        String decision;
        if (MODE == Mode.STEPS) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // v2: positions count from here
            decision = "STEPS: zeroed here";
        } else if (sessionLastRaw == Integer.MIN_VALUE) {
            zeroAtStart = true;
            unsureWhy = "no record of the gate since the app started";
            decision = "no record (first OpMode since the app started): zero at START as closed";
        } else {
            // The encoder counts every movement of the gate, also unpowered between OpModes: keep the
            // count, and the gate goes back to closed at START. (2026-12-09: the SDK resets every motor
            // to FLOAT at INIT, and the balls the Auto's intake had pressed against the gate swung it
            // 60-86 deg open; zeroing "as closed" there made open the new closed.)
            double moved = (initRaw - sessionLastRaw) / TICKS_PER_REV * 360.0;
            offsetTicks = sessionOffset;
            decision = String.format(Locale.US, "%s (%.1f deg since the last OpMode): count kept, the gate at %.0f deg, "
                            + "closing at START", Math.abs(moved) > TOUCHED_DEG ? "MOVED" : "untouched",
                    moved, (initRaw + offsetTicks) / TICKS_PER_REV * 360.0);
        }
        startNote = String.format(Locale.US, "gate INIT: hub count %d%s; %s", initRaw,
                sessionLastRaw == Integer.MIN_VALUE ? ""
                        : String.format(Locale.US, ", the last OpMode left %d %.1f s earlier (its stop %s)", sessionLastRaw,
                        (System.currentTimeMillis() - sessionLastAtMs) / 1000.0,
                        sessionStopInterrupted ? "ran interrupted, writes sent anyway" : "was not interrupted"),
                decision);
        // To be zeroed at START: hold where it is (the count is not trusted), never toward a stale 0
        motor.setTargetPosition(zeroAtStart ? initRaw : ticks(CLOSED_DEG) - offsetTicks);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        targetSent = ticks(CLOSED_DEG);
    }

    /** GATE: the prong is closed (vertical down) right now: count from here, and stay closed. */
    public void rezero() {
        // In software: the hub count stays, the offset makes it 0 here. NOT STOP_AND_RESET_ENCODER: that
        // reset followed at once by RUN_TO_POSITION to 0 let the hub drive from the OLD count to 0 (2026-12-09,
        // r3633: zeroed at START with the hub at 69, the gate swung 86 deg open the wrong way).
        int raw = motor.getCurrentPosition();
        offsetTicks = -raw;
        manual = false;
        motor.setTargetPosition(raw);   // hold here
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        runToPosition = true;
        targetSent = 0;
        powerSent = Double.NaN;
        lastRawTicks = raw;
        sessionLastRaw = raw;   // the next OpMode compares with this count
        sessionOffset = offsetTicks;
        sessionLastAtMs = System.currentTimeMillis();
        zeroAtStart = false;
        unsure = false;
        unsureWhy = "";
        open = false;
        gateDeg = CLOSED_DEG;
        state = State.RUNNING;
        retries = 0;
    }

    /** The zero was assumed (START by the drivers' rule) or a hub reset may have moved the gate. */
    public boolean zeroUnsure() {
        return unsure;
    }

    public String zeroUnsureWhy() {
        return unsureWhy;
    }

    /** Gate service: run the motor open-loop at {@code power} (brakes at 0); no position control, no jam checks. */
    public void manual(double power) {
        manual = true;
        manualPower = power;
        fastOpening = false;
    }

    /** Leaves manual: position control again, to the target it had (the zero unchanged). */
    public void endManual() {
        manual = false;
        runToPosition = false;
        targetSent = Integer.MIN_VALUE;
        powerSent = Double.NaN;
    }

    public boolean inManual() {
        return manual;
    }

    /**
     * Moves {@code steps} positions (+ forward, - back), but never more than MAX_AHEAD_STEPS past
     * where the indexer really is (or as far behind). After STUCK it starts again from there.
     */
    public void step(int steps) {
        if (MODE == Mode.GATE) {
            if (steps > 0) {
                open();
            } else if (steps < 0) {
                close();
            }
            return;
        }
        double at = degrees / STEP_DEG;
        if (state == State.STUCK) {
            state = State.RUNNING;
            step = (int) Math.round(at);
            retries = 0;
        }
        int max = (int) Math.round(at) + Math.max(1, MAX_AHEAD_STEPS);
        int min = (int) Math.round(at) - Math.max(1, MAX_AHEAD_STEPS);
        step = Math.max(min, Math.min(max, step + steps));
    }

    /** GATE: turn the prong to OPEN_DEG (the train goes). Also clears STUCK. */
    public void open() {
        boolean wasOpen = open;
        open = true;
        setGateAngle(OPEN_DEG);
        if (FAST_OPEN && MODE == Mode.GATE && !wasOpen && state == State.RUNNING && degrees < FAST_OPEN_UNTIL_DEG) {
            fastOpening = true;
            fastStartMs = timer.milliseconds();
        }
    }

    /** GATE: turn the prong back to CLOSED_DEG (blocks the next balls). Also clears STUCK. */
    public void close() {
        open = false;
        fastOpening = false;
        setGateAngle(CLOSED_DEG);
    }

    /** GATE: drive the prong to any angle (tests: finding OPEN_DEG). Also clears STUCK. */
    public void setGateAngle(double deg) {
        if (state == State.STUCK || deg != gateDeg) {
            retries = 0;
        }
        if (state == State.STUCK) {
            state = State.RUNNING;
        }
        gateDeg = deg;
    }

    /** GATE: open() was the last command (it may still be turning). */
    public boolean isOpen() {
        return open;
    }

    /** GATE: the angle it is driving to. */
    public double gateDegrees() {
        return gateDeg;
    }

    /** Reads the position, handles jams and drives toward the target. Call every loop. */
    public void update() {
        event = null;
        String zeroEvent = null;
        if (!started) {
            started = true;
            if (zeroAtStart) {   // moved by hand / no record: the drivers' rule, closed at START
                double read = readDegreesNow();
                String why = unsureWhy;
                rezero();
                unsure = true;
                unsureWhy = why;
                zeroEvent = String.format(Locale.US, "gate zeroed at START as closed (%s; it read %.0f deg): if it "
                        + "is not vertical down, fix it (TeleOp: hold Y)", why, read);
            }
        }
        boolean resetNow = false;
        if (HubReads.resets() != hubResetsSeen) {
            resetNow = true;
            // The Expansion Hub lost power: its encoder counts from 0 again where the prong stands (it
            // does not move without power), and the motor is back in its defaults. Keep the angle and
            // send everything again.
            hubResetsSeen = HubReads.resets();
            offsetTicks += lastRawTicks;
            targetSent = Integer.MIN_VALUE;
            powerSent = Double.NaN;
            runToPosition = false;
            appliedP = Double.NaN;
            appliedTolerance = Integer.MIN_VALUE;
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            event = "indexer: Expansion Hub reset, settings sent again (angle kept)";
            if (Math.abs(degrees - CLOSED_DEG) > TOUCHED_DEG) {   // unpowered away from closed: it may have moved
                unsure = true;
                unsureWhy = String.format(Locale.US, "Expansion Hub reset with the gate at %.0f deg", degrees);
            }
        }
        applyGains();
        lastAmps = Double.NaN;   // only read this loop while a step is under way
        int raw = motor.getCurrentPosition();
        // The read during STOP often comes back 0: not a real position, not recorded for the next OpMode
        boolean fakeZero = raw == 0 && !resetNow && Math.abs(lastRawTicks) > FAKE_ZERO_TICKS;
        lastRawTicks = raw;
        if (!fakeZero) {
            sessionLastRaw = raw;
            sessionOffset = offsetTicks;
            sessionLastAtMs = System.currentTimeMillis();
        }
        if (startNote != null) {
            // The first loop after START: the count at INIT and now (did it move during INIT?)
            event = String.format(Locale.US, "%s; at START: hub count %d", startNote, lastRawTicks);
            startNote = null;
        }
        if (zeroEvent != null) {
            event = event == null ? zeroEvent : event + "; " + zeroEvent;
        }
        degrees = (lastRawTicks + offsetTicks) / TICKS_PER_REV * 360.0;
        if (manual) {   // gate service: open-loop, the driver watches the gate
            if (runToPosition || targetSent != Integer.MIN_VALUE) {
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                runToPosition = false;
                targetSent = Integer.MIN_VALUE;
            }
            if (manualPower != powerSent) {
                motor.setPower(manualPower);
                powerSent = manualPower;
            }
            return;
        }
        double now = timer.milliseconds();
        int target = targetTicks();
        if (target != checkedTarget) {
            checkedTarget = target;
            targetSetMs = now;
            checkMs = -1;
            dir = targetDegrees() >= degrees ? 1 : -1;
        }
        double error = (targetDegrees() - degrees) * dir;   // how far still to go, in the move's direction

        // Fast open: full power until FAST_OPEN_UNTIL_DEG, then the position control below takes over
        if (fastOpening) {
            if (degrees >= FAST_OPEN_UNTIL_DEG || now - fastStartMs >= FAST_OPEN_MAX_MS || state != State.RUNNING
                    || !open) {
                fastOpening = false;
                runToPosition = false;          // drive() sets the target, then RUN_TO_POSITION, then POWER
                targetSent = Integer.MIN_VALUE;
                powerSent = Double.NaN;
                event = String.format(Locale.US, "indexer fast open (power %.2f until %.0f deg): %.0f deg after %.0f ms, position control to %.0f",
                        FAST_OPEN_POWER, FAST_OPEN_UNTIL_DEG,
                        degrees, now - fastStartMs, OPEN_DEG);
            } else {
                if (runToPosition) {
                    motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    runToPosition = false;
                }
                if (powerSent != FAST_OPEN_POWER) {
                    motor.setPower(FAST_OPEN_POWER);
                    powerSent = FAST_OPEN_POWER;
                }
                targetSetMs = now;   // the jam checks start once position control has it
                checkMs = -1;
                highAmpsSinceMs = -1;
                return;
            }
        }

        switch (state) {
            case RUNNING:
                if (Math.abs(error) < JAM_PROGRESS_DEG) {
                    retries = 0;   // got there
                }
                boolean jam = false;
                String how = "";
                // Current: read only while a step is under way (each read costs a hub call)
                if (JAM_DETECTION && JAM_BY_CURRENT && error > ARRIVE_DEG && now - targetSetMs >= JAM_AMPS_GRACE_MS) {
                    double a = amps();
                    if (a < JAM_AMPS) {
                        highAmpsSinceMs = -1;
                    } else if (highAmpsSinceMs < 0) {
                        highAmpsSinceMs = now;
                    } else if (now - highAmpsSinceMs >= JAM_AMPS_MS) {
                        jam = true;
                        how = String.format(Locale.US, "%.1f A", a);
                    }
                } else {
                    highAmpsSinceMs = -1;
                }
                // Backup: no progress
                if (JAM_DETECTION && error > JAM_MIN_ERROR_DEG && now - targetSetMs >= JAM_GRACE_MS) {
                    if (checkMs < 0 || (degrees - checkDeg) * dir >= JAM_PROGRESS_DEG) {
                        checkDeg = degrees;
                        checkMs = now;
                    } else if (now - checkMs >= JAM_MS) {
                        jam = true;
                        if (how.isEmpty()) how = "no progress";
                    }
                } else {
                    checkMs = -1;
                }
                if (jam) {
                    jams++;
                    retries++;
                    checkMs = -1;
                    highAmpsSinceMs = -1;
                    if (retries > MAX_RETRIES) {
                        state = State.STUCK;
                        event = String.format(Locale.US, "indexer STUCK at %.0f deg (target %.0f) after %d tries: "
                                + "clear the ball", degrees, targetDegrees(), MAX_RETRIES);
                    } else {
                        double back = retries == 1 ? BACKOFF_DEG : BACKOFF2_DEG;
                        state = State.BACKING_OFF;
                        // GATE: back to the other end (closing on a ball: open again and let it pass)
                        backoffTargetDeg = MODE == Mode.GATE ? (dir > 0 ? CLOSED_DEG : OPEN_DEG) : degrees - back;
                        back = Math.abs(degrees - backoffTargetDeg);
                        jamDeg = degrees;
                        phaseStartMs = now;
                        event = String.format(Locale.US, "indexer jam at %.0f deg (target %.0f, %s): backing off %.0f deg, try %d",
                                degrees, targetDegrees(), how, back, retries);
                    }
                }
                drive(target, POWER);
                break;
            case BACKING_OFF:
                drive(ticks(backoffTargetDeg), BACKOFF_POWER);
                if ((degrees - backoffTargetDeg) * dir <= JAM_PROGRESS_DEG || now - phaseStartMs >= BACKOFF_MS) {
                    // How far it really went: a pinched ball can hold it both ways
                    event = String.format(Locale.US, "indexer backed off %.0f of %.0f deg in %.0f ms", Math.abs(jamDeg - degrees),
                            Math.abs(jamDeg - backoffTargetDeg), now - phaseStartMs);
                    state = State.SETTLING;
                    phaseStartMs = now;
                }
                break;
            case SETTLING:
                drive(ticks(backoffTargetDeg), BACKOFF_POWER);
                if (now - phaseStartMs >= (retries <= 1 ? SETTLE_MS : SETTLE2_MS)) {
                    state = State.RUNNING;
                    targetSetMs = now;   // a new grace period for the retry
                    checkMs = -1;
                    highAmpsSinceMs = -1;
                    event = "indexer retry";
                }
                break;
            case STUCK:
                drive(ticks(degrees), 0.0);
                break;
            default:
                break;
        }
    }

    /** Sends POSITION_P / TOLERANCE_TICKS to the hub when they change (Dashboard tuning; one write each). */
    private void applyGains() {
        if (!Double.isNaN(POSITION_P) && POSITION_P != appliedP) {
            motor.setPositionPIDFCoefficients(POSITION_P);
            appliedP = POSITION_P;
        }
        if (TOLERANCE_TICKS >= 0 && TOLERANCE_TICKS != appliedTolerance) {
            motor.setTargetPositionTolerance(TOLERANCE_TICKS);
            appliedTolerance = TOLERANCE_TICKS;
        }
    }

    private void drive(int targetTicks, double power) {
        if (targetTicks != targetSent) {
            motor.setTargetPosition(targetTicks - offsetTicks);
            targetSent = targetTicks;
        }
        if (!runToPosition) {
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            runToPosition = true;
        }
        if (power != powerSent) {
            motor.setPower(power);
            powerSent = power;
        }
    }

    /**
     * End of the OpMode: power 0 first (in RUN_TO_POSITION that zeroes the hub's stored target velocity),
     * then out of position control, no power, braked.
     * 2026-12-12: these writes were lost at STOP (interrupted thread), so the next INIT replayed the
     * gate's last power open-loop and swung it 35-60 deg open: see StopWrites.
     */
    public void stop() {
        StopWrites.run(() -> {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        });
        sessionStopInterrupted = StopWrites.lastWasInterrupted();
        runToPosition = false;
        targetSent = Integer.MIN_VALUE;
        powerSent = 0;
    }

    private int targetTicks() {
        return ticks(MODE == Mode.GATE ? gateDeg : step * STEP_DEG);
    }

    private static int ticks(double deg) {
        return (int) Math.round(deg / 360.0 * TICKS_PER_REV);
    }

    /** STEPS: steps so far; GATE: 1 while open, 0 while closed. */
    public int stepCount() {
        return MODE == Mode.GATE ? (open ? 1 : 0) : step;
    }

    /** Reads the angle now (one hub read), without driving the prong (Game Setup). */
    public double readDegreesNow() {
        return (motor.getCurrentPosition() + offsetTicks) / TICKS_PER_REV * 360.0;
    }

    /** Position read in the last update(). */
    public double degrees() {
        return degrees;
    }

    public double targetDegrees() {
        return targetTicks() / TICKS_PER_REV * 360.0;
    }

    /** Still moving to the target, or recovering from a jam (false when STUCK). */
    public boolean busy() {
        return state == State.BACKING_OFF || state == State.SETTLING || (state == State.RUNNING && motor.isBusy());
    }

    /**
     * The current step got there: within ARRIVE_DEG of the target, or past it (it overshoots about 20
     * deg and then creeps back; the ball is already through). False while recovering from a jam.
     */
    public boolean arrived() {
        return state == State.RUNNING && (targetDegrees() - degrees) * dir <= ARRIVE_DEG;
    }

    /** Gave up on a jam: clear the ball, then step() / open() / close() again. */
    public boolean stuck() {
        return state == State.STUCK;
    }

    public State state() {
        return state;
    }

    /** Jams detected since the start. */
    public int jams() {
        return jams;
    }

    /** What happened in the last update() (jam, retry, stuck), or null. */
    public String event() {
        return event;
    }

    public double amps() {
        lastAmps = motor.getCurrent(CurrentUnit.AMPS);
        return lastAmps;
    }

    /** The current read this loop, if any (no hub read; NaN if not read): for the logs. */
    public double lastAmps() {
        return lastAmps;
    }
}
