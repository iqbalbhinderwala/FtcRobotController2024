package org.firstinspires.ftc.teamcode.John.Hardware;

import org.firstinspires.ftc.teamcode.John.Util.HubReads;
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
     * The encoder is zeroed once per app session, at the first INIT (the prong must be closed, vertical
     * down, then); every later OpMode keeps that zero (TeleOp goes on from Auto's, also after a restart
     * mid-match). A restart of the Robot Controller app zeroes it again. rezero() (Mechanism Test: Back)
     * takes the current position as closed. Open issue (2026-12-02): runs started 160-230 deg off and
     * the prong swung at START (r3088-r3092, the Train Recorder after r3117); the first loop logs the
     * count across OpModes ("indexer INIT: ...") to find out why.
     */
    private static boolean zeroedThisSession;
    /**
     * Root-causing the zero (open issue): the hub count of the last two reads of the previous OpMode (the
     * very last one reads 0 during STOP) and when, so the next INIT can log how far the count moved
     * in between, before anything resets it.
     */
    private static int prevRaw = Integer.MIN_VALUE, prevRaw2 = Integer.MIN_VALUE;
    private static long prevRawAtMs;
    private String startNote;

    public Indexer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "indexer");
        motor.setDirection(REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        int initRaw = motor.getCurrentPosition();   // before any reset: how far the count moved since the last OpMode
        boolean zeroNow = !zeroedThisSession || MODE == Mode.STEPS;
        startNote = String.format(Locale.US, "indexer INIT: hub count %d (%.1f deg)%s; %s", initRaw,
                initRaw / TICKS_PER_REV * 360.0,
                prevRaw == Integer.MIN_VALUE ? ", first OpMode of this app session"
                        : String.format(Locale.US, ", the last OpMode's last reads %d / %d (%.1f deg) %.1f s earlier",
                        prevRaw2, prevRaw, prevRaw2 / TICKS_PER_REV * 360.0,
                        (System.currentTimeMillis() - prevRawAtMs) / 1000.0),
                zeroNow ? "zeroed here" : "zero kept from the session");
        if (zeroNow) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // positions count from here (closed)
            zeroedThisSession = true;
        }
        motor.setTargetPosition(0);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        targetSent = 0;
    }

    /** GATE: the prong is closed (vertical down) right now: count from here, and stay closed. */
    public void rezero() {
        offsetTicks = 0;
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setTargetPosition(0);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        targetSent = 0;
        powerSent = Double.NaN;
        zeroedThisSession = true;
        prevRaw = 0;   // the next OpMode's INIT log compares with this zero
        prevRaw2 = 0;
        prevRawAtMs = System.currentTimeMillis();
        open = false;
        gateDeg = CLOSED_DEG;
        state = State.RUNNING;
        retries = 0;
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
        if (HubReads.resets() != hubResetsSeen) {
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
        }
        applyGains();
        lastAmps = Double.NaN;   // only read this loop while a step is under way
        lastRawTicks = motor.getCurrentPosition();
        prevRaw2 = prevRaw;
        prevRaw = lastRawTicks;
        prevRawAtMs = System.currentTimeMillis();
        if (startNote != null) {
            // The first loop after START: the count at INIT and now (did it move during INIT?)
            event = String.format(Locale.US, "%s; at START: hub count %d", startNote, lastRawTicks);
            startNote = null;
        }
        degrees = (lastRawTicks + offsetTicks) / TICKS_PER_REV * 360.0;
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

    public void stop() {
        motor.setPower(0);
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
