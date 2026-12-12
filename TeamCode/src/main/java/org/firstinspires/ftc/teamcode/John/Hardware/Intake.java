package org.firstinspires.ftc.teamcode.John.Hardware;

import org.firstinspires.ftc.teamcode.John.Util.HubReads;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * John's two intakes ("intakeA" / "intakeB" in John.xml, Expansion Hub ports 1 / 0, goBILDA 5204),
 * one at each axial end, collecting toward the middle (RobotGeometry): intake A on the shooter's
 * left (Pedro's back end), intake B on its right (Pedro's front end).
 *
 * on(side) runs only that side (BOTH_TOGETHER, off since 2026-12-09, runs both); A_REVERSED /
 * B_REVERSED flip which way "in" is for each.
 */
@Config("JohnIntake")
public class Intake {

    public enum Side { A, B }

    public static double POWER = 1.0;
    /**
     * Intake A runs the other way round. (2026-10-24: the A / B cables had been swapped, so this was
     * found as "B reversed"; with intakeA on the left intake and intakeB on the right again, the
     * reversal moved with the motor.)
     */
    public static boolean A_REVERSED = true;
    public static boolean B_REVERSED = false;
    /**
     * Flip an intake encoder's sign so + = pulling in. 2026-11-30 (Hardware Check r3033): intake A's
     * encoder counted -9504 while pulling in; Mechanism Test r3036: intake B's read +2700 tps while
     * pushing out. Both count against the motor's direction, so both are flipped.
     */
    public static boolean A_ENCODER_REVERSED = true;
    public static boolean B_ENCODER_REVERSED = true;
    /**
     * on(side) runs both intakes, not just the leading one. Off since 2026-12-09: in the GARDEN, intake
     * B (away from the GARDEN) picked up a ball that fell from the tipped CELL; only the leading one runs.
     */
    public static boolean BOTH_TOGETHER = false;
    /** Time to keep running after the robot stops, so the last ball gets pulled in. */
    public static double SETTLE_MS = 300;

    private final DcMotorEx intakeA;
    private final DcMotorEx intakeB;
    private double sentA = Double.NaN;
    private double sentB = Double.NaN;
    private double wantA;
    private double wantB;
    private int hubResetsSeen = HubReads.resets();
    private String status = "off";

    public Intake(HardwareMap hardwareMap) {
        intakeA = hardwareMap.get(DcMotorEx.class, "intakeA");
        intakeB = hardwareMap.get(DcMotorEx.class, "intakeB");
        for (DcMotorEx m : new DcMotorEx[]{intakeA, intakeB}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    /** Both intakes at this power (+ in, - out). */
    public void set(double power) {
        apply(power, power);
        status = power > 0 ? "in" : power < 0 ? "reverse" : "off";
    }

    /** Collecting with this side leading (both, with BOTH_TOGETHER). */
    public void on(Side side) {
        boolean a = BOTH_TOGETHER || side == Side.A;
        boolean b = BOTH_TOGETHER || side == Side.B;
        apply(a ? POWER : 0.0, b ? POWER : 0.0);
        status = BOTH_TOGETHER ? "in (both, " + side + " leading)" : "intake " + side + " in";
    }

    /** Only this side's intake at this power (+ in, - out); the other one stops. */
    public void only(Side side, double power) {
        apply(side == Side.A ? power : 0.0, side == Side.B ? power : 0.0);
        status = power == 0 ? "off" : "intake " + side + (power > 0 ? " in" : " reverse");
    }

    public void off() {
        // Also called at STOP, when the thread is interrupted and hub writes are dropped (StopWrites)
        org.firstinspires.ftc.teamcode.John.Util.StopWrites.run(() -> apply(0.0, 0.0));
        status = "off";
    }

    /**
     * Call every loop: after an Expansion Hub power loss (HubReads) the motors are back in their defaults
     * and stopped; send the mode and the last powers again. Returns an event for the log, or null.
     */
    public String update() {
        if (HubReads.resets() == hubResetsSeen) {
            return null;
        }
        hubResetsSeen = HubReads.resets();
        for (DcMotorEx m : new DcMotorEx[]{intakeA, intakeB}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        sentA = Double.NaN;
        sentB = Double.NaN;
        apply(wantA, wantB);
        return "intakes: Expansion Hub reset, settings sent again";
    }

    private void apply(double a, double b) {
        wantA = a;
        wantB = b;
        intakeA.setDirection(A_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intakeB.setDirection(B_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        // Write only on a change: TeleOp calls this every loop, and each write is a hub round trip
        if (a != sentA) {
            intakeA.setPower(a);
            sentA = a;
        }
        if (b != sentB) {
            intakeB.setPower(b);
            sentB = b;
        }
    }

    /**
     * Intake A's encoder speed, ticks per second (+ = pulling in; 0 without the encoder cable). John v3
     * (2026-11-30): encoders being added, to see each ball come in as a load on the intake (v3 plan,
     * step 5e). With bulk reads (HubReads) this costs no extra hub call.
     */
    public double velocityA() {
        return (A_ENCODER_REVERSED ? -1 : 1) * intakeA.getVelocity();
    }

    /** Intake B's encoder speed, ticks per second (+ = pulling in; 0 without the encoder cable). */
    public double velocityB() {
        return (B_ENCODER_REVERSED ? -1 : 1) * intakeB.getVelocity();
    }

    /** Intake A's encoder count, + = pulled in (Hardware Check). */
    public int positionA() {
        return (A_ENCODER_REVERSED ? -1 : 1) * intakeA.getCurrentPosition();
    }

    /** Intake B's encoder count, + = pulled in (Hardware Check). */
    public int positionB() {
        return (B_ENCODER_REVERSED ? -1 : 1) * intakeB.getCurrentPosition();
    }

    /** Motor current, amps (each read is its own hub call: not part of the bulk read). */
    public double ampsA() {
        return intakeA.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
    }

    public double ampsB() {
        return intakeB.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
    }

    /** Last power sent to A / B (+ = in). */
    public double powerA() {
        return sentA;
    }

    public double powerB() {
        return sentB;
    }

    public String status() {
        return status;
    }

    public Command start(Side side) {
        return instant(() -> on(side));
    }

    public Command stop() {
        return instant(this::off);
    }
}
