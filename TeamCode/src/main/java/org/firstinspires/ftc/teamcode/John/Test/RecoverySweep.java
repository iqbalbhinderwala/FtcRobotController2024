package org.firstinspires.ftc.teamcode.John.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.John.Hardware.Flywheel;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;
import org.firstinspires.ftc.teamcode.John.Util.HubReads;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Recovery Sweep (John v3 plan, Step 8; no balls, the robot does not drive): how fast each way of
 * recovering after a ball gets the flywheel back, measured on the robot without tuning by hand.
 *
 * Each trial: the flywheel holds the target (normal control, the loop slowed to SIM_LOOP_MS like Auto or
 * TeleOp), then a short reverse-power pulse pulls it DROP_RPM below, like a ball (a ball drops it
 * 430-560 RPM within ~50 ms), and the candidate recovers while every reading is logged.
 *
 * The pulse is timed, and its length tunes itself per target: after every pulse the real drop (target -
 * bottom) changes the length by PULSE_LEARN x the error / PULSE_DECEL_RPM_PER_MS. (2026-12-02, r3099: a
 * pulse that stopped when the reading showed the drop missed 500 +-60 on 71% of the trials: the reading
 * lags ~45 ms and moves in ~43 RPM steps, so the pulse ran 35-75 ms at random, at ~14 RPM lost per ms.
 * 2026-12-03: the pulse now runs as one block with nothing else in the loop, so it ends on time; before,
 * the loop's logging, Dashboard and telemetry made each pass ~17 ms and the timed pulses still ran ~12 ms
 * long by a varying amount: drops 250-750 RPM, falls 75 ms against 40 ms for a real ball.) CAL_PULSES
 * practice pulses ("cal" rows, not in the averages) come first at each target; it keeps learning during
 * the sweep (the battery drains). Trials whose drop is off by more than DROP_TOL_RPM are logged
 * (drop_ok = 0) but left out of the averages. Per trial:
 * the bottom, the time from the bottom back within BACK_RPM, the overshoot, the speed 125 and 200 ms
 * after the bottom (the next ball comes 175-350 ms after the last: 4-ball trains need ~125 ms), and the
 * time until it stays within SETTLED_WIDE_RPM / SETTLED_TIGHT_RPM (one reading step) of the target for
 * good: none (never) if it was still outside SETTLED_HOLD_MS before the end of OBSERVE_MS. 2026-12-02
 * (r3107 / r3116): P60 is back within 60 RPM in ~200 ms but one step high (+57) until ~360 ms; full and
 * partial power overshoot and often never settled (they handed back to hub P 10 then).
 *
 * Candidates (CANDIDATES, ';'-separated): "hub P<p>" = the hub's speed control with velocity P = p (the
 * hub runs it at ~1 kHz, no loop or reading delay); "full m<margin>" = Flywheel.RECOVERY FULL with
 * CUT_MARGIN_RPM = margin; "partial <extra>" = RECOVERY PARTIAL with PARTIAL_EXTRA_POWER = extra. Full and
 * partial take an optional " P<p>": the hub P that takes over after the cut (else Flywheel.P). Every
 * candidate runs REPEATS times for each target (TARGETS) and loop time (SIM_LOOPS_MS); the order is
 * interleaved so a battery that drains affects all alike. The Flywheel settings are put back at the end.
 *
 * Logs: r<run>_john_recovery_<time>.csv (every loop) and r<run>_john_recovery_results_<time>.csv (one
 * row per trial). The Driver Station shows the averages per candidate as it goes.
 *
 * gamepad1: A start / pause, B stop (flywheel off). Empty the robot of balls first; keep hands clear.
 */
@Config("JohnRecoverySweep")
@TeleOp(name = "[John] Recovery Sweep", group = "JohnTest")
public class RecoverySweep extends LinearOpMode {

    /** v3 shoots 2500-2700 (the v2 table + 300); 2026-12-02 compared 2300 / 2800. */
    public static String TARGETS = "2400,2600";   // 2026-12-05: new flywheel, base target 2400
    /**
     * 2026-12-03: P between 45 and 60 (above 60 would only overshoot more: P60 already gets back as fast as
     * full power), and full power with P 60 behind it (it had P 10 before). Partial power dropped: it never
     * beat full power or P60.
     */
    public static String CANDIDATES = "hub P50;hub P60;hub P70;hub P80;full m50 P60";   // 12-05: heavier wheel recovers slower at P60
    /** 16 ms = TeleOp and Auto since the IMU fix; the hub settings did not depend on the loop anyway. */
    public static String SIM_LOOPS_MS = "16";
    public static int REPEATS = 8;
    /** Spin up and hold this long before the first trial at a target, and between trials. */
    public static double SPINUP_MS = 3000;
    public static double SETTLE_MS = 1200;
    /** The simulated ball: reverse power for a learned time, for a drop of DROP_RPM. */
    public static double DROP_RPM = 260;   // 12-05: the new wheels drop ~243-300 per ball (Train Recorder r3498); was 500
    /**
     * 150 (was 80): even timed, the drops spread 250-750 RPM (r3116) and +-80 kept only 37%; the
     * 12-02 analysis used 350-700, and the ranking held. Open issue: make the drop even.
     */
    public static double DROP_TOL_RPM = 130;   // 12-05: half the new drop (was 250 for a 500 drop: 2026-12-03 r3279, a fixed 10 ms pulse gave 357-786)
    /** Practice pulses at each target before its trials, and how much of each drop error to correct. */
    public static int CAL_PULSES = 5;
    public static double PULSE_LEARN = 0.4;
    public static double PULSE_POWER = -0.6;
    /**
     * The first pulse length, and how much drop one more ms of pulse adds. 2026-12-03 (r3279): the pulse
     * really lasts 21-34 ms longer than set (the hub commands that start and end it: mode switch, gains,
     * velocity), and the drop grows ~30 RPM per ms set; with 14 the learning over-corrected and the pulse
     * bounced between 10 and 30 ms (drops 300-1200). 10 ms already gives ~470 at 2700, so it may go shorter.
     */
    public static double PULSE_START_MS = 8;
    public static double PULSE_DECEL_RPM_PER_MS = 20;   // 12-05: heavier wheel slows less per ms (was 30; the learning corrects it)
    public static double PULSE_MIN_MS = 3;
    public static double PULSE_MAX_MS = 120;
    /**
     * Health checks (2026-12-03), so a run that cannot give good numbers stops early instead of after
     * 7-10 min: after the practice pulses at a target the last CAL_CHECK drops must be within
     * DROP_TOL_RPM (else up to CAL_EXTRA_MAX more practice pulses, then a pause); during the trials at
     * least HEALTH_MIN_OK of the last HEALTH_WINDOW drops must be (else a pause); and the battery, read
     * while holding speed just before a pulse, must be at least MIN_BATTERY_V (else a pause). A pause shows
     * why: A goes on anyway, B stops.
     */
    public static int CAL_CHECK = 3;
    public static int CAL_EXTRA_MAX = 8;
    public static int HEALTH_WINDOW = 10;
    public static int HEALTH_MIN_OK = 6;
    public static double MIN_BATTERY_V = 11.3;
    /** Watch the recovery this long after the pulse. */
    public static double OBSERVE_MS = 900;
    /** "Back" = within this of the target. */
    public static double BACK_RPM = 50;
    /** "Settled" = stays within this of the target to the end (wide: ~2%; tight: one ~43 RPM reading step). */
    public static double SETTLED_WIDE_RPM = 60;
    public static double SETTLED_TIGHT_RPM = 43;
    /** ... and was inside for at least this long before OBSERVE_MS ends (else it never settled). */
    public static double SETTLED_HOLD_MS = 200;

    private enum Phase { IDLE, SETTLE, PULSE, OBSERVE }

    private static final String LOG_HEADER = "t_s,trial,candidate,target,sim_loop_ms,phase,rpm,mode,power,gain_rpm_s,cut_rpm,voltage";
    private static final String RESULT_HEADER = "trial,candidate,target,sim_loop_ms,repeat,voltage,bottom_rpm,drop_rpm,"
            + "bottom_ms_after_release,back_ms,overshoot_rpm,rpm_at_125ms,rpm_at_200ms,trim,pulse_ms,drop_ok,"
            + "settled60_ms,settled43_ms";

    private static final class Trial {
        final String candidate;
        final double target, loopMs;
        final int repeat;

        Trial(String candidate, double target, double loopMs, int repeat) {
            this.candidate = candidate;
            this.target = target;
            this.loopMs = loopMs;
            this.repeat = repeat;
        }
    }

    /** Running averages per candidate x target x loop, for the screen. */
    private static final class Stats {
        int n, backN, rejected, wideN, wideNever, tightN, tightNever;
        double backMs, overshoot, at125, at200, wideMs, tightMs;
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        HubReads hubs = new HubReads(hardwareMap);
        Flywheel flywheel = new Flywheel(hardwareMap);

        // The trial list, interleaved: repeat, then target, then loop, then candidate
        List<Trial> trials = new ArrayList<>();
        String[] cands = CANDIDATES.split(";");
        for (String t : TARGETS.split(",")) {
            for (int k = 1; k <= CAL_PULSES; k++) {
                trials.add(new Trial("cal", Double.parseDouble(t.trim()), Double.parseDouble(SIM_LOOPS_MS.split(",")[0].trim()), k));
            }
        }
        for (int r = 1; r <= REPEATS; r++) {
            for (String t : TARGETS.split(",")) {
                for (String l : SIM_LOOPS_MS.split(",")) {
                    for (String c : cands) {
                        trials.add(new Trial(c.trim(), Double.parseDouble(t.trim()), Double.parseDouble(l.trim()), r));
                    }
                }
            }
        }
        int plannedTrials = trials.size();
        // Keep the settings to put back
        Flywheel.Recovery savedRecovery = Flywheel.RECOVERY;
        double savedP = Flywheel.P, savedMargin = Flywheel.CUT_MARGIN_RPM, savedExtra = Flywheel.PARTIAL_EXTRA_POWER;

        telemetry.addLine("Recovery Sweep: " + trials.size() + " trials, about "
                + Math.round(trials.size() * (SETTLE_MS + OBSERVE_MS + 300) / 60000.0) + " min. No balls in the robot.");
        telemetry.addLine("A start / pause, B stop.");
        telemetry.update();
        waitForStart();
        gamepad1.resetEdgeDetection();

        CsvLog log = new CsvLog("john_recovery", LOG_HEADER);
        CsvLog results = new CsvLog("john_recovery_results", RESULT_HEADER);
        Map<String, Stats> stats = new LinkedHashMap<>();
        Map<Double, Double> pulseMs = new LinkedHashMap<>();   // per target: the learned pulse length
        double pulseUsedMs = 0;
        Map<Double, List<Double>> calDrops = new LinkedHashMap<>();
        Map<Double, Integer> calExtra = new LinkedHashMap<>();
        List<Boolean> recentOk = new ArrayList<>();
        String pauseReason = "";
        ElapsedTime clock = new ElapsedTime();
        ElapsedTime phaseTimer = new ElapsedTime();
        ElapsedTime controlTimer = new ElapsedTime();
        Phase phase = Phase.IDLE;
        boolean running = false;
        int at = 0;
        double lastTarget = Double.NaN;
        // Per trial
        double lastOutWideMs = 0, lastOutTightMs = 0;   // the last reading outside each band (from the bottom on)
        double releaseMs = 0, bottomRpm = 0, bottomMs = 0, peakAfterBottom = 0, backMs = -1, at125 = Double.NaN,
                at200 = Double.NaN;

        while (opModeIsActive() && at < trials.size()) {
            hubs.clear();
            if (gamepad1.aWasPressed()) {
                running = !running;
                if (running) {
                    pauseReason = "";
                    recentOk.clear();   // a fresh window after a pause
                }
            }
            if (gamepad1.bWasPressed()) {
                break;
            }
            Trial tr = trials.get(at);
            double nowMs = phaseTimer.milliseconds();
            double rpm = flywheel.readRpm();

            if (!running && phase == Phase.IDLE) {
                flywheel.setOn(false);
                flywheel.update();
                if (!pauseReason.isEmpty()) {
                    telemetry.addLine("!!! " + pauseReason);
                    telemetry.addLine("A: go on anyway, B: stop.");
                }
                telemetry.addLine(String.format(Locale.US, "Paused at trial %d / %d. A: go.", at + 1, trials.size()));
                showStats(stats);
                telemetry.update();
                continue;
            }
            if (phase == Phase.IDLE) {
                apply(tr);
                flywheel.setTargetRpm(tr.target);
                flywheel.setOn(true);
                phase = Phase.SETTLE;
                phaseTimer.reset();
                nowMs = 0;
            }

            // The candidate's control, at the simulated loop time
            boolean control = controlTimer.milliseconds() >= tr.loopMs;
            if (phase == Phase.PULSE) {
                // The whole pulse here, timed on its own: no logging, Dashboard or telemetry in between, so
                // it ends on time (2026-12-02 the loop ran ~17 ms a pass, so pulses ran ~12 ms long, by a
                // different amount each time, and the drops spread 250-750 RPM)
                pulseUsedMs = pulseMs.computeIfAbsent(tr.target, k -> PULSE_START_MS);
                log.row(clock.seconds(), at + 1, tr.candidate, tr.target, tr.loopMs, phase, rpm, "pulse",
                        PULSE_POWER, null, null, flywheel.voltage());
                flywheel.setManualPower(PULSE_POWER);
                flywheel.update();
                ElapsedTime pulseTimer = new ElapsedTime();
                while (pulseTimer.milliseconds() < pulseUsedMs && opModeIsActive()) {
                    Thread.yield();
                }
                flywheel.setManualPower(null);
                phase = Phase.OBSERVE;
                phaseTimer.reset();
                releaseMs = 0;
                bottomRpm = rpm;
                bottomMs = 0;
                peakAfterBottom = rpm;
                backMs = -1;
                at125 = Double.NaN;
                at200 = Double.NaN;
                lastOutWideMs = 0;
                lastOutTightMs = 0;
                controlTimer.reset();
                flywheel.update();
            } else if (control) {
                controlTimer.reset();
                flywheel.update();
            }

            if (phase == Phase.SETTLE) {
                double hold = Double.isNaN(lastTarget) || lastTarget != tr.target ? SPINUP_MS : SETTLE_MS;
                if (nowMs >= hold && flywheel.atSpeed() && flywheel.voltage() < MIN_BATTERY_V) {
                    // Too low to compare fairly (and close to a brownout): redo this trial after a pause
                    pauseReason = String.format(Locale.US, "Battery %.1f V while holding %.0f RPM (minimum %.1f V): "
                            + "charge or swap it", flywheel.voltage(), tr.target, MIN_BATTERY_V);
                    running = false;
                    phase = Phase.IDLE;
                    continue;
                }
                if (nowMs >= hold && flywheel.atSpeed()) {
                    lastTarget = tr.target;
                    phase = Phase.PULSE;
                    phaseTimer.reset();
                }
            } else if (phase == Phase.OBSERVE) {
                if (rpm < bottomRpm) {
                    bottomRpm = rpm;
                    bottomMs = nowMs;
                    peakAfterBottom = rpm;
                    backMs = -1;
                    at125 = Double.NaN;
                    at200 = Double.NaN;
                }
                peakAfterBottom = Math.max(peakAfterBottom, rpm);
                if (Math.abs(rpm - tr.target) > SETTLED_WIDE_RPM) {
                    lastOutWideMs = nowMs;
                }
                if (Math.abs(rpm - tr.target) > SETTLED_TIGHT_RPM) {
                    lastOutTightMs = nowMs;
                }
                if (backMs < 0 && rpm >= tr.target - BACK_RPM) {
                    backMs = nowMs - bottomMs;
                }
                if (Double.isNaN(at125) && nowMs - bottomMs >= 125) {
                    at125 = rpm;
                }
                if (Double.isNaN(at200) && nowMs - bottomMs >= 200) {
                    at200 = rpm;
                }
                if (nowMs >= OBSERVE_MS) {
                    double overshoot = peakAfterBottom - tr.target;
                    double drop = tr.target - bottomRpm;
                    boolean dropOk = Math.abs(drop - DROP_RPM) <= DROP_TOL_RPM;
                    Double settledWide = nowMs - lastOutWideMs >= SETTLED_HOLD_MS
                            ? Math.max(0.0, lastOutWideMs - bottomMs) : null;
                    Double settledTight = nowMs - lastOutTightMs >= SETTLED_HOLD_MS
                            ? Math.max(0.0, lastOutTightMs - bottomMs) : null;
                    // Learn: a drop too deep -> a shorter pulse next time (and the other way)
                    pulseMs.put(tr.target, Math.max(PULSE_MIN_MS, Math.min(PULSE_MAX_MS,
                            pulseMs.get(tr.target) + PULSE_LEARN * (DROP_RPM - drop) / PULSE_DECEL_RPM_PER_MS)));
                    results.row(at + 1, tr.candidate, tr.target, tr.loopMs, tr.repeat, flywheel.voltage(), bottomRpm,
                            drop, bottomMs - releaseMs, backMs < 0 ? null : backMs, overshoot, at125, at200,
                            flywheel.trim(), pulseUsedMs, dropOk ? 1 : 0, settledWide, settledTight);
                    results.flush();
                    String key = String.format(Locale.US, "%-12s %4.0f %2.0f ms", tr.candidate, tr.target, tr.loopMs);
                    Stats st = stats.computeIfAbsent(key, k -> new Stats());
                    if (tr.candidate.equals("cal")) {
                        List<Double> cd = calDrops.computeIfAbsent(tr.target, k -> new ArrayList<>());
                        cd.add(drop);
                        boolean lastCal = at + 1 >= trials.size() || !trials.get(at + 1).candidate.equals("cal")
                                || trials.get(at + 1).target != tr.target;
                        if (lastCal) {
                            int bad = 0;
                            for (int i = Math.max(0, cd.size() - CAL_CHECK); i < cd.size(); i++) {
                                if (Math.abs(cd.get(i) - DROP_RPM) > DROP_TOL_RPM) bad++;
                            }
                            int extra = calExtra.getOrDefault(tr.target, 0);
                            if (cd.size() < CAL_CHECK || bad > 0) {
                                if (extra < CAL_EXTRA_MAX) {
                                    calExtra.put(tr.target, extra + 1);
                                    trials.add(at + 1, new Trial("cal", tr.target, tr.loopMs, tr.repeat + 1));
                                } else {
                                    StringBuilder last = new StringBuilder();
                                    for (int i = Math.max(0, cd.size() - CAL_CHECK); i < cd.size(); i++) {
                                        last.append(last.length() > 0 ? " / " : "").append(Math.round(cd.get(i)));
                                    }
                                    pauseReason = String.format(Locale.US, "Simulated ball not steady at %.0f RPM after "
                                            + "%d practice pulses: last drops %s (want %.0f +-%.0f). Check the battery and "
                                            + "the flywheel", tr.target, cd.size(), last, DROP_RPM, DROP_TOL_RPM);
                                    running = false;
                                }
                            }
                        }
                    } else {
                        recentOk.add(dropOk);
                        while (recentOk.size() > HEALTH_WINDOW) recentOk.remove(0);
                        int ok = 0;
                        for (boolean b : recentOk) if (b) ok++;
                        if (recentOk.size() >= HEALTH_WINDOW && ok < HEALTH_MIN_OK) {
                            pauseReason = String.format(Locale.US, "Only %d of the last %d drops were %.0f +-%.0f RPM: "
                                    + "the results would be thin. Check the battery and the flywheel", ok,
                                    recentOk.size(), DROP_RPM, DROP_TOL_RPM);
                            running = false;
                            recentOk.clear();
                        }
                    }
                    if (!dropOk || tr.candidate.equals("cal")) {
                        st.rejected++;
                        // An off-size drop is tried again at the end (at most a third more trials in all)
                        if (!dropOk && !tr.candidate.equals("cal") && trials.size() < plannedTrials * 4 / 3) {
                            trials.add(tr);
                        }
                        at++;
                        phase = Phase.IDLE;
                        if (at < trials.size() && !trials.get(at).candidate.equals(tr.candidate)) {
                            restore(savedRecovery, savedP, savedMargin, savedExtra);
                        }
                        continue;
                    }
                    st.n++;
                    if (backMs >= 0) {
                        st.backN++;
                        st.backMs += backMs;
                    }
                    st.overshoot += overshoot;
                    if (settledWide != null) {
                        st.wideN++;
                        st.wideMs += settledWide;
                    } else {
                        st.wideNever++;
                    }
                    if (settledTight != null) {
                        st.tightN++;
                        st.tightMs += settledTight;
                    } else {
                        st.tightNever++;
                    }
                    st.at125 += at125 - tr.target;
                    st.at200 += at200 - tr.target;
                    at++;
                    phase = Phase.IDLE;
                    if (at < trials.size() && !trials.get(at).candidate.equals(tr.candidate)) {
                        restore(savedRecovery, savedP, savedMargin, savedExtra);
                    }
                }
            }

            log.row(clock.seconds(), at + 1, tr.candidate, tr.target, tr.loopMs, phase, rpm, flywheel.mode(),
                    flywheel.power(), flywheel.gainRpmPerS(), flywheel.predictedCut(), flywheel.voltage());

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("rpm", rpm);
            packet.put("target", tr.target);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
            if (clock.milliseconds() % 200 < 20) {
                int okNow = 0;
                for (boolean b : recentOk) if (b) okNow++;
                telemetry.addLine(String.format(Locale.US, "Health: drops in size %d of the last %d (pause under %d of %d), "
                        + "battery %.1f V (min %.1f)", okNow, recentOk.size(), HEALTH_MIN_OK, HEALTH_WINDOW,
                        flywheel.voltage(), MIN_BATTERY_V));
                telemetry.addLine(String.format(Locale.US, "Trial %d / %d: %s at %.0f, loop %.0f ms (%s)", at + 1,
                        trials.size(), tr.candidate, tr.target, tr.loopMs, phase));
                telemetry.addLine(String.format(Locale.US, "%.0f RPM, %s, %.1f V; pulse %.0f ms", rpm,
                        flywheel.mode(), flywheel.voltage(), pulseMs.getOrDefault(tr.target, PULSE_START_MS)));
                showStats(stats);
                telemetry.update();
            }
        }
        flywheel.setManualPower(null);
        flywheel.stop();
        restore(savedRecovery, savedP, savedMargin, savedExtra);
        log.close();
        results.close();
        while (opModeIsActive()) {
            telemetry.addLine("Done: " + at + " trials. Results: " + results.fileName());
            showStats(stats);
            telemetry.update();
        }
    }

    /** Sets the Flywheel statics for this candidate. */
    private static void apply(Trial tr) {
        String[] w = tr.candidate.split("\\s+");
        Flywheel.RECOVERY = Flywheel.Recovery.HUB;
        switch (w[0]) {
            case "hub":
                Flywheel.P = Double.parseDouble(w[1].substring(1));
                break;
            case "full":
                Flywheel.RECOVERY = Flywheel.Recovery.FULL;
                Flywheel.CUT_MARGIN_RPM = Double.parseDouble(w[1].substring(1));
                break;
            case "partial":
                Flywheel.RECOVERY = Flywheel.Recovery.PARTIAL;
                Flywheel.PARTIAL_EXTRA_POWER = Double.parseDouble(w[1]);
                break;
            default:
                break;
        }
        // "full m50 P60": the hub P that takes over after the cut
        if (w.length > 2 && w[2].startsWith("P")) {
            Flywheel.P = Double.parseDouble(w[2].substring(1));
        }
    }

    private static void restore(Flywheel.Recovery recovery, double p, double margin, double extra) {
        Flywheel.RECOVERY = recovery;
        Flywheel.P = p;
        Flywheel.CUT_MARGIN_RPM = margin;
        Flywheel.PARTIAL_EXTRA_POWER = extra;
    }

    private static String settled(double sumMs, int n, int never) {
        return (n > 0 ? String.format(Locale.US, "%.0f", sumMs / n) : "-") + (never > 0 ? " (" + never + " never)" : "");
    }

    private void showStats(Map<String, Stats> stats) {
        telemetry.addLine("candidate  target loop: back ms | settled +-60 / +-43 ms (never) | overshoot | at 125 / 200 ms");
        for (Map.Entry<String, Stats> e : stats.entrySet()) {
            Stats s = e.getValue();
            if (e.getKey().startsWith("cal")) {
                telemetry.addLine(String.format(Locale.US, "%s: %d practice pulses", e.getKey(), s.rejected));
                continue;
            }
            if (s.n == 0) {
                telemetry.addLine(e.getKey() + ": " + s.rejected + " drops off size, none kept yet");
                continue;
            }
            telemetry.addLine(String.format(Locale.US, "%s: %s | %s / %s | %+.0f | %+.0f / %+.0f%s", e.getKey(),
                    s.backN > 0 ? String.format(Locale.US, "%.0f", s.backMs / s.backN) : "-",
                    settled(s.wideMs, s.wideN, s.wideNever), settled(s.tightMs, s.tightN, s.tightNever),
                    s.overshoot / s.n, s.at125 / s.n, s.at200 / s.n,
                    s.rejected > 0 ? " (" + s.rejected + " off-size)" : ""));
        }
    }
}
