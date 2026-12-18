package org.firstinspires.ftc.teamcode.John.Util;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

/**
 * The INIT status banner (2026-12-17): one big colored word at the top of the Driver Station so what
 * needs attention stands out from the details below it.
 *  - PROBLEM (red): something is wrong; fix it before START.
 *  - WAIT (yellow): not ready yet (e.g. the camera is still collecting its start fix); do not press START.
 *  - CHECK (orange): ready, but look at the listed items.
 *  - READY (green): START is safe.
 * Under it, big: the alliance in its color, the start tile (red names, also for blue) and the park.
 *
 * Needs telemetry in HTML format (telemetry.setDisplayFormat(HTML)) while it is shown; text added
 * here is escaped.
 */
public final class InitBanner {

    private static final String RED = "#E53935";
    private static final String BLUE = "#1E88E5";
    private static final String GREEN = "#43A047";
    private static final String YELLOW = "#FDD835";
    private static final String ORANGE = "#FB8C00";
    private static final String GRAY = "#9E9E9E";

    private final List<String> problems = new ArrayList<>();
    private final List<String> waits = new ArrayList<>();
    private final List<String> checks = new ArrayList<>();
    private final List<String> notes = new ArrayList<>();

    /** Something is wrong: PROBLEM. */
    public InitBanner problem(String text) {
        problems.add(text);
        return this;
    }

    /** Not ready yet: WAIT (unless there is a problem). */
    public InitBanner waitFor(String text) {
        waits.add(text);
        return this;
    }

    /** Ready, but look at this: CHECK. */
    public InitBanner check(String text) {
        checks.add(text);
        return this;
    }

    /** Shown under the state in gray; does not change it. */
    public InitBanner note(String text) {
        notes.add(text);
        return this;
    }

    public boolean ready() {
        return problems.isEmpty() && waits.isEmpty();
    }

    /**
     * Adds the banner lines. {@code tile}: red name (C1, B1, C6, B6) or a short text; {@code park}:
     * null to leave the line out.
     */
    public void show(Telemetry telemetry, boolean red, String tile, String park) {
        String state, color;
        if (!problems.isEmpty()) {
            state = "PROBLEM";
            color = RED;
        } else if (!waits.isEmpty()) {
            state = "WAIT";
            color = YELLOW;
        } else if (!checks.isEmpty()) {
            state = "CHECK";
            color = ORANGE;
        } else {
            state = "READY";
            color = GREEN;
        }
        telemetry.addLine("<big><big><b><font color='" + color + "'>" + state + "</font></b></big></big>");
        for (String p : problems) {
            telemetry.addLine("<b><font color='" + RED + "'>&#9654; " + esc(p) + "</font></b>");
        }
        for (String w : waits) {
            telemetry.addLine("<b><font color='" + YELLOW + "'>&#9654; " + esc(w) + "</font></b>");
        }
        for (String c : checks) {
            telemetry.addLine("<b><font color='" + ORANGE + "'>&#9654; " + esc(c) + "</font></b>");
        }
        for (String n : notes) {
            telemetry.addLine("<font color='" + GRAY + "'>" + esc(n) + "</font>");
        }
        telemetry.addLine("<big><b><font color='" + (red ? RED : BLUE) + "'>" + (red ? "RED" : "BLUE")
                + "</font> &nbsp; START " + esc(tile) + "</b></big>");
        if (park != null) {
            telemetry.addLine("<big><b>PARK " + esc(park) + "</b></big>");
        }
        telemetry.addLine("<font color='" + GRAY + "'>&mdash;&mdash;&mdash; details &mdash;&mdash;&mdash;</font>");
    }

    /** Escapes text for HTML telemetry. */
    public static String esc(String s) {
        return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;");
    }
}
