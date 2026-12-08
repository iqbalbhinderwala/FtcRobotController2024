package org.firstinspires.ftc.teamcode.John.Test;

import org.firstinspires.ftc.teamcode.John.FieldGeometry;
import com.pedropathing.math.Pose;


import org.firstinspires.ftc.teamcode.John.RobotGeometry;
import org.firstinspires.ftc.teamcode.John.ShootingZone;
import org.firstinspires.ftc.teamcode.John.Util.CsvLog;
import org.firstinspires.ftc.teamcode.John.Vision.HiveTags;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * The test spots of [John] Shot Calibration and how well each is covered, from every results log
 * on the robot (all earlier runs) plus the volleys saved in this run. A spot is a distance from the
 * up CELL and an angle off its axis (either CELL, either alliance: taken as the same shot), on the
 * side of the axis toward our alliance wall.
 *
 * Covered: the speeds were bracketed (a speed below and one above the best that scored at most
 * EDGE_RATE) and GOOD_BALLS balls were shot at speeds that scored GOOD_RATE (or, if none did, at the
 * best speed). Until then suggest() gives the next speed to
 * try: the table's speed first, then 50 below the lowest tried until one comes up short, then 50
 * above the highest until one goes long, then the best one again.
 *
 * Straight in front of a CELL the wall stops John at about 49"; spots the field has no room for are
 * left out.
 */
public class ShotCoverage {

    /**
     * The test spots {distance in, angle off the CELL axis deg, tier, rank}. The spot numbers follow
     * this list's order (kept from v1); Shot Calibration offers the uncovered spots by rank.
     * John v2 (2026-11-14), ranked by where the 2026-10-25 matches shot from (77 TeleOp balls: 48"/30
     * deg 43, 52"/30 deg 15, 60"/45 deg 6, 48"/15 deg 5; 10th-90th percentile 47-56", 23-43 deg; Auto
     * volley 1 from the wall start at about 48" straight on, volley 2 about 49" at 43 deg):
     *  1 = the match spots: 48.5"/0 (Auto volley 1), 50"/45 (Auto volley 2), 50"/30, 54"/30 (TeleOp);
     *  2 = around them: 50"/38, 50"/15, 54"/45, 54"/38;
     *  3 = the long range at 38-45 deg, where the speed rises fastest, and 42"/0 (the close end of the
     *      speed table);
     *  4 = 42" at an angle, 66"/45 and the 46" fill-ins ("opt"): least needed.
     */
    private static final double[][] SPOTS = {
            {50, 45, 1, 2}, {54, 30, 1, 4}, {54, 45, 2, 7}, {50, 15, 2, 6},
            {58, 45, 3, 9}, {66, 45, 4, 14},
            {42, 15, 4, 16}, {42, 30, 4, 13}, {42, 45, 4, 17},
            {46, 0, 4, 18}, {46, 15, 4, 19}, {46, 30, 4, 15}, {46, 45, 4, 20},
            {42, 0, 3, 12}, {48.5, 0, 1, 1}, {50, 30, 1, 3}, {62, 45, 3, 10},
            // Added 2026-11-02 between 30 and 45 deg; at the end so the numbers above stay the same
            {50, 38, 2, 5}, {54, 38, 2, 8}, {58, 38, 3, 11}, {46, 38, 4, 21}};
    /** A volley belongs to a spot within these. */
    public static double MATCH_IN = 2.0;
    public static double MATCH_DEG = 7.5;
    public static double EDGE_RATE = 0.75;
    public static double GOOD_RATE = 0.9;
    public static int GOOD_BALLS = 12;
    public static double STEP_RPM = 50;
    /**
     * Not offered: closer than this (2026-12-06, new wheels: at 42" two of four spots never found a speed
     * that scored 90%, and the robot shoots from 48" and out anyway).
     */
    public static double SKIP_UNDER_IN = 44;
    /**
     * When no speed has scored GOOD_RATE yet, keep trying lower, up to this many speeds below the best.
     * 2026-12-06: #19 (54"/38) was marked covered at 2500 1/4, 2550 5/12, 2600 0/4: every miss was long,
     * but 2500 counted as the "short" end only because it was below the best. Without the miss direction
     * a below-best speed that scores badly is not proof of short.
     */
    public static int MAX_LOWER_TRIES = 3;

    public static final class Spot {
        public final int number;
        public final double distance, angleDeg;
        /** 1 most useful .. 4 least (see SPOTS). */
        public final int tier;
        /** Order in which the uncovered spots are offered (1 first). */
        public final int rank;
        /** {made, balls, volleys} per speed (rounded to 25 RPM). */
        final TreeMap<Integer, int[]> bySpeed = new TreeMap<>();

        Spot(int number, double distance, double angleDeg, int tier, int rank) {
            this.number = number;
            this.distance = distance;
            this.angleDeg = angleDeg;
            this.tier = tier;
            this.rank = rank;
        }

        public String name() {
            return String.format(Locale.US, "#%d %.0fin/%.0fdeg%s", number, distance, angleDeg,
                    tier == 4 ? " opt" : "");
        }

        public int volleys() {
            int n = 0;
            for (int[] v : bySpeed.values()) n += v[2];
            return n;
        }

        /** "2275 4/4  2300 8/8 ..." */
        public String speeds() {
            StringBuilder sb = new StringBuilder();
            for (Map.Entry<Integer, int[]> e : bySpeed.entrySet()) {
                if (sb.length() > 0) sb.append(' ');
                sb.append(e.getKey()).append(':').append(e.getValue()[0]).append('/').append(e.getValue()[1]);
            }
            return sb.length() == 0 ? "none yet" : sb.toString();
        }
    }

    /** The next speed to try at a spot, and why; covered when nothing more is needed. */
    public static final class Suggestion {
        public final double rpm;
        public final String why;
        public final boolean covered;

        Suggestion(double rpm, String why, boolean covered) {
            this.rpm = rpm;
            this.why = why;
            this.covered = covered;
        }
    }

    private final List<Spot> spots = new ArrayList<>();
    private int loadedVolleys;
    private int loadedFiles;

    public ShotCoverage() {
        // Only spots the field has room for, with John turned to shoot (diagonal at 45 deg: his corners
        // reach about 12" out). 2026-11-02: 66" / 45 deg put his corners 5" past the blue wall.
        int n = 1;
        for (double[] s : SPOTS) {
            Spot spot = new Spot(n, s[0], s[1], (int) s[2], (int) s[3]);
            if (place(spot, HiveTags.cellX(false, true), HiveTags.hiveY(false), false, false)[3] <= MAX_SHIFT_IN) {
                spots.add(spot);
                n++;
            }
        }
    }

    /**
     * Distance and angle off the CELL axis {distance, deg} from a robot position to the NOMINAL up CELL
     * (HiveTags). The spots use this, from odometry, not the camera's CELL: the camera put the CELL up
     * to 6" off at steep angles with one tag in view, while from the wall start it matched the drawing.
     */
    public static double[] nominal(double x, double y, boolean audience, boolean red) {
        double cx = HiveTags.cellX(audience, true), cy = HiveTags.hiveY(red);
        return new double[]{Math.hypot(x - cx, y - cy), ShootingZone.offAxisDeg(x, y, cx, cy, audience)};
    }

    /** Reads every r*_john_shot_results_*.csv in the robot's log folder. */
    public void loadLogs() {
        File[] files = CsvLog.logDir().listFiles();   // this robot version's logs only
        if (files == null) return;
        Arrays.sort(files);
        for (File f : files) {
            if (f.getName().contains("_john_shot_results_") && f.getName().endsWith(".csv")) {
                loadFile(f);
            }
        }
    }

    private void loadFile(File f) {
        try (BufferedReader r = new BufferedReader(new FileReader(f))) {
            String header = r.readLine();
            if (header == null) return;
            List<String> cols = Arrays.asList(header.split(","));
            int iD = cols.indexOf("distance_in"), iA = cols.indexOf("off_axis_deg"), iR = cols.indexOf("rpm_set");
            int iM = cols.indexOf("made"), iB = cols.indexOf("balls"), iS = cols.indexOf("steps_done");
            int iX = cols.indexOf("x"), iY = cols.indexOf("y"), iC = cols.indexOf("cell"), iAl = cols.indexOf("alliance");
            if (iD < 0 || iA < 0 || iR < 0 || iM < 0) return;
            loadedFiles++;
            String line;
            while ((line = r.readLine()) != null) {
                String[] v = line.split(",", -1);
                try {
                    if (iS >= 0 && Integer.parseInt(v[iS].trim()) == 0) continue;   // nothing fired
                    int balls = iB >= 0 ? Integer.parseInt(v[iB].trim()) : 4;
                    double d = Double.parseDouble(v[iD]), a = Double.parseDouble(v[iA]);
                    if (iX >= 0 && iY >= 0 && iC >= 0 && iAl >= 0) {
                        // Odometry to the nominal CELL, the same as the spots (older rows logged the camera's CELL)
                        double[] na = nominal(Double.parseDouble(v[iX]), Double.parseDouble(v[iY]),
                                v[iC].trim().equals("audience"), v[iAl].trim().equals("red"));
                        d = na[0];
                        a = na[1];
                    }
                    if (add(d, a, Double.parseDouble(v[iR]), Integer.parseInt(v[iM].trim()), balls) != null) {
                        loadedVolleys++;
                    }
                } catch (RuntimeException ignored) {
                    // a short or bad row
                }
            }
        } catch (IOException ignored) {
            // unreadable: skip
        }
    }

    /** Adds a volley; returns its spot, or null if it is not near one. */
    public Spot add(double distance, double offAxisDeg, double rpm, int made, int balls) {
        Spot s = spotAt(distance, offAxisDeg);
        if (s != null) {
            int key = (int) (Math.round(rpm / 25.0) * 25);
            int[] v = s.bySpeed.get(key);
            if (v == null) {
                v = new int[3];
                s.bySpeed.put(key, v);
            }
            v[0] += made;
            v[1] += balls;
            v[2]++;
        }
        return s;
    }

    /** The spot this distance / angle belongs to, or null. */
    public Spot spotAt(double distance, double offAxisDeg) {
        Spot best = null;
        double bestScore = Double.POSITIVE_INFINITY;
        for (Spot s : spots) {
            double dd = Math.abs(distance - s.distance), da = Math.abs(Math.abs(offAxisDeg) - s.angleDeg);
            if (dd <= MATCH_IN && da <= MATCH_DEG) {
                double score = dd / MATCH_IN + da / MATCH_DEG;
                if (score < bestScore) {
                    bestScore = score;
                    best = s;
                }
            }
        }
        return best;
    }

    public Suggestion suggest(Spot s, double tableRpm) {
        if (s.bySpeed.isEmpty()) {
            return new Suggestion(round25(tableRpm), "first: table speed", false);
        }
        int best = -1;
        double bestRate = -1;
        int bestBalls = 0;
        for (Map.Entry<Integer, int[]> e : s.bySpeed.entrySet()) {
            double rate = e.getValue()[0] / (double) Math.max(1, e.getValue()[1]);
            if (rate > bestRate + 1e-9 || (Math.abs(rate - bestRate) < 1e-9 && e.getValue()[1] > bestBalls)) {
                best = e.getKey();
                bestRate = rate;
                bestBalls = e.getValue()[1];
            }
        }
        boolean low = false, high = false;
        int goodBalls = 0;
        for (Map.Entry<Integer, int[]> e : s.bySpeed.entrySet()) {
            double rate = e.getValue()[0] / (double) Math.max(1, e.getValue()[1]);
            if (rate <= EDGE_RATE && e.getKey() < best) low = true;
            if (rate <= EDGE_RATE && e.getKey() > best) high = true;
            if (rate >= GOOD_RATE) goodBalls += e.getValue()[1];
        }
        if (bestRate < GOOD_RATE) {   // no speed scores 90% yet: look lower (see MAX_LOWER_TRIES)
            int below = s.bySpeed.headMap(best).size();
            if (below < MAX_LOWER_TRIES) {
                return new Suggestion(s.bySpeed.firstKey() - STEP_RPM,
                        String.format(Locale.US, "no 90%% speed yet: lower (best %d at %.0f%%)", best, 100 * bestRate), false);
            }
        }
        if (goodBalls == 0) goodBalls = bestBalls;   // nothing scores 90% (a narrow window): the best speed's balls
        if (!low) {
            return new Suggestion(s.bySpeed.firstKey() - STEP_RPM, "lower: find short", false);
        }
        if (!high) {
            return new Suggestion(s.bySpeed.lastKey() + STEP_RPM, "higher: find long", false);
        }
        if (goodBalls < GOOD_BALLS) {
            return new Suggestion(best, String.format(Locale.US, "repeat best (%d/%d balls)",
                    goodBalls, GOOD_BALLS), false);
        }
        return new Suggestion(best, "COVERED (best " + best + ")", true);
    }

    public boolean covered(Spot s) {
        return suggest(s, 0).covered;
    }

    /**
     * A spot is left out when keeping John inside the walls would move it more than this (a small move
     * still counts as the spot: MATCH_IN). 54"/30, 50"/15 and 66"/45 need 1.6-2.1".
     */
    public static double MAX_SHIFT_IN = 2.5;
    /** Gap kept between John's corners and the walls. */
    public static double WALL_GAP_IN = 0.5;

    /**
     * Where to stand for a spot at this CELL: on the side of its axis toward our alliance wall, turned
     * to shoot, the whole robot inside the walls (the 48.5" spot is flush on the back wall).
     */
    public static Pose pose(Spot s, double cellX, double cellY, boolean audience, boolean red) {
        double[] p = place(s, cellX, cellY, audience, red);
        return new Pose(p[0], p[1], p[2]);
    }

    /** {x, y, heading, how far keeping the robot inside the walls moved it}. */
    private static double[] place(Spot s, double cellX, double cellY, boolean audience, boolean red) {
        double axis = audience ? 0.0 : Math.PI;
        double side = (audience ? 1.0 : -1.0) * (red ? -1.0 : 1.0);
        double a = axis + side * Math.toRadians(s.angleDeg);
        double x0 = cellX + s.distance * Math.cos(a);
        double y0 = cellY + s.distance * Math.sin(a);
        double heading = ShootingZone.shootingHeading(x0, y0, cellX, cellY);
        double c = Math.abs(Math.cos(heading)), sn = Math.abs(Math.sin(heading));
        double halfX = RobotGeometry.LENGTH_IN / 2.0 * c + RobotGeometry.WIDTH_IN / 2.0 * sn;
        double halfY = RobotGeometry.LENGTH_IN / 2.0 * sn + RobotGeometry.WIDTH_IN / 2.0 * c;
        double edge = FieldGeometry.WALL - WALL_GAP_IN;
        double x = Math.max(-edge + halfX, Math.min(edge - halfX, x0));
        double y = Math.max(-edge + halfY, Math.min(edge - halfY, y0));
        return new double[]{x, y, ShootingZone.shootingHeading(x, y, cellX, cellY), Math.hypot(x - x0, y - y0)};
    }

    /** The most useful uncovered spot, or the next uncovered one after {@code after} (cycling); null if all are covered. */
    public Spot nextUncovered(Spot after) {
        List<Spot> open = new ArrayList<>();
        for (Spot s : spots) {
            if (s.distance >= SKIP_UNDER_IN && !covered(s)) open.add(s);
        }
        if (open.isEmpty()) return null;
        // Most useful first (rank)
        open.sort((p, q) -> Integer.compare(p.rank, q.rank));
        if (after == null) return open.get(0);
        int i = open.indexOf(after);
        return open.get((i + 1) % open.size());
    }

    public int uncoveredCount() {
        int n = 0;
        for (Spot s : spots) if (s.distance >= SKIP_UNDER_IN && !covered(s)) n++;
        return n;
    }

    public int spotCount() {
        return spots.size();
    }

    public String loaded() {
        return String.format(Locale.US, "%d earlier volleys at test spots from %d results logs", loadedVolleys, loadedFiles);
    }

    private static double round25(double rpm) {
        return Math.round(rpm / 25.0) * 25.0;
    }
}
