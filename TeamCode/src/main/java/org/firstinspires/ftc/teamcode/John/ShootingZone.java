package org.firstinspires.ftc.teamcode.John;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.John.Vision.HiveTags;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.function.BiPredicate;

/**
 * Where John can shoot from at an up CELL, FTC field coordinates (inches). Distances are from the
 * robot center to the CELL's tag cluster center, seen from above (see HiveTags).
 *
 * The zone (tested 2026-10-23):
 *  - at most MAX_DISTANCE_IN from the CELL (2026-12-06: tested out to 64"; the walls let John reach
 *    about 70" at 45 deg, where the speed table was only extrapolated);
 *  - at least MIN_DISTANCE_IN (now 46", see there) from the CELL: centered on the C1 / C2 seam (about 35") was too
 *    close, and about 47" (r0157, a ball on the lower rim) too; C1 at 50.3" is fine;
 *  - at most MAX_OFF_AXIS_DEG between the line from the CELL to the robot and the way the CELL
 *    opening faces (outward along the arm: +X for an audience CELL, -X for a far CELL). The widest
 *    tested shot was from A1 at the audience wall (43.2 deg), rounded to 45; A2 (64 deg) is too
 *    angled. So an up far CELL can only be shot from the far half of the field.
 *
 * nearestSpot() finds the closest place inside the zone on our own half (MARGIN_IN / MARGIN_DEG
 * inside its edges, on the field at the shooting heading); route() goes around the HIVE frame to it,
 * on our side of it when it can.
 */
@Config("JohnShootingZone")
public class ShootingZone {

    /**
     * 48 (was 43.6, from the C1 / C2 seam test): volley 2 of r0157 from about 47" (picked at the old
     * minimum + MARGIN_IN) put a ball on the lower rim; from C1 at 50.3" all go in. nearestSpot()
     * now picks spots at 48 + MARGIN_IN = 50".
     * 46 since 2026-12-06 (new flywheel, Shot Calibration r3589 / r3591): every spot at 46" (0, 15, 30,
     * 38, 45 deg) had a speed that scored 90%+; at 42" two of four never did. nearestSpot() picks 48".
     */
    public static double MIN_DISTANCE_IN = 46.0;
    /**
     * The farthest tested (2026-12-06): 64" at 45 deg, 2500-2600 all in. Beyond it the speed table is
     * only extrapolated, so TeleOp / Auto move in rather than shoot from farther.
     */
    public static double MAX_DISTANCE_IN = 64.0;
    public static double MAX_OFF_AXIS_DEG = 45.0;
    /** How far inside the zone's edges nearestSpot() aims, so odometry error still lands inside. */
    public static double MARGIN_IN = 2.0;
    public static double MARGIN_DEG = 3.0;
    /**
     * Gap kept from the walls at the shooting heading. 3" (was 1"; same as JohnAuto.PARK_WALL_GAP_IN):
     * 2026-12-18 r4004, too close to the CELL near the blue wall, nearestSpot() picked a spot 1.1" from
     * the wall; with 1.5-3" of odometry error John hit the wall first, pushed 1.5" short of the spot
     * (under PathWatcher's 3" blocked limit) until A was let go, and an aim there could not turn 2.4 deg.
     */
    public static double WALL_MARGIN_IN = 3.0;
    /** How far beyond the minimum distance nearestSpot() looks. */
    public static double SEARCH_DEPTH_IN = 60.0;
    /**
     * The HIVE frame's outline seen from above (both HIVES, X -20 to 20, Y -25 to 25), and the extra room the
     * robot keeps from it when driving around it. At floor level only the two legs are solid (hiveLeg(),
     * nearHiveLeg()): robots drive under the HIVE along X. The routes (route(), squareRoute()) go around this
     * outline, or under the HIVE with ROUTE_UNDER_HIVE.
     */
    public static double HIVE_HALF_X = 20.0;
    public static double HIVE_HALF_Y = 25.0;
    /** 4 (was 2): the autonomous clipped a HIVE leg going around it (2026-10-24). */
    public static double HIVE_CLEARANCE_IN = 4.0;
    /**
     * The HIVE frame's legs (manual 9.6.1: two triangles, 38.95" deep at the base, 49.46" apart, joined by a
     * crossbar 44" up): along X from -HIVE_LEG_HALF_X to +HIVE_LEG_HALF_X, at Y = +-HIVE_LEG_Y (their outer
     * face) and HIVE_LEG_DEPTH_IN toward the middle. The depth is a guess for the tube: measure it.
     */
    public static double HIVE_LEG_HALF_X = 38.95 / 2.0;
    public static double HIVE_LEG_Y = 49.46 / 2.0;
    public static double HIVE_LEG_DEPTH_IN = 2.0;
    /**
     * The two triangles lean inward (49.46" apart at the base, the frame's widest point, narrower at the
     * top: manual figure 9-8). So from under the HIVE, John's top edge meets a sloping leg before his wheels
     * meet the base bar: the inside face is taken this much further in. Not needed from outside (the base
     * bar on the floor is met first). 4.5" = about 0.27" in per inch of height (estimated from the drawing)
     * at John's ~17" top: measure it (a plumb line from the leg at John's height to the base bar).
     */
    public static double HIVE_LEG_LEAN_IN = 4.5;
    /**
     * Routes may go under the HIVE (2026-12-20), between its legs along X, when that is shorter than around
     * it: in on the centerline Y 0 at one end, out at the other (underHive()). Off: around the whole
     * outline, as before. Clear of the legs by HIVE_CLEARANCE_IN beyond half the robot's diagonal (turning)
     * or half its longest side (squareRoute()'s square leg through the lane).
     */
    public static boolean ROUTE_UNDER_HIVE = true;

    /** squareRoute(): no leg shorter than this next to an entry / exit point (see dropShortLegs()). */
    public static double MIN_LEG_IN = 6.0;
    /**
     * The 4 FLOWERs on the perimeter walls (G304), one per wall, centered 24" from the wall's middle
     * (on a tile seam; red frame: the far wall at Y -24 = the B6 / C6 seam, the red wall at X 24, the
     * audience wall at Y 24, the blue wall at X -24; the set is the same in the blue frame). From the
     * field drawing (about 9 px per inch): about 7" along the wall, sticking out up to about 5" from
     * it; measure on a real field. Every route keeps the robot's center FLOWER_DEPTH_IN + half its
     * longest side + FLOWER_CLEARANCE_IN from the wall while beside one (2026-12-09: Plan B from C6
     * caught the far-wall FLOWER, then got around it on a PathWatcher retry). A route that ENDS
     * beside a FLOWER (a chosen shooting spot) is left alone.
     */
    public static boolean AVOID_FLOWERS = true;
    /** nearestSpot() with ownHalfOnly: the robot's edge at least this far from the middle line. */
    public static double OWN_HALF_MARGIN_IN = 1.0;
    public static double FLOWER_HALF_WIDTH_IN = 3.5;
    public static double FLOWER_DEPTH_IN = 5.0;
    public static double FLOWER_CLEARANCE_IN = 2.0;
    /** {wall axis (0: a wall at X = +-WALL, 1: at Y = +-WALL), its side (-1 / +1), the center along it}. */
    private static final double[][] FLOWERS = {{0, -1, -24}, {1, -1, 24}, {0, 1, 24}, {1, 1, -24}};

    private static final double FIELD_HALF = FieldGeometry.WALL;

    /** The FLOWERs, as FLOWERS above: {wall axis, side, center along the wall} (a copy). */
    public static double[][] flowers() {
        double[][] out = new double[FLOWERS.length][];
        for (int i = 0; i < FLOWERS.length; i++) {
            out[i] = FLOWERS[i].clone();
        }
        return out;
    }

    private ShootingZone() {}

    /**
     * Shooting distance: from the robot center (odometry) to the up CELL's NOMINAL place (HiveTags),
     * what the speed table is fitted on. Not the camera's CELL: it read 2-5 deg off and up to 3" short
     * at steep angles (2026-11-02, 119 volleys), while from the wall start it matched the drawing.
     */
    public static double shotDistance(double x, double y, boolean audienceCell, boolean red) {
        return distance(x, y, HiveTags.cellX(audienceCell, true), HiveTags.hiveY(red));
    }

    /** Horizontal distance from the robot center to the CELL. */
    public static double distance(double x, double y, double cellX, double cellY) {
        return Math.hypot(cellX - x, cellY - y);
    }

    /** Degrees between the line from the CELL to the robot and the way the CELL opening faces. */
    public static double offAxisDeg(double x, double y, double cellX, double cellY, boolean audienceCell) {
        double axis = audienceCell ? 0.0 : Math.PI;
        return Math.abs(Math.toDegrees(normalize(Math.atan2(y - cellY, x - cellX) - axis)));
    }

    /** Why a robot position cannot shoot at the CELL ("too close ...", "too angled ..."), or null if it can. */
    public static String problem(double x, double y, double cellX, double cellY, boolean audienceCell) {
        return problem(x, y, cellX, cellY, audienceCell, 0.0, 0.0);
    }

    /**
     * The same, but up to {@code toleranceIn} too close or {@code toleranceDeg} too angled still
     * counts as in range (against odometry noise right at the edge).
     */
    public static String problem(double x, double y, double cellX, double cellY, boolean audienceCell,
                                 double toleranceIn, double toleranceDeg) {
        double d = distance(x, y, cellX, cellY);
        if (d < MIN_DISTANCE_IN - toleranceIn) {
            return String.format(Locale.US, "too close (%.1f in, min %.1f)", d, MIN_DISTANCE_IN);
        }
        if (d > MAX_DISTANCE_IN + toleranceIn) {
            return String.format(Locale.US, "too far (%.1f in, max %.1f)", d, MAX_DISTANCE_IN);
        }
        double off = offAxisDeg(x, y, cellX, cellY, audienceCell);
        if (off > MAX_OFF_AXIS_DEG + toleranceDeg) {
            return String.format(Locale.US, "too angled (%.0f deg off the CELL axis, max %.0f)", off, MAX_OFF_AXIS_DEG);
        }
        return null;
    }

    /** Robot heading (radians) that points the shooter from (x, y) at the CELL. */
    public static double shootingHeading(double x, double y, double cellX, double cellY) {
        return normalize(RobotGeometry.headingToShoot(Math.atan2(cellY - y, cellX - x)));
    }

    /**
     * The closest pose to {@code from} inside the zone, MARGIN_IN / MARGIN_DEG inside its edges, on
     * our own half (red: Y <= 0, blue: Y >= 0) and on the field with the robot turned to shoot,
     * heading = shootingHeading; null if there is none.
     */
    public static Pose nearestSpot(Pose from, double cellX, double cellY, boolean audienceCell, boolean red) {
        return nearestSpot(from, cellX, cellY, audienceCell, red, true);
    }

    /**
     * The same; {@code ownHalfOnly} false searches the whole field (the TeleOp: the own-half rule
     * G402 is for the autonomous only).
     */
    public static Pose nearestSpot(Pose from, double cellX, double cellY, boolean audienceCell, boolean red,
                                   boolean ownHalfOnly) {
        return nearestSpot(from, cellX, cellY, audienceCell, red, ownHalfOnly, null);
    }

    /** The same, only spots (x, y) that {@code allowed} (may be null) accepts. */
    public static Pose nearestSpot(Pose from, double cellX, double cellY, boolean audienceCell, boolean red,
                                   boolean ownHalfOnly, BiPredicate<Double, Double> allowed) {
        double axis = audienceCell ? 0.0 : Math.PI;
        double maxOff = Math.max(0.0, MAX_OFF_AXIS_DEG - MARGIN_DEG);
        Pose best = null;
        double bestDistance = Double.POSITIVE_INFINITY;
        double rMax = Math.min(MIN_DISTANCE_IN + MARGIN_IN + SEARCH_DEPTH_IN, MAX_DISTANCE_IN - MARGIN_IN);
        for (double r = MIN_DISTANCE_IN + MARGIN_IN; r <= rMax; r += 1.0) {
            for (double off = -maxOff; off <= maxOff + 1e-9; off += 1.0) {
                double a = axis + Math.toRadians(off);
                double x = cellX + r * Math.cos(a);
                double y = cellY + r * Math.sin(a);
                double heading = shootingHeading(x, y, cellX, cellY);
                if ((ownHalfOnly && !onOwnHalf(y, heading, red)) || !onField(x, y, heading) || onFlower(x, y, heading)
                        || (allowed != null && !allowed.test(x, y))) {
                    continue;
                }
                double d = Math.hypot(x - from.x(), y - from.y());
                if (d < bestDistance) {
                    bestDistance = d;
                    best = new Pose(x, y, heading);
                }
            }
        }
        return best;
    }

    /**
     * The whole robot (turned to {@code heading}) on our own half, OWN_HALF_MARGIN_IN from the middle
     * line (red: Y <= 0, blue: Y >= 0). Was the center only: 2026-12-09 (r3636) volley 2 from
     * (59.4, 0.3), half the robot over the line in the AUTO (G402).
     */
    public static boolean onOwnHalf(double y, double heading, boolean red) {
        double c = Math.abs(Math.cos(heading));
        double s = Math.abs(Math.sin(heading));
        double halfY = RobotGeometry.LENGTH_IN / 2.0 * s + RobotGeometry.WIDTH_IN / 2.0 * c;
        return red ? y + halfY <= -OWN_HALF_MARGIN_IN : y - halfY >= OWN_HALF_MARGIN_IN;
    }

    /**
     * True when the robot at (x, y) with this heading would touch a FLOWER (FLOWER_*, with
     * FLOWER_CLEARANCE_IN): no shooting spot there (2026-12-09: TeleOp A picked spots on the B6 / C6
     * seam, against the far-wall FLOWER).
     */
    public static boolean onFlower(double x, double y, double heading) {
        if (!AVOID_FLOWERS) {
            return false;
        }
        double c = Math.abs(Math.cos(heading));
        double s = Math.abs(Math.sin(heading));
        double halfX = RobotGeometry.LENGTH_IN / 2.0 * c + RobotGeometry.WIDTH_IN / 2.0 * s + FLOWER_CLEARANCE_IN;
        double halfY = RobotGeometry.LENGTH_IN / 2.0 * s + RobotGeometry.WIDTH_IN / 2.0 * c + FLOWER_CLEARANCE_IN;
        for (double[] f : FLOWERS) {
            int n = (int) f[0];
            double side = f[1];
            // The FLOWER's box: from the wall FLOWER_DEPTH_IN in, FLOWER_HALF_WIDTH_IN each way along it
            double nIn = side * (FIELD_HALF - FLOWER_DEPTH_IN), nWall = side * FIELD_HALF;
            double nLo = Math.min(nIn, nWall), nHi = Math.max(nIn, nWall);
            double aLo = f[2] - FLOWER_HALF_WIDTH_IN, aHi = f[2] + FLOWER_HALF_WIDTH_IN;
            double rn = n == 0 ? x : y, ra = n == 0 ? y : x;
            double hn = n == 0 ? halfX : halfY, ha = n == 0 ? halfY : halfX;
            if (rn + hn > nLo && rn - hn < nHi && ra + ha > aLo && ra - ha < aHi) {
                return true;
            }
        }
        return false;
    }

    /** True when the robot at (x, y) with this heading is inside the walls (with WALL_MARGIN_IN). */
    public static boolean onField(double x, double y, double heading) {
        double c = Math.abs(Math.cos(heading));
        double s = Math.abs(Math.sin(heading));
        double halfX = RobotGeometry.LENGTH_IN / 2.0 * c + RobotGeometry.WIDTH_IN / 2.0 * s;
        double halfY = RobotGeometry.LENGTH_IN / 2.0 * s + RobotGeometry.WIDTH_IN / 2.0 * c;
        return Math.abs(x) <= FIELD_HALF - halfX - WALL_MARGIN_IN && Math.abs(y) <= FIELD_HALF - halfY - WALL_MARGIN_IN;
    }

    /**
     * Waypoints from {@code from} to {@code to} that keep the robot center out of the HIVE frame
     * grown by half the robot's diagonal (it may be turned any way on the way) plus
     * HIVE_CLEARANCE_IN: straight if that is clear,
     * else via one or two corners of that box (the shortest clear way), only corners on our own
     * half if that works, or under the HIVE when that is shorter (ROUTE_UNDER_HIVE). Includes both ends. Starting inside the grown box (right beside the
     * frame), it drives straight.
     */
    public static List<double[]> route(Pose from, Pose to, boolean red) {
        double grow = Math.hypot(RobotGeometry.LENGTH_IN, RobotGeometry.WIDTH_IN) / 2.0 + HIVE_CLEARANCE_IN;
        double hx = HIVE_HALF_X + grow;
        double hy = HIVE_HALF_Y + grow;
        double[] a = {from.x(), from.y()};
        double[] b = {to.x(), to.y()};
        if (inside(a, hx, hy) || !hits(a, b, hx, hy)) {
            return aroundFlowers(Arrays.asList(a, b));
        }
        double cx = hx + 1.0;
        double cy = hy + 1.0;
        double ours = red ? -cy : cy;
        List<double[]> around = shortestVia(a, b, new double[][]{{cx, ours}, {-cx, ours}}, hx, hy);
        if (around == null) {
            around = shortestVia(a, b, new double[][]{{cx, cy}, {cx, -cy}, {-cx, cy}, {-cx, -cy}}, hx, hy);
        }
        // Turning the whole way (TeleOp aims on the move): the lane keeps the diagonal clearance too
        List<double[]> under = underHive(a, b, grow);
        if (under != null && (around == null || pathLength(under) < pathLength(around))) {
            return aroundFlowers(under);
        }
        return aroundFlowers(around != null ? around : new ArrayList<>(Arrays.asList(a, b)));
    }

    /**
     * The way under the HIVE from a to b (ROUTE_UNDER_HIVE), or null: {a, in, out, b}, in and out on the
     * centerline Y 0 just past the legs' ends (X +-(HIVE_LEG_HALF_X + half the diagonal + HIVE_CLEARANCE_IN
     * + 1)), so John may turn anywhere outside the lane. Straight {a, b} when that line already clears the
     * legs by half the diagonal. Only for a and b beyond opposite ends of the HIVE. The leg from in to out
     * clears the legs by {@code laneGrow}; the others by half the diagonal + HIVE_CLEARANCE_IN.
     */
    private static List<double[]> underHive(double[] a, double[] b, double laneGrow) {
        if (!ROUTE_UNDER_HIVE) {
            return null;
        }
        double gD = Math.hypot(RobotGeometry.LENGTH_IN, RobotGeometry.WIDTH_IN) / 2.0 + HIVE_CLEARANCE_IN;
        double ex = HIVE_LEG_HALF_X + gD + 1.0;
        if (a[0] * b[0] >= 0 || Math.abs(a[0]) < ex || Math.abs(b[0]) < ex) {
            return null;
        }
        boolean straight = true;
        for (int side = -1; side <= 1; side += 2) {
            straight &= !hitsBox(a, b, grownLeg(side, gD));
        }
        if (straight) {
            return new ArrayList<>(Arrays.asList(a, b));
        }
        double[] in = {Math.signum(a[0]) * ex, 0.0};
        double[] out = {-in[0], 0.0};
        for (int side = -1; side <= 1; side += 2) {
            double[] legD = grownLeg(side, gD), legLane = grownLeg(side, laneGrow);
            if (insideBox(a, legD) || insideBox(b, legD)
                    || hitsBox(a, in, legD) || hitsBox(in, out, legLane) || hitsBox(out, b, legD)) {
                return null;
            }
        }
        return new ArrayList<>(Arrays.asList(a, in, out, b));
    }

    /** True when the route passes under the HIVE (through its outline between the legs). */
    public static boolean goesUnderHive(List<double[]> route) {
        for (int i = 1; i < route.size(); i++) {
            if (hits(route.get(i - 1), route.get(i), HIVE_LEG_HALF_X, HIVE_LEG_Y)) {
                return true;
            }
        }
        return false;
    }

    /** hiveLeg() grown by g on every side. */
    private static double[] grownLeg(int side, double g) {
        double[] l = hiveLeg(side);
        return new double[]{l[0] - g, l[1] + g, l[2] - g, l[3] + g};
    }

    private static double pathLength(List<double[]> pts) {
        double sum = 0;
        for (int i = 1; i < pts.size(); i++) {
            sum += length(pts.get(i - 1), pts.get(i));
        }
        return sum;
    }

    /**
     * The route with a detour around each FLOWER a leg would sweep (see FLOWER_*): out from the wall to
     * the safe line, along it past the FLOWER, then on. Detour points carry the rest of the leg's
     * point (squareRoute()'s square flag). Without AVOID_FLOWERS, or if the detour would still hit, the
     * leg stays as it was.
     */
    public static List<double[]> aroundFlowers(List<double[]> route) {
        if (!AVOID_FLOWERS || route.size() < 2) {
            return route;
        }
        double g = Math.max(RobotGeometry.LENGTH_IN, RobotGeometry.WIDTH_IN) / 2.0 + FLOWER_CLEARANCE_IN;
        List<double[]> out = new ArrayList<>();
        out.add(route.get(0));
        for (int i = 0; i < route.size() - 1; i++) {
            double[] p = out.get(out.size() - 1), q = route.get(i + 1);
            for (double[] f : FLOWERS) {
                int n = (int) f[0], al = 1 - n;
                double s = f[1];
                // The FLOWER grown by g (the robot's center must stay out of it), as an X / Y box
                double safe = s * (FIELD_HALF - FLOWER_DEPTH_IN - g);
                double lo = f[2] - FLOWER_HALF_WIDTH_IN - g, hi = f[2] + FLOWER_HALF_WIDTH_IN + g;
                double nLo = Math.min(safe, s * (FIELD_HALF + 10.0)), nHi = Math.max(safe, s * (FIELD_HALF + 10.0));
                double[] box = n == 0 ? new double[]{nLo, nHi, lo, hi} : new double[]{lo, hi, nLo, nHi};
                if (insideBox(q, box) || !hitsBox(p, q, box)) {
                    continue;
                }
                double off = safe - s * 0.5;   // just inside the safe line
                List<double[]> via = new ArrayList<>();
                double pa = p[al], qa = q[al];
                if (pa > lo && pa < hi) {
                    via.add(point(n, s * p[n] > s * off ? off : p[n], pa, q));   // straight out from the wall
                } else {
                    via.add(point(n, off, pa <= lo ? lo : hi, q));
                }
                if (!(qa > lo && qa < hi)) {
                    double[] w = point(n, off, qa <= lo ? lo : hi, q);
                    if (length(w, via.get(via.size() - 1)) > 0.5) {
                        via.add(w);
                    }
                }
                // No leg of a few inches (see dropShortLegs()): skip the corner past the FLOWER if it is
                // that close to the step out and the way on from there is clear anyway
                if (via.size() == 2 && length(via.get(0), via.get(1)) < MIN_LEG_IN && !hitsBox(via.get(0), q, box)) {
                    via.remove(1);
                }
                List<double[]> legs = new ArrayList<>();
                legs.add(p);
                legs.addAll(via);
                legs.add(q);
                boolean clear = true;
                for (int k = 0; k < legs.size() - 1 && clear; k++) {
                    // starting beside the FLOWER, the first leg is the step straight out from it
                    clear = (k == 0 && insideBox(p, box)) || !hitsBox(legs.get(k), legs.get(k + 1), box);
                }
                if (clear) {
                    for (double[] w : via) {
                        if (length(w, out.get(out.size() - 1)) > 0.5) {
                            out.add(w);
                        }
                    }
                }
                break;   // the FLOWERs are far apart: one per leg
            }
            out.add(q);
        }
        return out;
    }

    /** A detour point: {@code normal} across the wall, {@code along} it; the rest copied from {@code like}. */
    private static double[] point(int n, double normal, double along, double[] like) {
        double[] w = like.clone();
        w[n] = normal;
        w[1 - n] = along;
        return w;
    }

    /** box = {xMin, xMax, yMin, yMax}. */
    private static boolean insideBox(double[] p, double[] box) {
        return p[0] > box[0] && p[0] < box[1] && p[1] > box[2] && p[1] < box[3];
    }

    private static boolean hitsBox(double[] p, double[] q, double[] box) {
        double cx = (box[0] + box[1]) / 2.0, cy = (box[2] + box[3]) / 2.0;
        return clip(new double[]{p[0] - cx, p[1] - cy}, new double[]{q[0] - cx, q[1] - cy},
                (box[1] - box[0]) / 2.0, (box[3] - box[2]) / 2.0) != null;
    }

    /**
     * Like route(), for a robot that keeps square to the HIVE (heading a multiple of 90 deg, see
     * squareHeading()) while it is close to it: then it only needs half its longest side of room, not
     * half its diagonal, so it passes closer (2026-10-25: turning toward the CELL the whole way, the
     * drive to B6 swept John's corners 6-10" into A3 / A4, where robots may be parked). Each point is
     * {x, y, square}: square 1 when the leg ending there is driven square. The points where the route
     * enters and leaves the HIVE's side (the strip |x| < the diagonal-grown box when going along X,
     * |y| < it when going along Y) are added, so John turns square before it and turns on (to the end
     * heading, or toward the CELL) only once past the HIVE, not while still beside it. Without the
     * HIVE in the way, or starting inside the diagonal-grown box: route() with no square legs. Under the HIVE
     * when shorter (ROUTE_UNDER_HIVE): {a, in, out, b}, the lane leg (to out) square.
     */
    public static List<double[]> squareRoute(Pose from, Pose to, boolean red) {
        double gD = Math.hypot(RobotGeometry.LENGTH_IN, RobotGeometry.WIDTH_IN) / 2.0 + HIVE_CLEARANCE_IN;
        double gS = Math.max(RobotGeometry.LENGTH_IN, RobotGeometry.WIDTH_IN) / 2.0 + HIVE_CLEARANCE_IN;
        double hxD = HIVE_HALF_X + gD, hyD = HIVE_HALF_Y + gD;
        double hxS = HIVE_HALF_X + gS, hyS = HIVE_HALF_Y + gS;
        double[] a = {from.x(), from.y()};
        double[] b = {to.x(), to.y()};
        boolean alongX = Math.abs(b[0] - a[0]) >= Math.abs(b[1] - a[1]);
        List<double[]> via = null;
        if (!inside(a, hxD, hyD) && hits(a, b, hxD, hyD)) {
            double cx = hxS + 1.0;
            double cy = hyS + 1.0;
            double ours = red ? -cy : cy;
            if (alongX && a[0] * b[0] < 0 && Math.abs(a[0]) >= cx && Math.abs(b[0]) >= cx) {
                // From one end of the HIVE to the other: along its side, parallel to it, so John
                // does not drift toward the alliance wall on the way (a straight line would)
                double[] c1 = {Math.signum(a[0]) * cx, ours};
                double[] c2 = {-c1[0], ours};
                if (!hits(a, c1, hxS, hyS) && !hits(c1, c2, hxS, hyS) && !hits(c2, b, hxS, hyS)) {
                    via = Arrays.asList(a, c1, c2, b);
                }
            }
            if (via == null) {
                via = hits(a, b, hxS, hyS)
                        ? shortestVia(a, b, new double[][]{{cx, ours}, {-cx, ours}}, hxS, hyS)
                        : Arrays.asList(a, b);
            }
            if (via == null) {
                via = shortestVia(a, b, new double[][]{{cx, cy}, {cx, -cy}, {-cx, cy}, {-cx, -cy}}, hxS, hyS);
            }
            // Under the HIVE when shorter: square through the lane (turned square on the way to it)
            List<double[]> under = underHive(a, b, gS);
            if (under != null && (via == null || pathLength(under) < pathLength(via))) {
                List<double[]> out = new ArrayList<>();
                for (int i = 0; i < under.size(); i++) {
                    out.add(new double[]{under.get(i)[0], under.get(i)[1], under.size() == 4 && i == 2 ? 1 : 0});
                }
                return aroundFlowers(out);
            }
        }
        List<double[]> out = new ArrayList<>();
        if (via == null) {
            for (double[] p : route(from, to, red)) {
                out.add(new double[]{p[0], p[1], 0});
            }
            return out;
        }
        // First entry into / last exit from the HIVE's side along the route
        double sideX = alongX ? hxD : 1e6, sideY = alongX ? 1e6 : hyD;
        int entryLeg = -1, exitLeg = -1;
        double entryT = 0, exitT = 1;
        for (int k = 0; k < via.size() - 1; k++) {
            double[] c = clip(via.get(k), via.get(k + 1), sideX, sideY);
            if (c != null) {
                if (entryLeg < 0) {
                    entryLeg = k;
                    entryT = c[0];
                }
                exitLeg = k;
                exitT = c[1];
            }
        }
        add(out, a, 0, false);
        for (int k = 0; k < via.size() - 1; k++) {
            double[] p = via.get(k), q = via.get(k + 1);
            if (k == entryLeg) {
                add(out, lerp(p, q, entryT), 0, true);
            }
            if (k == exitLeg) {
                add(out, lerp(p, q, exitT), 1, true);
                add(out, q, 0, false);
            } else {
                add(out, q, k >= entryLeg && k < exitLeg ? 1 : 0, false);
            }
        }
        // The route ends exactly at b
        double[] last = out.get(out.size() - 1);
        last[0] = b[0];
        last[1] = b[1];
        dropShortLegs(out);
        List<double[]> result = new ArrayList<>();
        for (double[] q : out) {
            result.add(new double[]{q[0], q[1], q[2]});
        }
        return aroundFlowers(result);
    }

    /**
     * No legs of a few inches: Pedro moves on to the next leg before finishing one that short, and
     * PathWatcher then measures "off the path" against the wrong leg (2026-10-31, r0238 / r0239: the
     * exit point 2.5" past a corner gave a false PUSHED at 68 in/s and a skidding stop). An entry or
     * exit point closer than MIN_LEG_IN to a corner is dropped and the corner takes its role (John is
     * square from / until the corner); one next to the start or the end is dropped too (square from
     * the start / until the end).
     */
    private static void dropShortLegs(List<double[]> out) {
        for (int i = 1; i < out.size() - 1; i++) {
            double[] p = out.get(i);
            if (p[3] == 0) {
                continue;
            }
            double[] prev = out.get(i - 1), next = out.get(i + 1);
            boolean nearPrev = length(prev, p) < MIN_LEG_IN, nearNext = length(p, next) < MIN_LEG_IN;
            if (!nearPrev && !nearNext) {
                continue;
            }
            boolean entry = p[2] == 0;
            if (i == out.size() - 2 && nearNext) {
                next[2] = 1;   // an exit right before the end: square until the end
            } else if (entry && nearNext && i + 1 < out.size() - 1) {
                next[2] = 0;   // an entry right before a corner: the turn ends at the corner
            }
            out.remove(i);
            i--;
        }
    }

    /**
     * The square heading (a multiple of 90 deg) for squareRoute()'s square legs: the one that turns
     * least in total from {@code fromHeading} to it and on to {@code toHeading}.
     */
    public static double squareHeading(double fromHeading, double toHeading) {
        double best = 0, bestTurn = Double.POSITIVE_INFINITY;
        for (int k = 0; k < 4; k++) {
            double h = k * Math.PI / 2.0;
            double turn = Math.abs(wrap(h - fromHeading)) + Math.abs(wrap(toHeading - h));
            if (turn < bestTurn) {
                bestTurn = turn;
                best = h;
            }
        }
        return best;
    }

    private static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    /**
     * Adds a route point {x, y, square, split} ({@code split}: an entry / exit point, not a corner),
     * merging it into the last one when closer than half an inch.
     */
    private static void add(List<double[]> out, double[] p, int square, boolean split) {
        if (!out.isEmpty()) {
            double[] last = out.get(out.size() - 1);
            if (Math.hypot(p[0] - last[0], p[1] - last[1]) < 0.5) {
                last[2] = Math.max(last[2], square);
                return;
            }
        }
        out.add(new double[]{p[0], p[1], square, split ? 1 : 0});
    }

    private static double[] lerp(double[] p, double[] q, double t) {
        return new double[]{p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t};
    }

    /** The shortest clear way from a to b via one or two of the corners, or null. */
    private static List<double[]> shortestVia(double[] a, double[] b, double[][] corners, double hx, double hy) {
        List<double[]> best = null;
        double bestLength = Double.POSITIVE_INFINITY;
        for (double[] c1 : corners) {
            if (!hits(a, c1, hx, hy) && !hits(c1, b, hx, hy)) {
                double length = length(a, c1) + length(c1, b);
                if (length < bestLength) {
                    bestLength = length;
                    best = Arrays.asList(a, c1, b);
                }
            }
            for (double[] c2 : corners) {
                if (c2 == c1 || hits(a, c1, hx, hy) || hits(c1, c2, hx, hy) || hits(c2, b, hx, hy)) {
                    continue;
                }
                double length = length(a, c1) + length(c1, c2) + length(c2, b);
                if (length < bestLength) {
                    bestLength = length;
                    best = Arrays.asList(a, c1, c2, b);
                }
            }
        }
        return best;
    }

    private static boolean inside(double[] p, double hx, double hy) {
        return Math.abs(p[0]) < hx && Math.abs(p[1]) < hy;
    }

    /** True when the segment p-q passes through the inside of the box |x| < hx, |y| < hy. */
    private static boolean hits(double[] p, double[] q, double hx, double hy) {
        return clip(p, q, hx, hy) != null;
    }

    /** The part {t0, t1} of the segment p-q inside the box |x| < hx, |y| < hy, or null (Liang-Barsky). */
    private static double[] clip(double[] p, double[] q, double hx, double hy) {
        double dx = q[0] - p[0];
        double dy = q[1] - p[1];
        double t0 = 0.0;
        double t1 = 1.0;
        double[] pv = {-dx, dx, -dy, dy};
        double[] qv = {p[0] + hx, hx - p[0], p[1] + hy, hy - p[1]};
        for (int i = 0; i < 4; i++) {
            if (Math.abs(pv[i]) < 1e-12) {
                if (qv[i] <= 0) {
                    return null;
                }
            } else {
                double t = qv[i] / pv[i];
                if (pv[i] < 0) {
                    t0 = Math.max(t0, t);
                } else {
                    t1 = Math.min(t1, t);
                }
            }
        }
        return t1 - t0 > 1e-6 ? new double[]{t0, t1} : null;
    }

    private static double length(double[] p, double[] q) {
        return Math.hypot(q[0] - p[0], q[1] - p[1]);
    }

    private static double normalize(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    /**
     * One HIVE leg as solid for a robot: {xMin, xMax, yMin, yMax}, side -1 (Y < 0) or +1. Outer face at
     * HIVE_LEG_Y, inner face HIVE_LEG_DEPTH_IN + HIVE_LEG_LEAN_IN further in (the lean, see there).
     */
    public static double[] hiveLeg(int side) {
        double outer = side * HIVE_LEG_Y, inner = side * (HIVE_LEG_Y - HIVE_LEG_DEPTH_IN - HIVE_LEG_LEAN_IN);
        return new double[] {-HIVE_LEG_HALF_X, HIVE_LEG_HALF_X, Math.min(inner, outer), Math.max(inner, outer)};
    }

    /** True when the point (x, y) is within clearIn of either HIVE leg (hiveLeg()). Under the HIVE is fine. */
    public static boolean nearHiveLeg(double x, double y, double clearIn) {
        for (int side = -1; side <= 1; side += 2) {
            double[] l = hiveLeg(side);
            double dx = Math.max(0.0, Math.max(l[0] - x, x - l[1]));
            double dy = Math.max(0.0, Math.max(l[2] - y, y - l[3]));
            if (Math.hypot(dx, dy) < clearIn) return true;
        }
        return false;
    }
}
