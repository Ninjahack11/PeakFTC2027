package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.List;
import java.util.PriorityQueue;

/**
 * Plans a drive route on the BIOBUZZ field (BiobuzzField frame, inches) that never touches:
 *   - the perimeter walls (faces at +-70.75: the 141.5 in field),
 *   - the HIVE frame / legs / foot bars (its 49.5 x 39 in base),
 *   - the 4 FLOWERS on the walls.
 * The robot is an 18 in square. While it drives it can be turned any way, so the route keeps its CORNERS clear
 * (half-diagonal 12.7 in + margin). The goal itself is checked with the robot's real heading there (fits()), so spots
 * close to a wall work when the robot is square-ish to it. A* on a 3 in grid, then the fewest straight legs. Pure Java.
 */
final class FieldPlanner {
    static final double WALL = 70.75, HALF = 9.0, MARGIN = 0.75;
    static final double ROBOT_R = HALF * Math.sqrt(2) + MARGIN;          // any heading: corners clear by MARGIN
    static final double WALL_KEEP = WALL - ROBOT_R;                       // centre within +-57.3 (any heading)
    static final double HIVE_HX = 24.75, HIVE_HY = 19.5;                  // HIVE base half-size
    static final double FLOWER_RAD = 3;
    static final double[][] FLOWERS = {{-23.5, 68.2}, {68.2, 23.5}, {23.5, -68.2}, {-68.2, -23.5}};
    static final double CELL = 3, GOAL_NEAR_IN = 4.5;
    static final int N = (int) Math.ceil(2 * WALL / CELL) + 1;
    // kept for older callers: the padded HIVE box (any heading)
    static final double HIVE_X = HIVE_HX + ROBOT_R, HIVE_Y = HIVE_HY + ROBOT_R, FLOWER_R = FLOWER_RAD + ROBOT_R;

    private FieldPlanner() {}

    /** true if the robot centred here touches nothing, whatever way it faces. */
    static boolean free(double x, double y) {
        if (Math.abs(x) > WALL_KEEP || Math.abs(y) > WALL_KEEP) return false;
        // HIVE box grown by the robot's corner circle (rounded corners)
        double qx = Math.max(Math.abs(x) - HIVE_HX, 0), qy = Math.max(Math.abs(y) - HIVE_HY, 0);
        if (Math.hypot(qx, qy) < ROBOT_R) return false;
        for (double[] f : FLOWERS) if (Math.hypot(x - f[0], y - f[1]) < FLOWER_RAD + ROBOT_R) return false;
        return true;
    }

    /** true if the robot centred at (x, y) FACING h (rad) touches nothing (exact square footprint, MARGIN to spare). */
    static boolean fits(double x, double y, double h) {
        if (Double.isNaN(h)) return free(x, y);
        double c = Math.cos(h), s = Math.sin(h), ext = HALF * (Math.abs(c) + Math.abs(s)) + MARGIN;
        if (Math.abs(x) + ext > WALL || Math.abs(y) + ext > WALL) return false;
        // HIVE rectangle vs the turned square: separate on one of the 4 axes, or they touch
        double[][] axes = {{1, 0}, {0, 1}, {c, s}, {-s, c}};
        boolean apart = false;
        for (double[] a : axes) {
            double rRobot = HALF * (Math.abs(a[0] * c + a[1] * s) + Math.abs(-a[0] * s + a[1] * c));
            double rHive = HIVE_HX * Math.abs(a[0]) + HIVE_HY * Math.abs(a[1]);
            if (Math.abs(x * a[0] + y * a[1]) > rRobot + rHive + MARGIN) { apart = true; break; }
        }
        if (!apart) return false;
        for (double[] f : FLOWERS) {
            double dx = f[0] - x, dy = f[1] - y, u = dx * c + dy * s, v = -dx * s + dy * c;
            if (Math.hypot(Math.max(Math.abs(u) - HALF, 0), Math.max(Math.abs(v) - HALF, 0)) < FLOWER_RAD + MARGIN) return false;
        }
        return true;
    }

    /** A straight drive from a to b stays clear (checked every inch); the last few inches use the goal heading gh. */
    static boolean clear(double ax, double ay, double bx, double by, double gh) {
        int steps = (int) Math.ceil(Math.hypot(bx - ax, by - ay)) + 1;
        for (int i = 1; i <= steps; i++) {
            double f = (double) i / steps, px = ax + f * (bx - ax), py = ay + f * (by - ay);
            boolean nearGoal = Math.hypot(bx - px, by - py) <= GOAL_NEAR_IN;
            if (!(free(px, py) || (nearGoal && fits(px, py, gh)))) return false;
        }
        return true;
    }

    static boolean clear(double ax, double ay, double bx, double by) { return clear(ax, ay, bx, by, Double.NaN); }

    /** Nearest clear point (to start from, if the robot's centre is already just inside a padded zone). */
    static double[] nearestFree(double x, double y) {
        if (free(x, y)) return new double[]{x, y};
        for (double r = 1; r < 30; r += 1)
            for (int k = 0; k < 24; k++) {
                double a = k * Math.PI / 12, px = x + r * Math.cos(a), py = y + r * Math.sin(a);
                if (free(px, py)) return new double[]{px, py};
            }
        return null;
    }

    private static int idx(double v) { return (int) Math.round((v + WALL) / CELL); }
    private static double pos(int i) { return i * CELL - WALL; }

    static List<double[]> plan(double sx, double sy, double gx, double gy) { return plan(sx, sy, gx, gy, Double.NaN); }

    /** Route from (sx, sy) to (gx, gy), arriving facing gh (NaN = any): waypoints ending at the goal, or null. */
    static List<double[]> plan(double sx, double sy, double gx, double gy, double gh) {
        double[] s = nearestFree(sx, sy);
        if (s == null || !fits(gx, gy, gh)) return null;
        List<double[]> out = new ArrayList<>();
        if (clear(s[0], s[1], gx, gy, gh)) {
            if (s[0] != sx || s[1] != sy) out.add(s);
            out.add(new double[]{gx, gy});
            return out;
        }
        // A* to the free grid point nearest the goal from which the goal is a short, clear straight drive
        int si = idx(s[0]), sj = idx(s[1]);
        double[] g = new double[N * N];
        int[] from = new int[N * N];
        boolean[] done = new boolean[N * N];
        java.util.Arrays.fill(g, Double.MAX_VALUE);
        java.util.Arrays.fill(from, -1);
        PriorityQueue<double[]> open = new PriorityQueue<>((a, b) -> Double.compare(a[0], b[0]));
        int start = si * N + sj, end = -1;
        g[start] = 0;
        open.add(new double[]{Math.hypot(pos(si) - gx, pos(sj) - gy) / CELL, start});
        int[][] nb = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
        while (!open.isEmpty()) {
            int c = (int) open.poll()[1];
            if (done[c]) continue;
            done[c] = true;
            int ci = c / N, cj = c % N;
            if (Math.hypot(pos(ci) - gx, pos(cj) - gy) <= 2 * CELL && clear(pos(ci), pos(cj), gx, gy, gh)) { end = c; break; }
            for (int[] d : nb) {
                int ni = ci + d[0], nj = cj + d[1];
                if (ni < 0 || nj < 0 || ni >= N || nj >= N) continue;
                int n = ni * N + nj;
                if (done[n] || !free(pos(ni), pos(nj))) continue;
                double ng = g[c] + Math.hypot(d[0], d[1]);
                if (ng < g[n]) { g[n] = ng; from[n] = c; open.add(new double[]{ng + Math.hypot(pos(ni) - gx, pos(nj) - gy) / CELL, n}); }
            }
        }
        if (end < 0) return null;
        List<double[]> raw = new ArrayList<>();
        for (int c = end; c != -1; c = from[c]) raw.add(0, new double[]{pos(c / N), pos(c % N)});
        raw.set(0, s);
        raw.add(new double[]{gx, gy});
        // fewest straight legs that stay clear
        int i = 0;
        while (i < raw.size() - 1) {
            int j = raw.size() - 1;
            while (j > i + 1 && !clear(raw.get(i)[0], raw.get(i)[1], raw.get(j)[0], raw.get(j)[1], j == raw.size() - 1 ? gh : Double.NaN)) j--;
            out.add(raw.get(j));
            i = j;
        }
        return out;
    }
}
