package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.List;
import java.util.PriorityQueue;

/**
 * Plans a drive route on the BIOBUZZ field (BiobuzzField frame, inches) that never goes through:
 *   - the perimeter walls (the robot centre stays WALL_KEEP in from the 70.5 in wall faces),
 *   - the HIVE frame / legs / foot bars (its 49.5 x 39 in base, padded by half a robot),
 *   - the 4 FLOWERS on the walls (padded by half a robot).
 * A* on a 3 in grid, then the route is shortened to the fewest straight legs that stay clear. Pure Java.
 */
final class FieldPlanner {
    static final double ROBOT_HALF = 9.5;                 // 18 in robot + a little
    static final double WALL_KEEP = 70.5 - ROBOT_HALF;    // centre within +-61
    static final double HIVE_X = 24.7 + ROBOT_HALF, HIVE_Y = 19.5 + ROBOT_HALF;
    static final double FLOWER_R = 3 + ROBOT_HALF + 1.5;
    static final double[][] FLOWERS = {{-23.5, 68.2}, {68.2, 23.5}, {23.5, -68.2}, {-68.2, -23.5}};
    static final double CELL = 3;
    static final int N = (int) Math.ceil(2 * 70.5 / CELL) + 1;

    private FieldPlanner() {}

    /** true if a robot centred here touches nothing. */
    static boolean free(double x, double y) {
        if (Math.abs(x) > WALL_KEEP || Math.abs(y) > WALL_KEEP) return false;
        if (Math.abs(x) < HIVE_X && Math.abs(y) < HIVE_Y) return false;
        for (double[] f : FLOWERS) if (Math.hypot(x - f[0], y - f[1]) < FLOWER_R) return false;
        return true;
    }

    /** A straight drive from a to b stays clear (checked every inch). */
    static boolean clear(double ax, double ay, double bx, double by) {
        int steps = (int) Math.ceil(Math.hypot(bx - ax, by - ay)) + 1;
        for (int i = 1; i <= steps; i++) {
            double f = (double) i / steps;
            if (!free(ax + f * (bx - ax), ay + f * (by - ay))) return false;
        }
        return true;
    }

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

    private static int idx(double v) { return (int) Math.round((v + 70.5) / CELL); }
    private static double pos(int i) { return i * CELL - 70.5; }

    /** Route from (sx, sy) to (gx, gy): list of waypoints ending at the goal, or null if there is no way. */
    static List<double[]> plan(double sx, double sy, double gx, double gy) {
        double[] s = nearestFree(sx, sy);
        if (s == null || !free(gx, gy)) return null;
        List<double[]> out = new ArrayList<>();
        if (clear(s[0], s[1], gx, gy)) {
            if (s[0] != sx || s[1] != sy) out.add(s);
            out.add(new double[]{gx, gy});
            return out;
        }
        int si = idx(s[0]), sj = idx(s[1]), gi = idx(gx), gj = idx(gy);
        double[] g = new double[N * N];
        int[] from = new int[N * N];
        boolean[] done = new boolean[N * N];
        java.util.Arrays.fill(g, Double.MAX_VALUE);
        java.util.Arrays.fill(from, -1);
        PriorityQueue<double[]> open = new PriorityQueue<>((a, b) -> Double.compare(a[0], b[0]));
        int start = si * N + sj, goal = gi * N + gj;
        g[start] = 0;
        open.add(new double[]{Math.hypot(gi - si, gj - sj), start});
        int[][] nb = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
        boolean found = false;
        while (!open.isEmpty()) {
            int c = (int) open.poll()[1];
            if (done[c]) continue;
            done[c] = true;
            if (c == goal) { found = true; break; }
            int ci = c / N, cj = c % N;
            for (int[] d : nb) {
                int ni = ci + d[0], nj = cj + d[1];
                if (ni < 0 || nj < 0 || ni >= N || nj >= N) continue;
                int n = ni * N + nj;
                if (done[n] || (n != goal && !free(pos(ni), pos(nj)))) continue;
                double ng = g[c] + Math.hypot(d[0], d[1]);
                if (ng < g[n]) { g[n] = ng; from[n] = c; open.add(new double[]{ng + Math.hypot(gi - ni, gj - nj), n}); }
            }
        }
        if (!found) return null;
        List<double[]> raw = new ArrayList<>();
        for (int c = goal; c != -1; c = from[c]) raw.add(0, new double[]{pos(c / N), pos(c % N)});
        raw.set(0, s);
        raw.set(raw.size() - 1, new double[]{gx, gy});
        // fewest straight legs that stay clear
        int i = 0;
        while (i < raw.size() - 1) {
            int j = raw.size() - 1;
            while (j > i + 1 && !clear(raw.get(i)[0], raw.get(i)[1], raw.get(j)[0], raw.get(j)[1])) j--;
            out.add(raw.get(j));
            i = j;
        }
        return out;
    }
}
