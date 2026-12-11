package org.firstinspires.ftc.teamcode;

import java.util.TreeMap;

/**
 * Works out how far the Limelight (and the shooter, which is parallel to it) tilts up, and how high it is,
 * just by looking at tags 34-37. The raised cell's height and 30 degree tilt come from the Competition Manual, so:
 *   1. how tilted the tags LOOK gives the camera's angle,
 *   2. the camera's height must come out the same from every distance,
 *   3. that height has to be possible on an FTC robot.
 * It picks the angle that fits all three best. Only right when the 34-37 cell is UP, at its real height.
 */
class AutoAngle {
    static final double TAG_HEIGHT_IN = 49.7;
    double angleDeg = 43, heightIn = 13;       // starting guess, from a real Limelight reading on this robot
    double tagLookDeg = Double.NaN;            // what the tags' tilt alone says
    int samples = 0;

    private final TreeMap<Integer, double[]> bins = new TreeMap<>();   // distance -> {sum z, sum y, count}
    private final double[] looks = new double[400];

    /** One camera frame: tag position (inches; y down, z forward) and the tag's rotation about x, y, z (degrees). */
    void add(double yIn, double zIn, double rx, double ry, double rz) {
        double a = Math.toRadians(rx), b = Math.toRadians(ry), c = Math.toRadians(rz);
        // Which way the tag's own "up" points, as seen by the camera
        double ux = Math.sin(c) * Math.cos(a) - Math.cos(c) * Math.sin(b) * Math.sin(a);
        double uy = -Math.cos(c) * Math.cos(a) - Math.sin(c) * Math.sin(b) * Math.sin(a);
        double uz = -Math.cos(b) * Math.sin(a);
        double away = Math.sqrt(Math.max(0.01, 0.75 - ux * ux));       // cos(30)^2 = 0.75
        looks[samples % looks.length] = Math.toDegrees(Math.atan2(-uy, -uz) - Math.atan2(0.5, away));
        samples++;
        int key = (int) Math.round(Math.hypot(yIn, zIn) / 4);
        double[] s = bins.get(key);
        if (s == null) bins.put(key, s = new double[3]);
        s[0] += zIn; s[1] += yIn; s[2]++;
    }

    boolean solve() {
        if (samples < 60) return false;
        double[] sorted = java.util.Arrays.copyOf(looks, Math.min(samples, looks.length));
        java.util.Arrays.sort(sorted);
        tagLookDeg = sorted[sorted.length / 2];
        double best = 1e18;
        for (double ang = 15; ang <= 75; ang += 0.25) {
            double sn = Math.sin(Math.toRadians(ang)), cs = Math.cos(Math.toRadians(ang));
            double wSum = 1 / 16.0, hSum = 12 / 16.0;                  // camera height: expect 12 in, give or take 4
            for (double[] s : bins.values()) if (s[2] >= 8) {
                double h = TAG_HEIGHT_IN - (s[0] / s[2] * sn - s[1] / s[2] * cs);
                wSum += 1 / 2.25;
                hSum += h / 2.25;
            }
            double h = hSum / wSum, cost = (h - 12) * (h - 12) / 16;
            for (double[] s : bins.values()) if (s[2] >= 8) {
                double e = TAG_HEIGHT_IN - (s[0] / s[2] * sn - s[1] / s[2] * cs) - h;
                cost += e * e / 2.25;
            }
            // (120 - x) is the same tag flipped, a common AprilTag mix-up
            cost += Math.min(9, Math.pow(Math.min(Math.abs(ang - tagLookDeg), Math.abs(ang - (120 - tagLookDeg))) / 4, 2));
            if (cost < best) { best = cost; angleDeg = ang; heightIn = h; }
        }
        return true;
    }

    /** False = what the camera sees doesn't look like a raised hive cell, so don't trust the angle. */
    boolean trusted() {
        return samples >= 60 && Math.min(Math.abs(angleDeg - tagLookDeg), Math.abs(angleDeg - (120 - tagLookDeg))) < 10 && heightIn > 4 && heightIn < 20;
    }
}
