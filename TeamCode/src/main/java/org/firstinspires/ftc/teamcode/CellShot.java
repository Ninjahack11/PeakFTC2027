package org.firstinspires.ftc.teamcode;

import java.util.List;

/**
 * BIOBUZZ shot physics for the Auto Shooter, built on the MEASURED field geometry
 * (LILRINO71/biobuzz-shot-sim data/field.json, cross-checked there against an independent oracle).
 *
 * The up-CELL is a pentagonal prism (20 in wide, 14 in tall, shoulder 7.61 in, 12.04 in deep) on a HIVE arm tilted
 * 30 deg about a pivot 43.95 in up: lip 53.5 in, top 65.6 in. A shot only counts if the ball's centre crosses the open
 * end with the WHOLE ball clear of the rim, so close "rising" shots and far "falling" shots are both found.
 * Ball flight: RK4 with quadratic drag (C_D 0.45) and spin lift (C_L 0.20 x spin ratio) for POLLEN / NECTAR.
 *
 * solve(d, side) gives the exit-speed window and the aim window for the robot's exact spot.
 * RPM = rpmPerSpeed x exit speed. fit() learns rpmPerSpeed AND the real launch angle from shots that went in.
 * Not modelled: the HIVE frame legs / arm bar (shots from far to the side may clip them) and bounces.
 */
class CellShot {
    // ---- measured CELL geometry (inches), red up-CELL frame: it faces -y, its mouth centre at (0, -MOUTH_U) ----
    private static final double PZ = 43.95, SA = 0.5, CA = Math.sqrt(3) / 2;            // arm pivot height, tilt 30 deg
    private static final double A_IN = 9.42, A_OUT = 21.46, B0 = -1.3625, W2 = 10, SH = 7.61, HT = 14;
    private static final double RX = -W2, RY = HT - SH, RL2 = RX * RX + RY * RY, ROOFK = (HT - SH) / W2;
    static final double MOUTH_U = 16.49;            // mouth centre, horizontally out from the HIVE centre line
    /** Mouth centre is this far (horizontally, straight out of the cell) in front of the middle of its 4 tags. */
    static final double MOUTH_FWD_OF_TAGS_IN = 3.45;

    // ---- air and balls ----
    private static final double RHO = 1.2, CD = 0.45, CL_SLOPE = 0.20, G = 9.81, IN = 0.0254;

    // ---- the shooter (calibration changes launchDeg and rpmPerSpeed) ----
    double launchDeg = ShotModel.LAUNCH_ANGLE_DEG;
    double exitHeightIn = 12;
    double spin = 0;                                 // backspin ratio; unknown on this shooter, calibration absorbs it (<=40 RPM)
    double rpmPerSpeed = new ShotModel().rpmPerSpeed; // wheel RPM per m/s of ball speed: a GUESS until shots are saved
    boolean nectar = false;
    double worstMissRpm = 0;
    int fitGroups = 0;

    private double rIn, kd, kl0;

    CellShot() { setBall(false); }

    void setBall(boolean isNectar) {
        nectar = isNectar;
        double dIn = isNectar ? 91.948 / 25.4 : 2.80, massKg = (isNectar ? 0.091 : 0.055) * 0.45359237;
        rIn = dIn / 2;
        double area = Math.PI * Math.pow(rIn * IN, 2);
        kd = 0.5 * RHO * CD * area / massKg;
        kl0 = 0.5 * RHO * area / massKg * CL_SLOPE;
    }

    /** Result for one spot. Speeds in m/s; aim offsets in deg (+ = left of the line to the mouth centre). */
    static class Window {
        double d, side, vLo, vHi, aimLo, aimHi;
        double vMid() { return (vLo + vHi) / 2; }
        double aimMid() { return (aimLo + aimHi) / 2; }
        double aimHalf() { return (aimHi - aimLo) / 2; }
    }

    double rpm(Window w) { return w.vMid() * rpmPerSpeed; }
    double halfWindowRpm(Window w) { return (w.vHi - w.vLo) / 2 * rpmPerSpeed; }

    /** Robot shooter exit dIn inches (level) from the mouth centre, sideDeg to the side of straight-in. null = no clean shot. */
    Window solve(double dIn, double sideDeg) { return solve(dIn, sideDeg, launchDeg); }

    Window solve(double dIn, double sideDeg, double angleDeg) {
        double s = Math.toRadians(sideDeg);
        double x = dIn * Math.sin(s), y = -MOUTH_U - dIn * Math.cos(s);
        double yaw0 = Math.toDegrees(Math.atan2(-MOUTH_U - y, -x));
        // 1. every speed that goes in at the aim straight at the mouth centre; keep the widest band
        double bestLo = -1, bestHi = -1, lo = -1, prev = -1;
        for (double v = 2.5; v <= 11.0001; v += 0.05) {
            boolean in = shoot(x, y, angleDeg, yaw0, v);
            if (in && lo < 0) lo = v;
            if (!in && lo >= 0) {
                if (prev - lo > bestHi - bestLo) { bestLo = lo; bestHi = prev; }
                lo = -1;
            }
            if (in) prev = v;
        }
        if (lo >= 0 && prev - lo > bestHi - bestLo) { bestLo = lo; bestHi = prev; }
        if (bestLo < 0) return null;
        // 2. sharpen both edges (bisection)
        double a = bestLo - 0.05, b = bestLo;
        for (int i = 0; i < 6; i++) { double m = (a + b) / 2; if (shoot(x, y, angleDeg, yaw0, m)) b = m; else a = m; }
        double vLo = b;
        a = bestHi; b = bestHi + 0.05;
        for (int i = 0; i < 6; i++) { double m = (a + b) / 2; if (shoot(x, y, angleDeg, yaw0, m)) a = m; else b = m; }
        double vHi = a;
        // 3. aim window at the middle speed
        double vm = (vLo + vHi) / 2, aLo = 99, aHi = -99;
        for (double o = -12; o <= 12.0001; o += 0.25) if (shoot(x, y, angleDeg, yaw0 + o, vm)) { aLo = Math.min(aLo, o); aHi = Math.max(aHi, o); }
        Window w = new Window();
        w.d = dIn; w.side = sideDeg; w.vLo = vLo; w.vHi = vHi;
        w.aimLo = aLo > aHi ? 0 : aLo; w.aimHi = aLo > aHi ? 0 : aHi;
        return w;
    }

    static final double ROBUST_DEG = 0.5, ROBUST_IN = 1.0, ROBUST_SIDE = 3;

    /**
     * The shot that still goes in if the launch angle is off by ROBUST_DEG, the distance by ROBUST_IN or the side angle
     * by ROBUST_SIDE: the overlap of all their windows. null = this spot is too touchy (a small error flips the arc).
     */
    Window solveRobust(double dIn, double sideDeg) {
        Window w = solve(dIn, sideDeg);
        if (w == null) return null;
        double[][] nudges = {{-ROBUST_DEG, 0, 0}, {ROBUST_DEG, 0, 0}, {0, -ROBUST_IN, 0}, {0, ROBUST_IN, 0}, {0, 0, -ROBUST_SIDE}, {0, 0, ROBUST_SIDE}};
        for (double[] n : nudges) {
            Window o = solve(Math.max(1, dIn + n[1]), sideDeg + n[2], launchDeg + n[0]);
            if (o == null) return null;
            w.vLo = Math.max(w.vLo, o.vLo);
            w.vHi = Math.min(w.vHi, o.vHi);
            w.aimLo = Math.max(w.aimLo, o.aimLo);
            w.aimHi = Math.min(w.aimHi, o.aimHi);
            if (w.vLo >= w.vHi || w.aimLo >= w.aimHi) return null;
        }
        return w;
    }

    /** One ball. true = through the mouth without touching the rim or the CELL. */
    boolean shoot(double x, double y, double angDeg, double yawDeg, double v) {
        double t = Math.toRadians(angDeg), p = Math.toRadians(yawDeg), cx = Math.cos(p), cy = Math.sin(p);
        double rho = 0, z = 0, vr = v * Math.cos(t), vz = v * Math.sin(t), wr = spin * v, dt = 0.0025;
        double[] k1 = new double[2], k2 = new double[2], k3 = new double[2], k4 = new double[2];
        for (int i = 0; i < 1000; i++) {
            acc(vr, vz, wr, k1);
            acc(vr + dt / 2 * k1[0], vz + dt / 2 * k1[1], wr, k2);
            acc(vr + dt / 2 * k2[0], vz + dt / 2 * k2[1], wr, k3);
            acc(vr + dt * k3[0], vz + dt * k3[1], wr, k4);
            rho += dt * vr + dt * dt / 6 * (k1[0] + k2[0] + k3[0]);
            z += dt * vz + dt * dt / 6 * (k1[1] + k2[1] + k3[1]);
            vr += dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
            vz += dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
            double X = x + rho / IN * cx, Y = y + rho / IN * cy, Z = exitHeightIn + z / IN;
            double u = -Y, a = u * CA + (Z - PZ) * SA, b = -u * SA + (Z - PZ) * CA, q = Math.abs(X);
            if (shellDist(q, a, b) < rIn) return false;                                   // touched the rim / CELL
            if (a < A_OUT - rIn && inside(q, b - B0) && Math.sqrt(dEdge2(q, b - B0)) >= rIn) return true;
            if (Z < 0 || (vz < 0 && Z < 30) || rho / IN > 200) return false;
        }
        return false;
    }

    private void acc(double vr, double vz, double wr, double[] out) {
        double sp = Math.sqrt(vr * vr + vz * vz), s = sp > 1e-9 ? Math.min(1, Math.abs(wr) / sp) * Math.signum(wr) : 0, kl = kl0 * s;
        out[0] = -kd * sp * vr - kl * sp * vz;
        out[1] = -G - kd * sp * vz + kl * sp * vr;
    }

    // pentagon in (q = |w|, B = b - b0)
    private static boolean inside(double q, double B) { return B >= 0 && q <= W2 && B <= HT - ROOFK * q; }
    private static double dEdge2(double q, double B) {
        double dx = q > W2 ? q - W2 : 0, d = dx * dx + B * B;
        double ex = q - W2, ey = B < 0 ? -B : (B > SH ? B - SH : 0), d2 = ex * ex + ey * ey;
        if (d2 < d) d = d2;
        double px = q - W2, py = B - SH, t = Math.max(0, Math.min(1, (px * RX + py * RY) / RL2));
        double fx = px - t * RX, fy = py - t * RY;
        d2 = fx * fx + fy * fy;
        return Math.min(d, d2);
    }
    private static double dPoly(double q, double b) { double B = b - B0; return inside(q, B) ? 0 : Math.sqrt(dEdge2(q, B)); }
    private static double shellDist(double q, double a, double b) {
        double f = a - A_OUT, de = Math.sqrt(dEdge2(q, b - B0));
        if (f > 0) return Math.hypot(de, f);
        if (f >= -(A_OUT - A_IN)) return inside(q, b - B0) ? de : dPoly(q, b);
        return Math.hypot(dPoly(q, b), f + (A_OUT - A_IN));
    }

    /**
     * Calibration. spots = {distance in, side deg, middle RPM that went in}. Finds the launch angle (within +-3 deg of
     * the measured one) and the RPM scale that best explain them. One spot can only fix the scale. Slow (seconds on
     * the Control Hub): run it off the main loop. Returns a short note.
     */
    String fit(List<double[]> spots) {
        fitGroups = spots.size();
        if (spots.isEmpty()) { worstMissRpm = 0; return "no shots saved"; }
        double base = ShotModel.LAUNCH_ANGLE_DEG, bestAng = launchDeg, bestScale = rpmPerSpeed, bestCost = Double.MAX_VALUE, bestWorst = 0;
        // 2+ spots: search the launch angle +-3 deg in 0.25 deg steps (1 spot can only fix the RPM scale)
        double[] angles;
        if (spots.size() >= 2) { angles = new double[25]; for (int i = 0; i < 25; i++) angles[i] = base - 3 + 0.25 * i; }
        else angles = new double[]{base};
        for (double ang : angles) {
            double[] v = new double[spots.size()];
            double sv = 0, svr = 0;
            int ok = 0;
            for (int i = 0; i < spots.size(); i++) {
                Window w = solve(spots.get(i)[0], spots.get(i)[1], ang);
                v[i] = w == null ? Double.NaN : w.vMid();
                if (w != null) { sv += v[i] * v[i]; svr += v[i] * spots.get(i)[2]; ok++; }
            }
            if (ok == 0) continue;
            double scale = svr / sv, cost = 0, worst = 0;
            for (int i = 0; i < spots.size(); i++) {
                double e = Double.isNaN(v[i]) ? 400 : spots.get(i)[2] - scale * v[i];   // "can't go in" counts as a big miss
                cost += e * e;
                worst = Math.max(worst, Math.abs(e));
            }
            cost += 2 * (ang - base) * (ang - base);    // tie-break toward the measured angle
            if (cost < bestCost) { bestCost = cost; bestAng = ang; bestScale = scale; bestWorst = worst; }
        }
        launchDeg = bestAng;
        rpmPerSpeed = bestScale;
        worstMissRpm = bestWorst;
        return String.format("launch %.0f deg, %.1f RPM per m/s, worst miss %.0f RPM", launchDeg, rpmPerSpeed, worstMissRpm);
    }
}
