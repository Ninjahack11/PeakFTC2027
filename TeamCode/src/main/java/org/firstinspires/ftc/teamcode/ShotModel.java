package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.List;

/**
 * Distance -> shooter RPM.
 *
 * PHYSICS: the ball obeys  dv/dt = -g - k|v|v  (gravity + air drag). There is no exact formula for that, so we
 * integrate it numerically (Runge-Kutta 4), then search for the exit speed that passes through the middle of the opening.
 *
 * CALIBRATION: wheel grip can't be predicted, so RPM = rpmPerSpeed * exitSpeed, where rpmPerSpeed is a least-squares fit
 * to shots that really went in. With 3+ shots spread over 12+ inches it also fine-tunes the launch angle.
 */
class ShotModel {
    // ---------- Launch angle (measured on the robot) + exit height ----------
    static final double LAUNCH_ANGLE_DEG = 55;      // the shooter's real launch angle
    double baseAngleDeg = LAUNCH_ANGLE_DEG, exitHeightIn = 13;
    static final double EXIT_FWD_OF_PIVOT_IN = 3;    // ball exit point, in front of the turret pivot (~3 in: robot photos)

    // ---------- Wheel + counter-rollers (MEASURED) ----------
    // Big wheel 4 in across, below the ball. Three 2 in counter-rollers on top, side by side on one axle line, so they
    // touch the ball together and act as one surface. TickReader: 28 ticks per big-wheel turn, 18 per roller turn ->
    // the rollers turn 28/18 = 1.56x as fast, and their edge moves 1.56 x 2/4 = 0.78x as fast as the big wheel's edge.
    // A ball squeezed between two surfaces moving the same way leaves at their AVERAGE speed (0.89x the wheel's edge),
    // spinning with the DIFFERENCE: its bottom (big wheel) moves faster than its top -> backspin.
    static final double WHEEL_DIAMETER_MM = 4 * 25.4, ROLLER_DIAMETER_MM = 2 * 25.4, ROLLER_SPEED_RATIO = 28.0 / 18.0;
    static final double ROLLER_EDGE = ROLLER_SPEED_RATIO * ROLLER_DIAMETER_MM / WHEEL_DIAMETER_MM;
    // The ONE estimate: grip / squish losses. 0.9 made the field shots hit the tags (too slow, Dec 12); 1800 RPM is what
    // went in at ~2 ft -> 0.585 (+54% RPM). A saved make (operator CROSS / Auto Shooter RB) replaces this with the truth.
    // Dec 12 later: 0.585 OVERSHOT far and close once tracking was fixed (the "hit the tags" test had bad positions) -> 0.72 (-19% RPM)
    static final double NO_SLIP = 0.72;
    static final double GRIP = (1 + ROLLER_EDGE) / 2 * NO_SLIP;
    /** Ball spin speed at its surface / ball speed: (bottom - top) / (bottom + top) = 0.125 backspin. */
    static final double SPIN_RATIO = (1 - ROLLER_EDGE) / (1 + ROLLER_EDGE);

    // ---------- Ball with holes: about 24 g, Cd 0.35, 71 mm (estimates) -> rho*Cd*A/(2m) ----------
    static final double DRAG_PER_M = 0.035;

    // ---------- HIVE, from Competition Manual 9.6 + 9.9 (raised CELL, tilted 30 deg) ----------
    static final double LIP_HEIGHT_IN = 53.5, TILT = Math.toRadians(30);
    static final double TAG_TO_LIP_IN = 9.938 - 2.75;     // tag centers to the front of the cell, along its floor
    static final double AIM_UP_IN = 6.5;                  // aim this far up the 14 in opening
    static final double LOW_IN = 2.4, HIGH_IN = 10;       // safest lowest / highest entry for the ball's center

    static double heightOf(double up) { return LIP_HEIGHT_IN + up * Math.cos(TILT); }
    /** How far a point on the opening is from the tags, toward the robot. */
    static double outOf(double up) { return TAG_TO_LIP_IN * Math.cos(TILT) - up * Math.sin(TILT); }

    static final double MIN_IN = 24, MAX_IN = 180, STEP_IN = 2;
    static final double MAX_RPM = 2900;              // your measured kV says about 3000 is the wheel's top speed
    private static final double IN = 0.0254, G = 9.81;

    final List<double[]> shots = new ArrayList<>();  // {inches, rpm}
    double angleDeg = 43;
    double rpmPerSpeed;                              // RPM for each m/s of ball speed
    double worstMissRpm = 0;
    private final int n = (int) ((MAX_IN - MIN_IN) / STEP_IN) + 1;
    private final double[] mid = new double[n], lo = new double[n], hi = new double[n];

    ShotModel() { refit(); }

    private static void deriv(double vx, double vz, double[] out) {
        double sp = Math.sqrt(vx * vx + vz * vz);
        out[0] = -DRAG_PER_M * sp * vx;
        out[1] = -G - DRAG_PER_M * sp * vz;
    }

    /** Ball height (m, relative to the exit) when it has gone x meters. */
    static double heightAt(double speed, double angDeg, double x) {
        double a = Math.toRadians(angDeg), vx = speed * Math.cos(a), vz = speed * Math.sin(a), px = 0, pz = 0;
        final double dt = 0.01;
        double[] k1 = new double[2], k2 = new double[2], k3 = new double[2], k4 = new double[2];
        for (int i = 0; i < 400; i++) {
            deriv(vx, vz, k1);
            deriv(vx + dt / 2 * k1[0], vz + dt / 2 * k1[1], k2);
            deriv(vx + dt / 2 * k2[0], vz + dt / 2 * k2[1], k3);
            deriv(vx + dt * k3[0], vz + dt * k3[1], k4);
            double nx = px + dt * vx + dt * dt / 6 * (k1[0] + k2[0] + k3[0]);
            double nz = pz + dt * vz + dt * dt / 6 * (k1[1] + k2[1] + k3[1]);
            if (nx >= x) {
                double f = (x - px) / (nx - px);
                return pz + f * (nz - pz) + f * (1 - f) * dt * dt * G / 2;
            }
            px = nx; pz = nz;
            vx += dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
            vz += dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
            if (pz < -3) break;
        }
        return -99;
    }

    /** Exit speed (m/s) that enters the opening "up" inches above its lip, from a robot distIn away. NaN = impossible. */
    double speedFor(double distIn, double up, double angDeg) {
        double x = (distIn + outOf(AIM_UP_IN) - outOf(up)) * IN, z = (heightOf(up) - exitHeightIn) * IN;
        double a = 2, b = 15;
        if (heightAt(b, angDeg, x) < z) return Double.NaN;
        for (int i = 0; i < 24; i++) {
            double m = (a + b) / 2;
            if (heightAt(m, angDeg, x) < z) a = m; else b = m;
        }
        return b;
    }

    /** Least squares: the best rpmPerSpeed for this launch angle. Returns {rpmPerSpeed, squared error, worst error}. */
    private double[] fit(double ang) {
        double sv = 0, svr = 0, e2 = 0, worst = 0;
        double[] v = new double[shots.size()];
        for (int i = 0; i < v.length; i++) {
            v[i] = speedFor(shots.get(i)[0], AIM_UP_IN, ang);
            if (Double.isNaN(v[i])) return null;
            sv += v[i] * v[i];
            svr += v[i] * shots.get(i)[1];
        }
        double k = svr / sv;
        for (int i = 0; i < v.length; i++) {
            double e = k * v[i] - shots.get(i)[1];
            e2 += e * e;
            worst = Math.max(worst, Math.abs(e));
        }
        return new double[]{k, e2, worst};
    }

    /** Recalculates everything from the saved shots. Takes a moment, so only call it at INIT or after saving a shot. */
    void refit() {
        angleDeg = baseAngleDeg;
        rpmPerSpeed = 60 / (Math.PI * WHEEL_DIAMETER_MM / 1000 * GRIP);
        worstMissRpm = 0;
        if (!shots.isEmpty()) {
            double near = 1e9, far = 0;
            for (double[] s : shots) { near = Math.min(near, s[0]); far = Math.max(far, s[0]); }
            double[] best = fit(angleDeg);
            if (shots.size() >= 3 && far - near >= 12) {
                // Balance "fits the shots" (good to ~25 RPM) against "agrees with the camera" (good to ~3 deg)
                double bestCost = 1e18;
                for (double a = baseAngleDeg - 3; a <= baseAngleDeg + 3; a += 0.5) {   // angle is measured: only fine-tune
                    double[] f = fit(a);
                    if (f == null) continue;
                    double cost = f[1] / (25 * 25) + Math.pow((a - baseAngleDeg) / 3, 2);
                    if (cost < bestCost) { bestCost = cost; best = f; angleDeg = a; }
                }
            }
            if (best != null) { rpmPerSpeed = best[0]; worstMissRpm = best[2]; }
        }
        for (int i = 0; i < n; i++) {
            double d = MIN_IN + i * STEP_IN;
            mid[i] = speedFor(d, AIM_UP_IN, angleDeg) * rpmPerSpeed;
            lo[i] = speedFor(d, LOW_IN, angleDeg) * rpmPerSpeed;
            hi[i] = speedFor(d, HIGH_IN, angleDeg) * rpmPerSpeed;
        }
    }

    private double look(double[] t, double d) {
        if (!(d >= MIN_IN && d <= MAX_IN)) return Double.NaN;
        double f = (d - MIN_IN) / STEP_IN;
        int i = Math.min((int) f, n - 2);
        return t[i] + (f - i) * (t[i + 1] - t[i]);
    }

    double rpm(double distIn) { return look(mid, distIn); }       // NaN = can't make it from here
    double lowest(double distIn) { return look(lo, distIn); }     // below this it should fall short
    double highest(double distIn) { return look(hi, distIn); }    // above this it should go over

    boolean outsideTested(double d) {
        double near = 1e9, far = 0;
        for (double[] s : shots) { near = Math.min(near, s[0]); far = Math.max(far, s[0]); }
        return d < near - 12 || d > far + 12;
    }
}
