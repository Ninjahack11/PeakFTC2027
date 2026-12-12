package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/**
 * Shooter wheel speed control (PIDF) + automatic tuning.
 *
 * Wheel model:            V = kS + kV*w + kA*dw/dt                    (w = encoder ticks/sec)
 * Integrated over time:   INTEGRAL(V dt) = kS*t + kV*(ticks turned) + kA*(change in w)
 * The integrated form needs no noisy derivative, so kS, kV, kA come straight from least squares on a spin-up test.
 * P and I are then solved by pole placement for a critically damped loop:
 *   kA*s^2 + (kV + P)*s + I = 0  with both poles at -WN   ->   P = 2*WN*kA - kV,   I = WN^2*kA
 */
class FlywheelControl {
    static final double WN = 4;              // how aggressive (rad/s)
    static final double MAX_KP = 0.006, I_MAX = 0.15;
    static final double FULL_TPS = 150;      // this far below target = full power
    static final double OVER_TPS = 120;      // this far above target = power off
    // Shooting gains (Match TeleOp + Auto Shooter). Simulated over wheel inertia 1.2-3.5e-4 kg m^2, friction 0-1.2 V,
    // kV off by +-5%, battery 11.6-12.8 V, 20-40 ms loops, encoder noise: exit-speed error RMS 16.8 -> 9.4 RPM,
    // worst 50 -> 29 RPM, 1.60 -> 1.72 balls/s vs kP .0025 with the integral frozen while shooting.
    static final double SHOOT_KP = 0.003, SHOOT_KI = 0.003;
    // While feeding, the integral still learns, but only within this band: it removes the steady offset a P-only loop
    // leaves (battery, friction), and a ball's dip (bigger than this) can't wind it up.
    static final double I_BAND_TPS = 25;

    // All in motor power at 12 V
    double kS, kV, kP, kI;
    boolean tuned = false;
    String note = "";
    private double integral = 0, lastTarget = -1;

    FlywheelControl() {}

    double power(double target, double w, double dt, double volts, boolean feeding, double feedBoost) {
        if (target != lastTarget && Math.abs(target - lastTarget) > 40) integral = 0;
        lastTarget = target;
        double e = target - w;
        if (e > FULL_TPS) { integral = 0; return 1; }
        if (e < -OVER_TPS) { integral = 0; return 0; }
        double base = kS + kV * target + kP * e + (feeding ? feedBoost : 0);
        double scale = 12 / Math.max(volts, 9);
        double out = (base + integral) * scale;
        boolean stuckHigh = out >= 1 && e > 0, stuckLow = out <= 0 && e < 0;
        if ((!feeding || Math.abs(e) < I_BAND_TPS) && !stuckHigh && !stuckLow) {
            integral = Math.max(-I_MAX, Math.min(I_MAX, integral + kI * e * Math.min(dt, 0.1)));
        }
        return Math.max(0, Math.min(1, out));
    }

    void reset() { integral = 0; lastTarget = -1; }

    // ---------- Saved gains (peak_shooter.txt, shared with Auto Shooter) ----------
    static File gainsFile() { return AppUtil.getInstance().getSettingsFile("peak_shooter.txt"); }

    /** {kS, kV, kP, kI} as motor power at 12 V, or null if Shooter Tune has never been run. */
    static double[] loadSavedGains() {
        try {
            File f = gainsFile();
            if (!f.exists()) return null;
            for (String line : ReadWriteFile.readFile(f).split("\n")) {
                String[] p = line.trim().split(" ");
                if (p[0].equals("pid") && p.length >= 5)
                    return new double[]{Double.parseDouble(p[1]), Double.parseDouble(p[2]), Double.parseDouble(p[3]), Double.parseDouble(p[4])};
            }
        } catch (Exception ignored) { }
        return null;
    }

    /** Replaces the "pid" line in the saved file and keeps every other line (shots, camera angle). */
    static boolean saveGains(FlywheelControl w) {
        try {
            File f = gainsFile();
            StringBuilder out = new StringBuilder();
            out.append("pid ").append(w.kS).append(' ').append(w.kV).append(' ').append(w.kP).append(' ').append(w.kI).append('\n');
            if (f.exists()) for (String line : ReadWriteFile.readFile(f).split("\n"))
                if (!line.trim().isEmpty() && !line.trim().startsWith("pid ")) out.append(line.trim()).append('\n');
            ReadWriteFile.writeFileOrThrow(f, out.toString());
            return true;
        } catch (Exception e) {
            return false;
        }
    }

    // ---------- Auto-tune ----------
    private final List<double[]> data = new ArrayList<>();   // {t, integral of V, ticks, w}
    private double t = 0, vInt = 0;

    void startTune() { data.clear(); t = 0; vInt = 0; }

    void sample(double dt, double volts, double ticks, double w) {
        t += dt;
        vInt += volts * dt;
        if (w > 150) data.add(new double[]{t, vInt, ticks, w});
    }

    /** Solves for the gains. Returns false (and changes nothing) if the data makes no sense. */
    boolean finishTune() {
        if (data.size() < 60) { note = "not enough data: is the wheel spinning and the encoder plugged in?"; return false; }
        double[] z = data.get(0);
        double[] sol = null;
        for (int cols = 3; cols >= 2; cols--) {          // 3 = kV,kA,kS   2 = kV,kA (if friction came out negative)
            double[][] m = new double[cols][cols + 1];
            for (double[] d : data) {
                double[] c = {d[2] - z[2], d[3] - z[3], d[0] - z[0]};
                for (int i = 0; i < cols; i++) {
                    for (int j = 0; j < cols; j++) m[i][j] += c[i] * c[j];
                    m[i][cols] += c[i] * (d[1] - z[1]);
                }
            }
            sol = solve(m);
            if (sol != null && (cols == 2 || sol[2] >= 0)) break;
        }
        if (sol == null || !(sol[0] > 0.002 && sol[0] < 0.02) || !(sol[1] > 0)) { note = "bad result, kept the old gains"; return false; }
        double s = sol.length > 2 ? sol[2] : 0, e2 = 0, tot = 0;
        for (double[] d : data) {
            double p = sol[0] * (d[2] - z[2]) + sol[1] * (d[3] - z[3]) + s * (d[0] - z[0]);
            e2 += Math.pow(p - (d[1] - z[1]), 2);
            tot += Math.pow(d[1] - z[1], 2);
        }
        if (s > 3 || Math.sqrt(e2 / tot) > 0.05) { note = "test was too noisy, kept the old gains"; return false; }
        kV = sol[0] / 12;
        kS = s / 12;
        kP = Math.max(0.0005, Math.min(MAX_KP, (2 * WN * sol[1] - sol[0]) / 12));
        kI = WN * WN * sol[1] / 12;
        tuned = true;
        note = "done";
        reset();
        return true;
    }

    private static double[] solve(double[][] m) {
        int n = m.length;
        double[] scale = new double[n];                  // same size columns = accurate solve
        for (int i = 0; i < n; i++) scale[i] = Math.sqrt(Math.max(m[i][i], 1e-12));
        for (int i = 0; i < n; i++) { for (int j = 0; j < n; j++) m[i][j] /= scale[i] * scale[j]; m[i][n] /= scale[i]; }
        for (int c = 0; c < n; c++) {
            int p = c;
            for (int r = c + 1; r < n; r++) if (Math.abs(m[r][c]) > Math.abs(m[p][c])) p = r;
            if (Math.abs(m[p][c]) < 1e-9) return null;
            double[] sw = m[c]; m[c] = m[p]; m[p] = sw;
            for (int r = 0; r < n; r++) if (r != c) {
                double f = m[r][c] / m[c][c];
                for (int k = c; k <= n; k++) m[r][k] -= f * m[c][k];
            }
        }
        double[] out = new double[n];
        for (int i = 0; i < n; i++) out[i] = m[i][n] / m[i][i] / scale[i];
        return out;
    }
}
