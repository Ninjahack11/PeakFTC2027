package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ReadWriteFile;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/**
 * Shot planning for the autos, using Mahesh's CellShot physics and the SAME calibration the Auto Shooter test saves
 * (peak_shooter.txt "make2 <inches> <side deg> <rpm>" lines, grouped the same way, middle RPM per spot).
 *
 * The autos shoot from fixed, known field spots, so the distance and side angle come from the field coordinates
 * (Pedro pose) instead of the Limelight:
 *   BLUE up-CELL = the FAR (top) cell, opening faces +y (toward the top wall)
 *   RED  up-CELL = the AUDIENCE (bottom) cell, opening faces -y
 * Mouth centre = MOUTH_U in front of the HIVE centre line, at the cell's centre x (visualizer BIOBUZZ geometry).
 *
 * Call startInBackground() during INIT (the fit takes a few seconds on the Control Hub), then plan(...) per spot.
 */
class AutoShot {
    // Field geometry (inches, Pedro visualizer BIOBUZZ field): HIVE centre line y, and each up-CELL's centre x
    static final double HIVE_CY = 70.7, BLUE_CELL_X = 83.9, RED_CELL_X = 58.6;
    static final double GROUP_IN = 3, GROUP_DEG = 10;           // same grouping as the Auto Shooter test
    static final double FALLBACK_RPM = 1800;                    // only if the physics finds no shot at all

    static class Plan {
        double rpm = FALLBACK_RPM, halfWindowRpm = Double.NaN, turretAimDeg = 0, distIn, sideDeg;
        String note = "not solved";
        boolean robust = false, ok = false;
    }

    final CellShot shot = new CellShot();
    private final boolean blue;
    private final Pose[] spots;
    final Plan[] plans;
    volatile boolean ready = false;
    volatile String status = "starting";
    int calibrationSpots = 0;

    AutoShot(boolean blue, Pose... spots) {
        this.blue = blue;
        this.spots = spots;
        plans = new Plan[spots.length];
        for (int i = 0; i < spots.length; i++) plans[i] = new Plan();
        shot.exitHeightIn = TurretShooterTest.EXIT_HEIGHT_IN;
    }

    /** Load calibration, fit, and solve every spot on a background thread. */
    void startInBackground() {
        Thread t = new Thread(() -> {
            try {
                List<double[]> fitSpots = loadCalibration();
                calibrationSpots = fitSpots.size();
                status = fitSpots.isEmpty() ? "UNCALIBRATED (no saved makes): RPM is a guess" : "fitting " + fitSpots.size() + " spots...";
                String fitNote = fitSpots.isEmpty() ? "" : shot.fit(fitSpots);
                for (int i = 0; i < spots.length; i++) plans[i] = solve(spots[i]);
                status = fitSpots.isEmpty() ? "UNCALIBRATED: RPM is a guess. Calibrate in Auto Shooter (RB on makes)"
                        : "calibrated: " + fitNote;
            } catch (Exception e) {
                status = "shot planning failed (" + e.getMessage() + "): using " + (int) FALLBACK_RPM + " RPM";
            }
            ready = true;
        });
        t.setDaemon(true);
        t.start();
    }

    /** Distance (in) and side angle (deg) from a field point to the up-CELL mouth, in CellShot's frame. */
    double[] distSide(double fx, double fy) {
        double X = blue ? -(fx - BLUE_CELL_X) : (fx - RED_CELL_X);   // blue = red frame turned half a turn
        double Y = blue ? -(fy - HIVE_CY) : (fy - HIVE_CY);
        double dy = Y + CellShot.MOUTH_U;                            // < 0 = in front of the opening
        return new double[]{Math.hypot(X, dy), Math.toDegrees(Math.atan2(X, -dy))};
    }

    private Plan solve(Pose robot) {
        Plan p = new Plan();
        double[] ds = distSide(robot.x(), robot.y());
        p.distIn = ds[0];
        p.sideDeg = ds[1];
        // Turret: the bearing to the mouth centre, relative to the robot's heading (+ = left)
        double mx = blue ? BLUE_CELL_X : RED_CELL_X, my = HIVE_CY + (blue ? CellShot.MOUTH_U : -CellShot.MOUTH_U);
        double bearing = Math.toDegrees(Math.atan2(my - robot.y(), mx - robot.x()) - robot.heading());
        bearing = ((bearing + 180) % 360 + 360) % 360 - 180;
        if (Math.abs(p.sideDeg) >= 90) { p.note = "BEHIND the cell: no shot"; p.turretAimDeg = bearing; return p; }
        CellShot.Window w = shot.solveRobust(p.distIn, p.sideDeg);
        p.robust = w != null;
        if (w == null) w = shot.solve(p.distIn, p.sideDeg);
        if (w == null) { p.note = "no clean shot from here"; p.turretAimDeg = bearing; return p; }
        p.ok = true;
        p.rpm = shot.rpm(w);
        p.halfWindowRpm = shot.halfWindowRpm(w);
        p.turretAimDeg = bearing + w.aimMid();
        p.note = String.format("%.0f RPM +-%.0f%s", p.rpm, p.halfWindowRpm, p.robust ? "" : " (NOT robust: touchy spot)");
        return p;
    }

    /** The Auto Shooter's saved makes, grouped by spot, middle RPM of each group: {inches, side deg, rpm}. */
    private static List<double[]> loadCalibration() {
        List<double[]> makes = new ArrayList<>(), out = new ArrayList<>();
        File f = FlywheelControl.gainsFile();
        if (!f.exists()) return out;
        for (String line : ReadWriteFile.readFile(f).split("\n")) {
            String[] p = line.trim().split(" ");
            try {
                if (p[0].equals("make2") && p.length >= 4) makes.add(new double[]{Double.parseDouble(p[1]), Double.parseDouble(p[2]), Double.parseDouble(p[3])});
                if ((p[0].equals("shot") || p[0].equals("make")) && p.length >= 3) makes.add(new double[]{Double.parseDouble(p[1]), 0, Double.parseDouble(p[2])});
            } catch (NumberFormatException ignored) { }
        }
        boolean[] used = new boolean[makes.size()];
        for (int i = 0; i < makes.size(); i++) {
            if (used[i]) continue;
            double sumD = 0, sumS = 0, lo = 1e9, hi = -1e9;
            int n = 0;
            for (int j = i; j < makes.size(); j++) {
                double[] m = makes.get(j);
                if (used[j] || Math.abs(m[0] - makes.get(i)[0]) > GROUP_IN
                        || Math.abs(Math.abs(m[1]) - Math.abs(makes.get(i)[1])) > GROUP_DEG) continue;
                used[j] = true;
                sumD += m[0]; sumS += Math.abs(m[1]); lo = Math.min(lo, m[2]); hi = Math.max(hi, m[2]); n++;
            }
            out.add(new double[]{sumD / n, sumS / n, (lo + hi) / 2});
        }
        return out;
    }
}
