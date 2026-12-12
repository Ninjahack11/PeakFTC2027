package org.firstinspires.ftc.teamcode;

import java.util.List;

/**
 * Where the robot is ON THE FIELD (BiobuzzField frame, inches / radians), from the Pinpoint plus every HIVE tag the
 * Limelight sees, assuming the tags are where the HIVEs put them.
 *
 *   field pose = (odometry pose) mapped through a correction (rotation dTh, shift dX, dY)
 *
 * Each camera frame: (1) matched to the odometry pose at the moment the picture was TAKEN (camera delay),
 * (2) tag heights tell each HIVE's tilt (learns the camera height itself from the match-start tilt),
 * (3) the tags' field positions give where the camera was, so where the robot was, (4) the correction moves part
 * of the way toward that (big jumps must repeat before they are believed). With 2+ tags it also learns which way the
 * tags are numbered across the CELL and slowly fixes the heading.
 *
 * Pure Java (no FTC classes) so the same code runs in the simulations.
 */
class FieldLocalizer {
    /** One tag in one frame, relative to the camera, LEVEL (camera tilt already removed): inches. */
    static class Obs {
        int id; double fwd, left, up;
        Obs(int id, double fwd, double left, double up) { this.id = id; this.fwd = fwd; this.left = left; this.up = up; }
    }

    // ---- tuning ----
    static final double POS_GAIN = 0.35;          // how far each good frame pulls the position (1 = jump to it)
    static final double HEAD_GAIN = 0.03;         // heading pull per good 3+ tag frame (heading comes mostly from the IMU)
    static final double HEAD_GAIN_FIRST = 0.3;    // ...while the heading is still unknown
    static final double OUTLIER_IN = 15;          // a fix this far from where we think we are is suspicious...
    static final int OUTLIER_FRAMES = 6;          // ...unless it happens this many frames in a row
    static final double MAX_RANGE_IN = 150;
    static final double MAX_TURN_DEG_S = 120;     // ignore frames while spinning faster than this (blur + timing)
    static final int TIP_FRAMES = 4;              // frames in a row before believing a HIVE tipped
    static final int ORDER_VOTES = 10;

    // ---- state ----
    double dX = 0, dY = 0, dTh = 0;               // odometry -> field correction
    boolean posKnown = false, headKnown = false;
    int sigmaRed = BiobuzzField.RED_START_SIGMA, sigmaBlue = BiobuzzField.BLUE_START_SIGMA;
    /** false = the caller sets each HIVE's tilt itself (Match TeleOp: the tags it can see = the up CELL). */
    boolean useHeightVotes = true;
    double camHeightIn = Double.NaN;              // learned (or set it if measured)
    private double camHSum = 0; private int camHN = 0;
    int wSign = 0;                                // tag order across the CELL: 0 = not known yet
    private int orderVotes = 0, outliers = 0, tipRed = 0, tipBlue = 0, headFrames = 0;
    int fixes = 0, rejected = 0, lastTags = 0;
    double lastResidualIn = 0, lastJumpIn = 0;
    String note = "no tags yet";

    // ---- odometry history (for camera delay) ----
    private static final int N = 128;
    private final double[] ht = new double[N], hx = new double[N], hy = new double[N], hh = new double[N], hr = new double[N];
    private int head = 0, count = 0;
    double ox, oy, oh, turnRateDegS;               // latest odometry

    /** Call every loop: odometry pose in inches / radians (any start), turn rate deg/s, time ms. */
    void odom(double tMs, double x, double y, double h, double rateDegS) {
        ox = x; oy = y; oh = h; turnRateDegS = rateDegS;
        ht[head] = tMs; hx[head] = x; hy[head] = y; hh[head] = h; hr[head] = rateDegS;
        head = (head + 1) % N; count = Math.min(count + 1, N);
    }

    /** Optional: the robot's field pose is known (e.g. start spot or end of auto). */
    void setFieldPose(double fx, double fy, double fh) {
        dTh = BiobuzzField.wrap(fh - oh);
        double c = Math.cos(dTh), s = Math.sin(dTh);
        dX = fx - (c * ox - s * oy);
        dY = fy - (s * ox + c * oy);
        posKnown = true; headKnown = true;
    }

    /** Only the heading is known (robot placed facing a known way at START). */
    void setFieldHeading(double fh) {
        double[] p = field(ox, oy, oh);
        dTh = BiobuzzField.wrap(fh - oh);
        double c = Math.cos(dTh), s = Math.sin(dTh);
        dX = p[0] - (c * ox - s * oy);
        dY = p[1] - (s * ox + c * oy);
        headKnown = true;
    }

    double[] field(double x, double y, double h) {
        double c = Math.cos(dTh), s = Math.sin(dTh);
        return new double[]{c * x - s * y + dX, s * x + c * y + dY, BiobuzzField.wrap(h + dTh)};
    }

    /** Field pose -> odometry frame {x, y, heading} (to drive there with a path in odometry coordinates). */
    double[] toOdom(double fx, double fy, double fh) {
        double c = Math.cos(-dTh), s = Math.sin(-dTh), x = fx - dX, y = fy - dY;
        return new double[]{c * x - s * y, s * x + c * y, BiobuzzField.wrap(fh - dTh)};
    }

    /** Current field pose {x, y, heading}. */
    double[] pose() { return field(ox, oy, oh); }

    int sigma(boolean redHive) { return redHive ? sigmaRed : sigmaBlue; }

    /** Odometry pose at time t (linear between samples). */
    private double[] odomAt(double t) {
        if (count == 0) return new double[]{ox, oy, oh, turnRateDegS};
        int newest = (head - 1 + N) % N;
        for (int k = 0; k < count - 1; k++) {
            int i = (newest - k + N) % N, j = (i - 1 + N) % N;
            if (ht[j] <= t) {
                double f = ht[i] == ht[j] ? 0 : (t - ht[j]) / (ht[i] - ht[j]);
                f = Math.max(0, Math.min(1, f));
                return new double[]{hx[j] + f * (hx[i] - hx[j]), hy[j] + f * (hy[i] - hy[j]),
                        hh[j] + f * BiobuzzField.wrap(hh[i] - hh[j]), hr[i]};
            }
        }
        int oldest = (head - count + N) % N;
        return new double[]{hx[oldest], hy[oldest], hh[oldest], hr[oldest]};
    }

    /**
     * One camera frame. captureMs = when the picture was taken (now - Limelight staleness - latency).
     * turretRad = turret angle at that moment (+ = left), camera on the turret: fwdOfPivotIn in front of the pivot,
     * pivot at (pivotFwdIn, pivotLeftIn) from the robot centre. camYawRad = camera aimed this much left of the turret.
     */
    void frame(double captureMs, List<Obs> obs, double turretRad, double pivotFwdIn, double pivotLeftIn,
               double fwdOfPivotIn, double camYawRad) {
        lastTags = 0;
        if (obs.isEmpty()) return;
        double[] o = odomAt(captureMs);
        if (Math.abs(o[3]) > MAX_TURN_DEG_S) { note = "spinning: frame skipped"; return; }

        // ---- 1. HIVE tilt from tag heights (and learn the camera height from the match-start tilt) ----
        double[] hRed = {0, 0}, hBlue = {0, 0};     // {sum of heights, count}
        for (Obs t : obs) {
            if (!BiobuzzField.isTag(t.id) || Math.hypot(t.fwd, t.left) > MAX_RANGE_IN) continue;
            if (Double.isNaN(camHeightIn)) {
                boolean upNow = BiobuzzField.sideOf(t.id) == sigma(BiobuzzField.isRedHive(t.id));
                camHSum += BiobuzzField.tagZ(upNow) - t.up;
                camHN++;
                continue;
            }
            double z = camHeightIn + t.up;
            boolean up = z > BiobuzzField.UP_DOWN_SPLIT_Z;
            int voteSigma = up ? BiobuzzField.sideOf(t.id) : -BiobuzzField.sideOf(t.id);
            double[] acc = BiobuzzField.isRedHive(t.id) ? hRed : hBlue;
            acc[0] += voteSigma; acc[1]++;
        }
        if (Double.isNaN(camHeightIn) && camHN >= 20) camHeightIn = camHSum / camHN;
        if (useHeightVotes) {
            tipRed = vote(hRed, true, tipRed);
            tipBlue = vote(hBlue, false, tipBlue);
        }

        // ---- 2. camera position from the tags (with the odometry heading, mapped to the field) ----
        double headAtCapture = BiobuzzField.wrap(o[2] + dTh);
        double camHead = headAtCapture + turretRad + camYawRad;
        int order = wSign != 0 ? wSign : 1;
        double[] fix = locate(obs, camHead, order);
        if (fix == null) return;
        int usedOrder = order;
        if (wSign == 0 && fix[3] >= 2) {                  // learn the tag order: the right one fits better
            double[] alt = locate(obs, camHead, -order);
            if (alt != null && Math.abs(alt[2] - fix[2]) > 0.5) {
                orderVotes += alt[2] < fix[2] ? -1 : 1;
                if (Math.abs(orderVotes) >= ORDER_VOTES) wSign = orderVotes > 0 ? 1 : -1;
                if (alt[2] < fix[2]) { fix = alt; usedOrder = -order; }
            }
        }
        lastTags = (int) fix[3];
        lastResidualIn = fix[2];
        // camera position -> robot centre
        double tHead = headAtCapture + turretRad;
        double pivX = fix[0] - fwdOfPivotIn * Math.cos(tHead), pivY = fix[1] - fwdOfPivotIn * Math.sin(tHead);
        double rX = pivX - (pivotFwdIn * Math.cos(headAtCapture) - pivotLeftIn * Math.sin(headAtCapture));
        double rY = pivY - (pivotFwdIn * Math.sin(headAtCapture) + pivotLeftIn * Math.cos(headAtCapture));

        // ---- 3. heading from the line of 3+ tags (slow) ----
        // (before the order is certain, the better-fitting order this frame is used: the heading must come early,
        // because "facing away from the drivers" is only a guess)
        if (fix[3] >= 3 && (wSign != 0 || headFrames <= 30)) {
            double dh = headingError(obs, camHead, wSign != 0 ? wSign : usedOrder);
            if (!Double.isNaN(dh)) {
                double g = headKnown && headFrames > 30 ? HEAD_GAIN : HEAD_GAIN_FIRST;
                rotateAbout(o, g * dh);
                headFrames++;
                if (headFrames > 30) headKnown = true;
            }
        }

        // ---- 4. pull the correction toward the fix ----
        double[] predicted = field(o[0], o[1], o[2]);
        double ex = rX - predicted[0], ey = rY - predicted[1], jump = Math.hypot(ex, ey);
        lastJumpIn = jump;
        if (posKnown && jump > OUTLIER_IN) {
            if (++outliers < OUTLIER_FRAMES) { rejected++; note = String.format("ignored a %.0f in jump", jump); return; }
            headFrames = 0;   // the jump repeated: we were really off -> let the heading re-converge fast too
            note = String.format("re-localized (%.0f in jump)", jump);
        }
        outliers = 0;
        double g = posKnown ? POS_GAIN : 1;
        dX += g * ex;
        dY += g * ey;
        posKnown = true;
        fixes++;
        note = String.format("%d tags, fit %.1f in", lastTags, fix[2]);
    }

    private int vote(double[] acc, boolean red, int streak) {
        if (acc[1] < 1) return streak;
        int seen = acc[0] > 0 ? 1 : -1;
        if (seen == sigma(red)) return 0;
        if (++streak >= TIP_FRAMES) {
            if (red) sigmaRed = seen; else sigmaBlue = seen;
            note = (red ? "RED" : "BLUE") + " HIVE tipped";
            return 0;
        }
        return streak;
    }

    /** {camX, camY, rms residual, tags used} from tags whose field positions are known; null if none. */
    private double[] locate(List<Obs> obs, double camHead, int order) {
        double c = Math.cos(camHead), s = Math.sin(camHead), sx = 0, sy = 0;
        int n = 0;
        double[] px = new double[obs.size()], py = new double[obs.size()];
        for (Obs t : obs) {
            if (!BiobuzzField.isTag(t.id) || Math.hypot(t.fwd, t.left) > MAX_RANGE_IN) continue;
            double[] w = BiobuzzField.tagPos(t.id, sigma(BiobuzzField.isRedHive(t.id)), order);
            // camera = tag - R(camHead) * (fwd, left)
            px[n] = w[0] - (c * t.fwd - s * t.left);
            py[n] = w[1] - (s * t.fwd + c * t.left);
            sx += px[n]; sy += py[n]; n++;
        }
        if (n == 0) return null;
        double mx = sx / n, my = sy / n, r2 = 0;
        for (int i = 0; i < n; i++) r2 += (px[i] - mx) * (px[i] - mx) + (py[i] - my) * (py[i] - my);
        return new double[]{mx, my, Math.sqrt(r2 / n), n};
    }

    /** How far (rad) the heading should turn so the seen tags line up with their field positions. */
    private double headingError(List<Obs> obs, double camHead, int order) {
        double c = Math.cos(camHead), s = Math.sin(camHead);
        double ax = 0, ay = 0, bx = 0, by = 0; int n = 0;
        double[][] P = new double[obs.size()][], W = new double[obs.size()][];
        for (Obs t : obs) {
            if (!BiobuzzField.isTag(t.id) || Math.hypot(t.fwd, t.left) > MAX_RANGE_IN) continue;
            double[] w = BiobuzzField.tagPos(t.id, sigma(BiobuzzField.isRedHive(t.id)), order);
            P[n] = new double[]{c * t.fwd - s * t.left, s * t.fwd + c * t.left};   // field-rotated, camera origin
            W[n] = new double[]{w[0], w[1]};
            ax += P[n][0]; ay += P[n][1]; bx += W[n][0]; by += W[n][1]; n++;
        }
        if (n < 3) return Double.NaN;
        ax /= n; ay /= n; bx /= n; by /= n;
        double cross = 0, dot = 0;
        for (int i = 0; i < n; i++) {
            double p0 = P[i][0] - ax, p1 = P[i][1] - ay, w0 = W[i][0] - bx, w1 = W[i][1] - by;
            cross += p0 * w1 - p1 * w0;
            dot += p0 * w0 + p1 * w1;
        }
        return Math.atan2(cross, dot);
    }

    /** Turn the correction by dh about the robot's field position at odometry pose o (position stays put). */
    private void rotateAbout(double[] o, double dh) {
        double[] before = field(o[0], o[1], o[2]);
        dTh = BiobuzzField.wrap(dTh + dh);
        double[] after = field(o[0], o[1], o[2]);
        dX += before[0] - after[0];
        dY += before[1] - after[1];
    }
}
