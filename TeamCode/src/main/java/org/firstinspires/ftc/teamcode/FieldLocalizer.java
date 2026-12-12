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
    // How far each frame pulls the position toward what the tags say (1 = jump to it). Weighted by how good the frame
    // is: 2+ tags that agree, close in = trust it almost fully (re-calibrates every time it sees them); 1 tag or far = less.
    static final double POS_GAIN_GOOD = 0.75, POS_GAIN = 0.45, FAR_IN = 100, FAR_SCALE = 0.6, GOOD_FIT_IN = 1.5;
    static final double HEAD_GAIN = 0.08;         // heading pull per frame when it's nearly right (the Pinpoint is better short-term)
    static final double HEAD_GAIN_BIG = 0.5;      // ...and when it's clearly wrong (robot not where / how the start spot said)
    static final double HEAD_BIG_DEG = 8, HEAD_MAX_DEG = 120, HEAD_MIN_SPREAD_IN = 4.5, ORDER_FIT_IN = 2;
    static final double HEAD_GAIN_FIRST = 0.3;    // ...while the heading is still unknown
    static final double OUTLIER_IN = 15;          // a fix this far from where we think we are is suspicious...
    static final int OUTLIER_FRAMES = 3;          // ...unless it happens this many frames in a row
    static final double STALE_FIX_MS = 3000;      // no fix this long (odometry may have drifted): believe a jump after 2
    private double lastFixCaptureMs = Double.NEGATIVE_INFINITY;
    static final double MAX_RANGE_IN = 150;
    static final double MAX_TURN_DEG_S = 120;     // ignore frames while spinning faster than this (blur + timing)
    static final int TIP_FRAMES = 4;              // frames in a row before believing a HIVE tipped
    static final int ORDER_VOTES = 10;
    static final double TIP_MARGIN_IN = 2.5;      // a tag this close to the raised/lowered split height doesn't vote
    static final double TAG_HEIGHT_OK_IN = 6;     // ...and one this far from both cluster heights is a bad reading

    // ---- state ----
    double dX = 0, dY = 0, dTh = 0;               // odometry -> field correction
    boolean posKnown = false, headKnown = false;
    int sigmaRed = BiobuzzField.RED_START_SIGMA, sigmaBlue = BiobuzzField.BLUE_START_SIGMA;
    /** false = the caller sets each HIVE's tilt itself (Match TeleOp: the tags it can see = the up CELL). */
    boolean useHeightVotes = true;
    double camHeightIn = Double.NaN;              // learned (or set it if measured)
    /** Lens height until it's learned. Only has to be within ~6 in of the real one (16 covers lenses 10-22 in up). */
    double camHeightGuessIn = 16;                 // robot photos: lens ~16 in up
    private double camHSum = 0; private int camHN = 0;
    int wSign = 0;                                // tag order across the CELL: 0 = not known yet
    /** The tag order is a property of the FIELD: once a localizer that shares it learns it, the next one starts with it. */
    static int sharedWSign = 0;
    /** Only a localizer that gets the real turret angle may share its tag order (the auto's tip watcher passes 0). */
    boolean shareOrder = false;
    /** false: the tags correct x/y only; the heading stays the Pinpoint's (driving/field-centric never flipped by a bad tag read). */
    boolean tagHeading = true;
    private int orderVotes = 0, outliers = 0, tipRed = 0, tipBlue = 0, headFrames = 0;
    int fixes = 0, rejected = 0, lastTags = 0;
    double lastResidualIn = 0, lastJumpIn = 0;
    String note = "no tags yet";

    // ---- odometry history (for camera delay) ----
    private static final int N = 128;
    private final double[] ht = new double[N], hx = new double[N], hy = new double[N], hh = new double[N], hr = new double[N];
    private int head = 0, count = 0;
    double ox, oy, oh, turnRateDegS;               // latest odometry

    FieldLocalizer() { if (sharedWSign != 0) setTagOrder(sharedWSign); }

    /** Tag order known from before (saved file, or the auto). Still checked: frames that keep fitting the other order flip it. */
    void setTagOrder(int s) {
        if (s == 0) return;
        wSign = s > 0 ? 1 : -1;
        orderVotes = wSign * ORDER_VOTES;
        if (shareOrder) sharedWSign = wSign;
    }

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

    /** {field x, y, heading, raw odometry heading} at time t (to turn a camera frame into a turret angle). */
    double[] poseAt(double t) {
        double[] o = odomAt(t), f = field(o[0], o[1], o[2]);
        return new double[]{f[0], f[1], f[2], o[2]};
    }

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

        // ---- 1. HIVE tilt from tag heights ----
        // A tag sits on a raised CELL (~49.9 in up) or a lowered one (~35.6 in), 14 in apart: its height says which, using
        // the lens height (the guess until it's learned from the tags themselves). It never assumes the HIVEs are still
        // in the match-start tilt: that used to make a HIVE tipped before TeleOp (or a practice HIVE set the other way)
        // look un-tipped forever, so the robot kept aiming at (and driving to) the lowered CELL.
        double camH = Double.isNaN(camHeightIn) ? camHeightGuessIn : camHeightIn;
        double[] hRed = {0, 0}, hBlue = {0, 0};     // {sum of votes, count}
        for (Obs t : obs) {
            if (!BiobuzzField.isTag(t.id) || Math.hypot(t.fwd, t.left) > MAX_RANGE_IN) continue;
            double z = camH + t.up;
            boolean up = z > BiobuzzField.UP_DOWN_SPLIT_Z;
            if (Math.abs(z - BiobuzzField.tagZ(up)) > TAG_HEIGHT_OK_IN) continue;              // bad reading
            if (Math.abs(z - BiobuzzField.UP_DOWN_SPLIT_Z) < TIP_MARGIN_IN) continue;          // too close to call
            if (Double.isNaN(camHeightIn)) { camHSum += BiobuzzField.tagZ(up) - t.up; camHN++; }
            int voteSigma = up ? BiobuzzField.sideOf(t.id) : -BiobuzzField.sideOf(t.id);
            double[] acc = BiobuzzField.isRedHive(t.id) ? hRed : hBlue;
            acc[0] += voteSigma; acc[1]++;
        }
        if (Double.isNaN(camHeightIn) && camHN >= 20) {
            camHeightIn = camHSum / camHN;
            // a lens can't be lower than 5 in or above the 18 in robot: bad readings, so learn it again
            if (camHeightIn < 5 || camHeightIn > 21) { camHeightIn = Double.NaN; camHSum = 0; camHN = 0; }
        }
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
        if (fix[3] >= 2) {
            // 2+ tags: the right tag order is the one that fits (this frame decides, whatever was learned or saved);
            // the votes keep the order for 1-tag frames, and flip a saved order that keeps fitting worse.
            // Only when one order really fits: with the heading wrong, both fit badly and that says nothing.
            double[] alt = locate(obs, camHead, -order);
            if (alt != null && Math.abs(alt[2] - fix[2]) > 0.5 && Math.min(alt[2], fix[2]) < ORDER_FIT_IN) {
                int better = alt[2] < fix[2] ? -order : order;
                orderVotes = Math.max(-ORDER_VOTES - 2, Math.min(ORDER_VOTES + 2, orderVotes + better));
                if (wSign == 0 && Math.abs(orderVotes) >= ORDER_VOTES) setTagOrder(orderVotes);
                else if (wSign != 0 && orderVotes * wSign <= -ORDER_VOTES) { setTagOrder(-wSign); note = "tag order corrected"; }
                if (alt[2] < fix[2]) { fix = alt; usedOrder = -order; }
            }
        }
        // ---- 3. heading from the tags' layout (2+ tags far enough apart), BEFORE the position: a wrong heading makes
        // every position fix wrong. Clearly wrong (robot not where / how the start spot said): pulled in within a few
        // frames. Nearly right: slowly (the Pinpoint's heading is better from frame to frame).
        double dh = headingError(obs, camHead, usedOrder);
        if (wSign == 0 && fix[3] >= 2) {                     // order not known yet: the smaller turn is the real one
            double d2 = headingError(obs, camHead, -usedOrder);
            if (!Double.isNaN(d2) && (Double.isNaN(dh) || Math.abs(d2) < Math.abs(dh))) dh = d2;
        }
        if (tagHeading && !Double.isNaN(dh) && Math.abs(dh) < Math.toRadians(HEAD_MAX_DEG)) {
            double g = (Math.abs(dh) > Math.toRadians(HEAD_BIG_DEG) ? HEAD_GAIN_BIG : HEAD_GAIN) * (fix[3] >= 3 ? 1 : 0.5);
            rotateAbout(o, g * dh);
            headFrames++;
            if (Math.abs(dh) > Math.toRadians(HEAD_BIG_DEG)) note = String.format("heading corrected %.0f deg", Math.toDegrees(g * dh));
            headAtCapture = BiobuzzField.wrap(o[2] + dTh);
            camHead = headAtCapture + turretRad + camYawRad;
            fix = locate(obs, camHead, usedOrder);
        }
        lastTags = (int) fix[3];
        lastResidualIn = fix[2];
        // camera position -> robot centre
        double tHead = headAtCapture + turretRad;
        double pivX = fix[0] - fwdOfPivotIn * Math.cos(tHead), pivY = fix[1] - fwdOfPivotIn * Math.sin(tHead);
        double rX = pivX - (pivotFwdIn * Math.cos(headAtCapture) - pivotLeftIn * Math.sin(headAtCapture));
        double rY = pivY - (pivotFwdIn * Math.sin(headAtCapture) + pivotLeftIn * Math.cos(headAtCapture));


        // ---- 4. pull the correction toward the fix ----
        double[] predicted = field(o[0], o[1], o[2]);
        double ex = rX - predicted[0], ey = rY - predicted[1], jump = Math.hypot(ex, ey);
        lastJumpIn = jump;
        if (posKnown && jump > OUTLIER_IN) {
            int need = captureMs - lastFixCaptureMs > STALE_FIX_MS ? 2 : OUTLIER_FRAMES;
            if (++outliers < need) { rejected++; note = String.format("ignored a %.0f in jump", jump); return; }
            headFrames = 0;   // the jump repeated: we were really off -> let the heading re-converge fast too
            note = String.format("re-localized (%.0f in jump)", jump);
        }
        outliers = 0;
        double range = 0;
        for (Obs t : obs) if (BiobuzzField.isTag(t.id)) range = Math.max(range, Math.hypot(t.fwd, t.left));
        double g = !posKnown ? 1 : (fix[3] >= 2 && fix[2] < GOOD_FIT_IN ? POS_GAIN_GOOD : POS_GAIN) * (range > FAR_IN ? FAR_SCALE : 1);
        dX += g * ex;
        dY += g * ey;
        posKnown = true;
        fixes++;
        lastFixCaptureMs = captureMs;
        note = String.format("%d tags, fit %.1f in", lastTags, fix[2]);
    }

    private int vote(double[] acc, boolean red, int streak) {
        if (acc[1] < 1 || acc[0] == 0) return streak;            // no tags of this HIVE (or a tie): no decision
        int seen = acc[0] > 0 ? 1 : -1;
        if (seen == sigma(red)) return 0;
        if (++streak >= TIP_FRAMES) {
            if (red) sigmaRed = seen; else sigmaBlue = seen;
            note = (red ? "RED" : "BLUE") + " HIVE tipped";
            return 0;
        }
        return streak;
    }

    /**
     * Where one CELL's tags (cluster 0-3) really are compared with where the field model puts them, from one camera
     * frame and the CURRENT correction (call it right after frame(), same arguments): {dx, dy, tags used} in field inches,
     * or null. The turret aims off this, so it centres on what the camera sees, not only on the odometry. With the tag
     * order still unknown it needs 2+ tags of the cluster (it takes the order that makes them agree).
     */
    double[] clusterOffset(double captureMs, List<Obs> obs, int cluster, double turretRad, double pivotFwdIn,
                           double pivotLeftIn, double fwdOfPivotIn, double camYawRad) {
        double[] o = odomAt(captureMs);
        if (Math.abs(o[3]) > MAX_TURN_DEG_S) return null;
        double[] p = field(o[0], o[1], o[2]);
        double tHead = p[2] + turretRad, camHead = tHead + camYawRad, c = Math.cos(camHead), s = Math.sin(camHead);
        double cx = p[0] + pivotFwdIn * Math.cos(p[2]) - pivotLeftIn * Math.sin(p[2]) + fwdOfPivotIn * Math.cos(tHead);
        double cy = p[1] + pivotFwdIn * Math.sin(p[2]) + pivotLeftIn * Math.cos(p[2]) + fwdOfPivotIn * Math.sin(tHead);
        int seen = 0;
        for (Obs t : obs) if (BiobuzzField.isTag(t.id) && BiobuzzField.clusterOf(t.id) == cluster && Math.hypot(t.fwd, t.left) <= MAX_RANGE_IN) seen++;
        if (seen == 0 || (seen == 1 && wSign == 0)) return null;       // one tag, order unknown: could be 13 in off
        // Where the camera sees the tags (in the field frame, through our heading estimate) vs where they are: fit a
        // shift AND a turn (2+ tags), then move the CELL's mouth the same way. So the mouth comes out right relative to
        // the robot even if our position AND heading are off (robot not where / how the start spot said).
        // Tag order: the known one; else (2+ tags) the one whose tags agree best on a pure shift (a turn can fit two
        // tags either way round, a shift can't).
        boolean redHive = false;
        double[] best = null;
        for (int order : wSign != 0 ? new int[]{wSign} : new int[]{1, -1}) {
            double[] kx = new double[seen], ky = new double[seen], mxs = new double[seen], mys = new double[seen];
            double ckx = 0, cky = 0, cmx = 0, cmy = 0;
            int n = 0;
            for (Obs t : obs) {
                if (!BiobuzzField.isTag(t.id) || BiobuzzField.clusterOf(t.id) != cluster || Math.hypot(t.fwd, t.left) > MAX_RANGE_IN) continue;
                redHive = BiobuzzField.isRedHive(t.id);
                double[] w = BiobuzzField.tagPos(t.id, sigma(redHive), order);
                kx[n] = w[0]; ky[n] = w[1];
                mxs[n] = cx + c * t.fwd - s * t.left; mys[n] = cy + s * t.fwd + c * t.left;
                ckx += kx[n]; cky += ky[n]; cmx += mxs[n]; cmy += mys[n]; n++;
            }
            ckx /= n; cky /= n; cmx /= n; cmy /= n;
            double cr = 0, dt = 0, spreadK = 0;
            for (int i = 0; i < n; i++) {
                double ax = kx[i] - ckx, ay = ky[i] - cky, bx = mxs[i] - cmx, by = mys[i] - cmy;
                cr += ax * by - ay * bx; dt += ax * bx + ay * by; spreadK += ax * ax + ay * ay;
            }
            double phi = n >= 2 && Math.sqrt(spreadK / n) >= 1.5 ? Math.atan2(cr, dt) : 0;   // turn: known -> seen
            double cp = Math.cos(phi), sp = Math.sin(phi), r2 = 0;
            for (int i = 0; i < n; i++) {
                double ax = kx[i] - ckx, ay = ky[i] - cky;
                double ex = cmx + cp * ax - sp * ay - mxs[i], ey = cmy + sp * ax + cp * ay - mys[i];
                r2 += ex * ex + ey * ey;
            }
            double res = Math.sqrt(r2 / n), shiftSpread = 0;
            for (int i = 0; i < n; i++) {
                double ex = (mxs[i] - kx[i]) - (cmx - ckx), ey = (mys[i] - ky[i]) - (cmy - cky);
                shiftSpread += ex * ex + ey * ey;
            }
            shiftSpread = Math.sqrt(shiftSpread / n);
            if (best == null || shiftSpread < best[4]) {
                double[] m = BiobuzzField.mouth(redHive, sigma(redHive));
                double ax = m[0] - ckx, ay = m[1] - cky;
                double sx = cmx + cp * ax - sp * ay, sy = cmy + sp * ax + cp * ay;     // the mouth, where the camera sees it
                best = new double[]{sx - m[0], sy - m[1], n, res, shiftSpread};
            }
        }
        return best[3] > 3 ? null : new double[]{best[0], best[1], best[2]};   // the tags disagree: don't trust it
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
        if (n < 2) return Double.NaN;
        ax /= n; ay /= n; bx /= n; by /= n;
        double spread2 = 0;
        for (int i = 0; i < n; i++) spread2 += (W[i][0] - bx) * (W[i][0] - bx) + (W[i][1] - by) * (W[i][1] - by);
        if (Math.sqrt(spread2 / n) < HEAD_MIN_SPREAD_IN) return Double.NaN;   // tags too close together: no direction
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
