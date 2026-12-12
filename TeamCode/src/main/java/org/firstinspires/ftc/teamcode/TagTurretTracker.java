package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.MainTeleOp.*;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/**
 * Aims the turret at the middle of tags 34-37 using the Limelight AND odometry.
 * Same logic as LimelightTrackingTest. Used by TeleOp RED (see RedTeleOp.java).
 * Each camera frame is used once, matched to where the robot and turret were when it was taken.
 * Odometry keeps the turret aimed between frames and when no tag is visible.
 * Once the tags are learned, every clean sighting also corrects the odometry position (offX, offY).
 */
class TagTurretTracker {
    static final int FIRST_TAG = 34, LAST_TAG = 37;   // default target: RED audience cell
    /** First tag of the 4-tag cell to aim at (30, 34, 38 or 42). Change it, then call forgetTags(). */
    int firstTag = FIRST_TAG;
    static final double MAX_POWER = 0.35;             // raise toward TURRET_MAX_POWER once it works well
    static final double KS = 0.05;                    // a little extra to overcome friction
    static final double OUTLIER_MM = 300;             // a sighting this far from the stored spot is ignored...
    static final int OUTLIER_FRAMES = 8;              // ...unless it happens this many frames in a row
    static final double SEEN_MS = 200;                // a tag counts as "visible" this long after its last frame

    // Results, updated every loop
    double cmd = 0;          // turret power, + = LEFT
    boolean locked = false;
    String status = "-", source = "-", seenTags = "none", fault = null;
    double distIn = 0;
    int learnedTags = 0;

    // Odometry correction from the camera (mm), added to the odometry position
    double offX = 0, offY = 0;
    int odoFixes = 0;
    static final int LEARN_FRAMES = 10;               // frames used to learn where a tag is
    static final double ODO_FIX_GAIN = 0.3;           // how hard each sighting corrects the odometry
    static final double MAX_FIX_MM = 60;              // biggest correction from one frame

    boolean aimAtOpening = false;   // true = aim at the cell's opening instead of the tags (a few inches closer to us)
    double shotDistIn = 0;          // turret pivot to the middle of the opening
    double offAxisDeg = 0;          // how far to the side of the cell we are (0 = straight in front)
    double aimOffsetDeg = 0;        // extra aim, + = LEFT (Auto Shooter sets it from CellShot; 0 = unchanged behavior)
    double aimErrDeg = 99;          // how far the turret is from its target this loop (read-only, for Auto Shooter)
    String poseSource = "ODOMETRY";
    double pitchDeg = CAMERA_PITCH_DEG;
    AutoAngle auto = null;          // set this to measure the camera angle from the tags

    void forgetTags() {
        for (int i = 0; i < tags.length; i++) tags[i] = new Tag();
        camTargetMs = -1e9;
    }


    private double lastFrameTs = -1, camTarget = 0, camTargetMs = -1e9;
    private double pushDir = 0, pushStartMs = 0, pushTurret = 0, pushBear = 0;
    private final Tag[] tags = new Tag[LAST_TAG - FIRST_TAG + 1];

    TagTurretTracker() {
        for (int i = 0; i < tags.length; i++) tags[i] = new Tag();
    }

    void clearFault() { fault = null; pushDir = 0; }

    private static class Tag {
        int frames, outliers;                 // frames == 0 -> position not learned yet
        double x, y;                          // position in odometry coordinates (mm)
        double camBear, camDist;              // last camera reading (deg, + = LEFT; mm, 0 = angle only)
        double seenMs = -1e9;
    }

    // Recent history, so a camera frame can be matched to the moment it was taken
    private static final int HIST = 256;
    private static final int T = 0, X = 1, Y = 2, HEAD = 3, RATE = 4, TUR = 5, ODO = 6;
    private final double[][] hist = new double[HIST][];
    private int histCount = 0;

    private static double nowMs() { return System.nanoTime() / 1e6; }

    private double[] stateAt(double t) {
        double[] newer = null;
        for (int i = histCount - 1; i >= 0 && i >= histCount - HIST; i--) {
            double[] h = hist[i % HIST];
            if (h[T] <= t) {
                if (newer == null) return h;
                double k = (t - h[T]) / Math.max(newer[T] - h[T], 1e-6);
                double[] out = new double[7];
                for (int j = 0; j < 7; j++) out[j] = h[j] + k * (newer[j] - h[j]);
                out[HEAD] = h[HEAD] + k * Math.toRadians(wrapDeg(Math.toDegrees(newer[HEAD] - h[HEAD])));
                out[ODO] = Math.min(h[ODO], newer[ODO]);
                return out;
            }
            newer = h;
        }
        return null;
    }

    /** Turret pivot {x, y} on the field. */
    private double[] pivot(double[] s) {
        double c = Math.cos(s[HEAD]), n = Math.sin(s[HEAD]);
        return new double[]{s[X] + offX + TURRET_X_MM * c - TURRET_Y_MM * n, s[Y] + offY + TURRET_X_MM * n + TURRET_Y_MM * c};
    }

    /** Camera {x, y, heading rad} on the field. */
    private double[] camera(double[] s) {
        double yaw = Math.toRadians(CAMERA_YAW_OFFSET_DEG);
        if (CAMERA_ON_TURRET) {
            double[] p = pivot(s);
            double h = s[HEAD] + Math.toRadians(s[TUR]);
            return new double[]{p[0] + CAMERA_FWD_OF_PIVOT_MM * Math.cos(h), p[1] + CAMERA_FWD_OF_PIVOT_MM * Math.sin(h), h + yaw};
        }
        double c = Math.cos(s[HEAD]), n = Math.sin(s[HEAD]);
        return new double[]{s[X] + offX + CAMERA_X_MM * c - CAMERA_Y_MM * n, s[Y] + offY + CAMERA_X_MM * n + CAMERA_Y_MM * c, s[HEAD] + yaw};
    }

    /** Call every loop. aimNow = false while the turret is driven by hand or auto-aim is off. */
    void update(Limelight3A limelight, boolean odoOk, double px, double py, double headingRad,
                double turnRateDeg, double turretDeg, boolean aimNow) {
        final double pitch = Math.toRadians(pitchDeg);
        double[] s = {nowMs(), px, py, headingRad, turnRateDeg, turretDeg, odoOk ? 1 : 0};
        hist[histCount++ % HIST] = s;

        // ---------- Limelight: only when there is a NEW frame ----------
        LLResult r = limelight == null ? null : limelight.getLatestResult();
        if (r != null && r.getTimestamp() != lastFrameTs) {
            lastFrameTs = r.getTimestamp();
            double[] then = null;
            if (r.isValid() && r.getStaleness() < VISION_MAX_STALE_MS) {
                double latencyMs = r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency();
                then = stateAt(nowMs() - latencyMs);
            }
            if (then != null) {
                double sumB = 0, fixX = 0, fixY = 0;
                int nB = 0, nFix = 0;
                for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                    int id = f.getFiducialId();
                    if (id < firstTag || id > firstTag + 3) continue;
                    Tag t = tags[id - firstTag];
                    t.seenMs = nowMs();
                    t.camBear = -f.getTargetXDegrees();
                    t.camDist = 0;
                    Pose3D cp = f.getTargetPoseCameraSpace();
                    if (cp != null) {
                        // Camera space: x right, y down, z forward
                        Position p = cp.getPosition().toUnit(DistanceUnit.MM);
                        if (auto != null && f.getTargetArea() > 0 && Math.abs(then[RATE]) < 10 && p.z > VISION_MIN_DIST_MM) {
                            auto.add(p.y / 25.4, p.z / 25.4, cp.getOrientation().getRoll(AngleUnit.DEGREES),
                                    cp.getOrientation().getPitch(AngleUnit.DEGREES), cp.getOrientation().getYaw(AngleUnit.DEGREES));
                        }
                        double fwd = p.z * Math.cos(pitch) + p.y * Math.sin(pitch);
                        double dist = Math.hypot(p.x, fwd);
                        if (dist > VISION_MIN_DIST_MM && dist < VISION_MAX_DIST_MM) {
                            t.camBear = Math.toDegrees(Math.atan2(-p.x, fwd));
                            t.camDist = dist;
                        }
                    }
                    sumB += t.camBear;
                    nB++;
                    if (t.camDist == 0 || then[ODO] < 1 || Math.abs(then[RATE]) > VISION_MAX_TURN_DEG_S) continue;

                    double[] cam = camera(then);
                    double ray = cam[2] + Math.toRadians(t.camBear);
                    double mx = cam[0] + t.camDist * Math.cos(ray), my = cam[1] + t.camDist * Math.sin(ray);
                    double dx = t.x - mx, dy = t.y - my;
                    if (t.frames > 0 && Math.hypot(dx, dy) > OUTLIER_MM) {
                        if (++t.outliers < OUTLIER_FRAMES) continue;
                        t.frames = 0;   // it really moved: learn it again
                    }
                    t.outliers = 0;
                    if (t.frames < LEARN_FRAMES) {
                        t.frames++;
                        t.x += (mx - t.x) / t.frames;
                        t.y += (my - t.y) / t.frames;
                    } else {
                        fixX += dx;
                        fixY += dy;
                        nFix++;
                        t.x -= 0.02 * dx;   // keep slowly refining the tag too
                        t.y -= 0.02 * dy;
                    }
                }
                if (nFix > 0) {     // the tags don't move, so the difference is odometry drift: take it out
                    fixX *= ODO_FIX_GAIN / nFix;
                    fixY *= ODO_FIX_GAIN / nFix;
                    double big = Math.max(1, Math.hypot(fixX, fixY) / MAX_FIX_MM);
                    offX += fixX / big;
                    offY += fixY / big;
                    odoFixes++;
                }
                if (nB > 0) {
                    camTarget = (CAMERA_ON_TURRET ? then[TUR] : 0) + CAMERA_YAW_OFFSET_DEG + sumB / nB;
                    camTargetMs = nowMs();
                }
            }
        }

        // ---------- Where should the turret point? ----------
        int learned = 0, visible = 0;
        double gx = 0, gy = 0, camBear = 0, camDist = 0;
        StringBuilder seen = new StringBuilder();
        for (int i = 0; i < tags.length; i++) {
            Tag t = tags[i];
            if (t.frames > 0) { gx += t.x; gy += t.y; learned++; }
            if (nowMs() - t.seenMs < SEEN_MS) { camBear += t.camBear; camDist += t.camDist; visible++; seen.append(firstTag + i).append(' '); }
        }
        if (visible > 0) { camBear /= visible; camDist /= visible; }
        shotDistIn = 0;
        offAxisDeg = 0;

        double target = Double.NaN, distIn = 0;
        
        if (odoOk && learned > 0) {
            double[] p = pivot(s);
            gx /= learned;
            gy /= learned;
            distIn = Math.hypot(gx - p[0], gy - p[1]) / 25.4;
            // Which way the cell faces: straight out from the line the tags are on, on our side
            double ux = p[0] - gx, uy = p[1] - gy, len = Math.max(Math.hypot(ux, uy), 1);
            ux /= len;
            uy /= len;
            double nx = ux, ny = uy, xx = 0, yy = 0, xy = 0;
            for (Tag t : tags) if (t.frames >= LEARN_FRAMES) {
                xx += (t.x - gx) * (t.x - gx);
                yy += (t.y - gy) * (t.y - gy);
                xy += (t.x - gx) * (t.y - gy);
            }
            if (learned >= 3 && xx + yy > 20000) {
                double line = 0.5 * Math.atan2(2 * xy, xx - yy);
                nx = -Math.sin(line);
                ny = Math.cos(line);
                double dot = nx * ux + ny * uy;
                if (dot < 0) { nx = -nx; ny = -ny; }
                offAxisDeg = Math.toDegrees(Math.acos(Math.min(1, Math.abs(dot))));
            }
            double out = ShotModel.outOf(ShotModel.AIM_UP_IN) * 25.4;
            double ox = gx + nx * out, oy = gy + ny * out;
            shotDistIn = Math.hypot(ox - p[0], oy - p[1]) / 25.4 - ShotModel.EXIT_FWD_OF_PIVOT_IN;
            if (aimAtOpening) { gx = ox; gy = oy; }
            target = wrapDeg(Math.toDegrees(Math.atan2(gy - p[1], gx - p[0]) - s[HEAD]));
            source = visible > 0 ? "CAMERA + " + poseSource : poseSource + " ONLY";
        } else if (nowMs() - camTargetMs < SEEN_MS) {
            target = camTarget;
            if (visible > 0 && camDist > 0) {
                distIn = camDist / 25.4;
                shotDistIn = distIn - ShotModel.outOf(ShotModel.AIM_UP_IN) - ShotModel.EXIT_FWD_OF_PIVOT_IN;
            }
            source = "CAMERA ONLY" + (odoOk ? "" : " (no odometry)");
        } else {
            source = "no target yet: point the camera at tags " + firstTag + "-" + (firstTag + 3);
        }

        seenTags = seen.length() > 0 ? seen.toString() : "none";
        learnedTags = learned;
        this.distIn = distIn;

        // ---------- Turret power ----------
        if (!Double.isNaN(target)) target += aimOffsetDeg;
        aimErrDeg = 99;
        cmd = 0;
        locked = false;
        double limit = TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG;
        if (!aimNow) {
            status = "off";
        } else if (fault != null) {
            status = "STOPPED: " + fault;
        } else if (Double.isNaN(target)) {
            status = source;
        } else {
            status = source + (Math.abs(target) > limit ? " | OUT OF RANGE: turn robot" : "");
            double err = clamp(target, limit) - turretDeg;
            aimErrDeg = err;
            locked = Math.abs(target) <= limit && Math.abs(err) < AIM_TOLERANCE_DEG;
            if (Math.abs(err) > TURRET_DEADBAND_DEG) cmd = TURRET_KP * err + Math.signum(err) * KS;
            if (odoOk) cmd -= TURRET_FF_GAIN * turnRateDeg / TURRET_MAX_DEG_PER_SEC;   // cancel out the robot turning
            cmd = clamp(cmd, MAX_POWER);
        }
        if (turretDeg >= limit && cmd > 0) cmd = 0;
        if (turretDeg <= -limit && cmd < 0) cmd = 0;

        // ---------- Safety: stop if the turret is going the wrong way or is stuck ----------
        boolean pushing = aimNow && Math.abs(cmd) > 0.1;
        if (!pushing || Math.signum(cmd) != pushDir) {
            pushDir = pushing ? Math.signum(cmd) : 0;
            pushStartMs = nowMs();
            pushTurret = turretDeg;
            pushBear = visible > 0 ? Math.abs(camBear) : Double.NaN;
        } else {
            double moved = pushDir * (turretDeg - pushTurret);
            if (moved < -8) {
                fault = "motor and encoder disagree: swap the turret motor's + and - wires, or check its encoder cable";
            } else if (nowMs() - pushStartMs > 1000 && moved < 1) {
                fault = "turret not moving: check the motor wire, encoder cable, port, or if it's jammed";
            } else if (CAMERA_ON_TURRET && moved > 10 && visible > 0 && Math.abs(s[RATE]) < 20
                    && !Double.isNaN(pushBear) && Math.abs(camBear) > pushBear + 8) {
                fault = "turning AWAY from the tags: flip TURRET_POSITIVE_IS_LEFT in MainTeleOp";
            }
            if (fault != null) { cmd = 0; locked = false; status = "STOPPED: " + fault; }
        }
    }
}
