package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import static org.firstinspires.ftc.teamcode.MainTeleOp.*;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/*
 * ============== LIMELIGHT + ODOMETRY TURRET TEST (wheels are NOT used) ==============
 * Turns ONLY the turret, to aim at the middle of tags 34-37. All other tags are ignored.
 * Move the robot around by hand.
 *
 * Config names: "limelight", "pinpoint", "turret". Nothing else is needed.
 * The turret MUST be CENTERED (straight ahead) when you press INIT.
 *
 * gamepad 1:
 *   RIGHT BUMPER .... turret auto-aim ON / OFF (also restarts it after a fault)
 *   X / B (hold) .... turn the turret LEFT / RIGHT by hand
 *   A ............... camera correction ON / OFF (OFF = odometry only, to see how far it drifts)
 *   Y ............... forget the tags and learn them again
 *   BACK ............ reset the error statistics
 *
 * HOW THE TWO SENSORS ARE COMBINED:
 *   - Every NEW camera frame measures where each tag is, using where the robot AND turret were
 *     pointing when the picture was TAKEN.
 *   - Odometry runs every loop, so the turret keeps aiming between frames, or with no tag in view.
 * ====================================================================================
 */
@TeleOp(name = "Limelight Tracking Test", group = "Test")
public class LimelightTrackingTest extends LinearOpMode {

    static final int FIRST_TAG = 34, LAST_TAG = 37;   // the only tags we aim at

    // Turret tuning for this test
    static final double TEST_MAX_POWER = 0.35;
    static final double TEST_MANUAL_POWER = 0.2;
    static final double TEST_KP = TURRET_KP;          // power per degree of error
    static final double TEST_KS = 0.05;               // a little extra to overcome friction

    static final double OUTLIER_MM = 300;     // a sighting this far from the stored spot is ignored...
    static final int OUTLIER_FRAMES = 8;      // ...unless it happens this many frames in a row (the hive tipped)
    static final double SEEN_MS = 200;        // a tag counts as "visible" this long after its last frame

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
    private static double[] pivot(double[] s) {
        double c = Math.cos(s[HEAD]), n = Math.sin(s[HEAD]);
        return new double[]{s[X] + TURRET_X_MM * c - TURRET_Y_MM * n, s[Y] + TURRET_X_MM * n + TURRET_Y_MM * c};
    }

    /** Camera {x, y, heading rad} on the field. */
    private static double[] camera(double[] s) {
        double yaw = Math.toRadians(CAMERA_YAW_OFFSET_DEG);
        if (CAMERA_ON_TURRET) {
            double[] p = pivot(s);
            double h = s[HEAD] + Math.toRadians(s[TUR]);
            return new double[]{p[0] + CAMERA_FWD_OF_PIVOT_MM * Math.cos(h), p[1] + CAMERA_FWD_OF_PIVOT_MM * Math.sin(h), h + yaw};
        }
        double c = Math.cos(s[HEAD]), n = Math.sin(s[HEAD]);
        return new double[]{s[X] + CAMERA_X_MM * c - CAMERA_Y_MM * n, s[Y] + CAMERA_X_MM * n + CAMERA_Y_MM * c, s[HEAD] + yaw};
    }

    private final boolean[] held = new boolean[4];

    private boolean pressed(boolean now, int i) {
        boolean p = now && !held[i];
        held[i] = now;
        return p;
    }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        telemetry.setMsTransmissionInterval(100);
        final double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        final double turretDir = TURRET_POSITIVE_IS_LEFT ? 1 : -1;

        DcMotor turret = null;
        try {
            turret = hardwareMap.get(DcMotor.class, TURRET_NAME);
            if (REVERSE_TURRET) turret.setDirection(DcMotorSimple.Direction.REVERSE);
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (Exception e) {
            turret = null;
        }

        Limelight3A limelight = null;
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        GoBildaPinpointDriver pinpoint = null;
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
            pinpoint.setOffsets(POD_X_OFFSET_MM, POD_Y_OFFSET_MM, DistanceUnit.MM);
            pinpoint.setEncoderResolution(USE_4_BAR_PODS
                    ? GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
                    : GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
            pinpoint.setEncoderDirections(
                    REVERSE_X_POD ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    REVERSE_Y_POD ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD);
            pinpoint.resetPosAndIMU();
        } catch (Exception e) {
            pinpoint = null;
        }

        while (opModeInInit()) {
            if (pinpoint != null) pinpoint.update();
            telemetry.addLine("THE TURRET WILL MOVE. Turret CENTERED? Robot STILL? Press START.");
            telemetry.addData("Turret", turret == null ? "NOT IN CONFIG (name it \"" + TURRET_NAME + "\")" : "found");
            telemetry.addData("Limelight", limelight == null ? "NOT IN CONFIG (name it \"" + LIMELIGHT_NAME + "\")"
                    : limelight.isConnected() ? "connected" : "in config, but NOT CONNECTED");
            telemetry.addData("Pinpoint", pinpoint == null ? "NOT IN CONFIG (name it \"" + PINPOINT_NAME + "\")"
                    : pinpoint.getDeviceStatus().toString());
            telemetry.update();
        }

        Tag[] tags = new Tag[LAST_TAG - FIRST_TAG + 1];
        for (int i = 0; i < tags.length; i++) tags[i] = new Tag();

        boolean autoAim = true, correctionOn = true;
        String fault = null;
        double lastFrameTs = -1, latencyMs = 0;
        double camTarget = 0, camTargetMs = -1e9;      // turret angle from the camera alone (backup if no odometry)
        int checks = 0;
        double bearErr = 0, distErr = 0, sumBear = 0, sumDist = 0, maxBear = 0, maxDist = 0;
        int loops = 0, frames = 0;
        double rateStart = nowMs(), loopHz = 0, camHz = 0;
        // Safety watch: what the turret was doing when the current push started
        double pushDir = 0, pushStartMs = 0, pushTurret = 0, pushBear = 0;

        while (opModeIsActive()) {
            // ---------- Odometry + turret angle: every loop ----------
            double[] s = new double[7];
            if (pinpoint != null) {
                pinpoint.update();
                if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                    s[X] = pinpoint.getPosX(DistanceUnit.MM);
                    s[Y] = pinpoint.getPosY(DistanceUnit.MM);
                    s[HEAD] = pinpoint.getHeading(AngleUnit.RADIANS);
                    s[RATE] = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                    s[ODO] = 1;
                }
            }
            double turretDeg = turret == null ? 0 : turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;  // + = LEFT
            s[TUR] = turretDeg;
            s[T] = nowMs();
            hist[histCount++ % HIST] = s;
            boolean odoOk = s[ODO] == 1;

            if (pressed(gamepad1.right_bumper, 0)) {
                if (fault != null) { fault = null; autoAim = true; } else autoAim = !autoAim;
                pushDir = 0;
            }
            if (pressed(gamepad1.a, 1)) correctionOn = !correctionOn;
            if (pressed(gamepad1.y, 2)) {
                for (int i = 0; i < tags.length; i++) tags[i] = new Tag();
                camTargetMs = -1e9;
            }
            if (pressed(gamepad1.back, 3)) {
                checks = 0; sumBear = 0; sumDist = 0; maxBear = 0; maxDist = 0; bearErr = 0; distErr = 0;
            }

            // ---------- Limelight: only when there is a NEW frame ----------
            LLResult r = limelight == null ? null : limelight.getLatestResult();
            if (r != null && r.getTimestamp() != lastFrameTs) {
                lastFrameTs = r.getTimestamp();
                frames++;
                double[] then = null;
                if (r.isValid() && r.getStaleness() < VISION_MAX_STALE_MS) {
                    latencyMs = r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency();
                    then = stateAt(nowMs() - latencyMs);
                }
                if (then != null) {
                    double sumB = 0;
                    int nB = 0;
                    for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                        int id = f.getFiducialId();
                        if (id < FIRST_TAG || id > LAST_TAG) continue;
                        Tag t = tags[id - FIRST_TAG];
                        t.seenMs = nowMs();
                        t.camBear = -f.getTargetXDegrees();
                        t.camDist = 0;
                        Pose3D cp = f.getTargetPoseCameraSpace();
                        if (cp != null) {
                            // Camera space: x right, y down, z forward
                            Position p = cp.getPosition().toUnit(DistanceUnit.MM);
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
                        if (t.frames > 0) {
                            if (correctionOn && Math.hypot(mx - t.x, my - t.y) > OUTLIER_MM) {
                                if (++t.outliers < OUTLIER_FRAMES) continue;
                                t.frames = 0;   // it really moved: learn it again
                            } else {
                                bearErr = wrapDeg(Math.toDegrees(Math.atan2(t.y - cam[1], t.x - cam[0]) - cam[2]) - t.camBear);
                                distErr = Math.hypot(t.x - cam[0], t.y - cam[1]) - t.camDist;
                                checks++;
                                sumBear += Math.abs(bearErr);
                                sumDist += Math.abs(distErr);
                                maxBear = Math.max(maxBear, Math.abs(bearErr));
                                maxDist = Math.max(maxDist, Math.abs(distErr));
                            }
                        }
                        t.outliers = 0;
                        if (correctionOn || t.frames == 0) {
                            t.frames++;
                            double a = Math.max(VISION_BLEND, 1.0 / t.frames);   // plain average first, then smooth
                            t.x += a * (mx - t.x);
                            t.y += a * (my - t.y);
                        }
                    }
                    if (nB > 0) {
                        camTarget = (CAMERA_ON_TURRET ? then[TUR] : 0) + CAMERA_YAW_OFFSET_DEG + sumB / nB;
                        camTargetMs = nowMs();
                    }
                }
            }

            // ---------- Where should the turret point? ----------
            int learned = 0, visible = 0;
            double gx = 0, gy = 0, camBear = 0;
            StringBuilder seen = new StringBuilder();
            for (int i = 0; i < tags.length; i++) {
                Tag t = tags[i];
                if (t.frames > 0) { gx += t.x; gy += t.y; learned++; }
                if (nowMs() - t.seenMs < SEEN_MS) { camBear += t.camBear; visible++; seen.append(FIRST_TAG + i).append(' '); }
            }
            if (visible > 0) camBear /= visible;

            double target = Double.NaN, distIn = 0;
            String source;
            if (odoOk && learned > 0) {
                double[] p = pivot(s);
                gx /= learned;
                gy /= learned;
                target = wrapDeg(Math.toDegrees(Math.atan2(gy - p[1], gx - p[0]) - s[HEAD]));
                distIn = Math.hypot(gx - p[0], gy - p[1]) / 25.4;
                source = visible > 0 && correctionOn ? "CAMERA + ODOMETRY" : "ODOMETRY ONLY";
            } else if (nowMs() - camTargetMs < SEEN_MS) {
                target = camTarget;
                source = "CAMERA ONLY" + (odoOk ? "" : " (no odometry)");
            } else {
                source = "no target yet: point the camera at tags 34-37";
            }

            // ---------- Move the turret ----------
            double cmd = 0, err = 0;   // + = LEFT
            double limit = TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG;
            boolean manual = gamepad1.x || gamepad1.b;
            String state;
            if (manual) {
                cmd = (gamepad1.x ? TEST_MANUAL_POWER : 0) - (gamepad1.b ? TEST_MANUAL_POWER : 0);
                state = "MANUAL";
            } else if (fault != null) {
                state = "STOPPED";
            } else if (!autoAim) {
                state = "AUTO-AIM OFF";
            } else if (Double.isNaN(target)) {
                state = "waiting for tags";
            } else {
                state = Math.abs(target) > limit ? "OUT OF RANGE, turn the robot" : "AIMING";
                err = clamp(target, limit) - turretDeg;
                if (Math.abs(err) > TURRET_DEADBAND_DEG) cmd = TEST_KP * err + Math.signum(err) * TEST_KS;
                else if (Math.abs(target) <= limit) state = "LOCKED";
                if (odoOk) cmd -= TURRET_FF_GAIN * s[RATE] / TURRET_MAX_DEG_PER_SEC;   // cancel out the robot turning
                cmd = clamp(cmd, TEST_MAX_POWER);
            }
            if (turretDeg >= limit && cmd > 0) cmd = 0;
            if (turretDeg <= -limit && cmd < 0) cmd = 0;

            // ---------- Safety: stop if the turret is going the wrong way or is stuck ----------
            boolean pushing = !manual && Math.abs(cmd) > 0.1;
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
                if (fault != null) cmd = 0;
            }
            if (turret != null) turret.setPower(turretDir * cmd);

            loops++;
            double span = nowMs() - rateStart;
            if (span > 1000) {
                loopHz = loops * 1000 / span;
                camHz = frames * 1000 / span;
                loops = 0; frames = 0; rateStart = nowMs();
            }

            // ---------- Telemetry ----------
            if (turret == null) telemetry.addLine("!!! NO TURRET MOTOR: name it \"" + TURRET_NAME + "\" in the config");
            if (fault != null) telemetry.addLine("!!! STOPPED: " + fault + " (RIGHT BUMPER = try again)");
            telemetry.addData("STATE", state);
            telemetry.addData("SOURCE", source);
            telemetry.addData("TURRET", String.format("at %.1f | target %s | error %.1f deg | power %.2f", turretDeg,
                    Double.isNaN(target) ? "-" : String.format("%.1f", target), err, cmd));
            telemetry.addData("Tags 34-37 seen", (seen.length() > 0 ? seen.toString() : "none ") + "| learned " + learned + " of " + tags.length);
            if (distIn > 0) telemetry.addData("Distance", String.format("%.1f in", distIn));
            telemetry.addData("ODO", odoOk ? String.format("X %.1f in | Y %.1f in | hdg %.1f deg",
                    s[X] / 25.4, s[Y] / 25.4, Math.toDegrees(s[HEAD]))
                    : pinpoint == null ? "NO PINPOINT" : "NOT READY: " + pinpoint.getDeviceStatus());
            telemetry.addLine("---- ODO vs CAMERA ----");
            telemetry.addData("correction", correctionOn ? "ON" : "OFF (testing drift)");
            telemetry.addData("last", String.format("%.2f deg | %.2f in", bearErr, distErr / 25.4));
            telemetry.addData("average", checks == 0 ? "no checks yet" : String.format("%.2f deg | %.2f in (%d checks)",
                    sumBear / checks, sumDist / checks / 25.4, checks));
            telemetry.addData("worst", String.format("%.2f deg | %.2f in", maxBear, maxDist / 25.4));
            telemetry.addData("speed", String.format("loop %.0f Hz | camera %.0f fps | delay %.0f ms | Limelight %s", loopHz, camHz, latencyMs,
                    limelight == null ? "NOT IN CONFIG" : limelight.isConnected() ? "ok" : "NOT CONNECTED"));
            telemetry.addLine("RB auto-aim | X/B manual | A correction | Y forget | BACK reset stats");
            telemetry.update();
        }

        if (turret != null) turret.setPower(0);
        if (limelight != null) limelight.stop();
    }
}
