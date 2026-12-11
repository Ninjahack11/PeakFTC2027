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
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/*
 * ===================== TURRET TRACKING + ODOMETRY TEST =====================
 * Start the robot ANYWHERE on the field (turret must still be CENTERED at INIT).
 * Uses the same settings as the match TeleOps (all constants live in MainTeleOp.java).
 * The shooter and intake are NOT used. Gate stays closed.
 *
 * INIT:  D-pad LEFT = BLUE (tags 38-45)   D-pad RIGHT = RED (tags 30-37)
 *
 * gamepad 1:
 *   Sticks ........ drive (robot-centric, 60% speed)
 *   A ............. camera correction of odometry ON / OFF
 *   B ............. turret aims by ODOMETRY ONLY (ignores the camera for aiming)
 *   X ............. "the other cell is up"
 *   Y ............. forget learned cell positions (re-learn from the camera)
 *   BACK .......... reset the error statistics
 *
 * HOW TO TEST THE ODOMETRY:
 *   1. Point the camera at your HIVE until "learned" shows for the up cell.
 *   2. Press A (correction OFF) and B (odometry-only aim).
 *   3. Drive around, spin, strafe for 30+ s. The turret should keep pointing at the cell.
 *   4. Whenever the camera sees the cell, "ODO vs CAMERA" shows how far odometry has drifted.
 *      Good: bearing error under ~2 deg, distance error under ~3 in.
 * ==========================================================================
 */
@TeleOp(name = "Turret Tracking Test", group = "Test")
public class TurretTrackingTest extends LinearOpMode {

    static final double DRIVE_SCALE = 0.6;

    private final boolean[] prev = new boolean[8];

    private boolean edge(boolean now, int i) {
        boolean p = now && !prev[i];
        prev[i] = now;
        return p;
    }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        final double turretDir = TURRET_POSITIVE_IS_LEFT ? 1 : -1;
        final double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        final boolean heightDetect = CAMERA_HEIGHT_MM > 0;

        DcMotor fl = hardwareMap.get(DcMotor.class, FL_NAME);
        DcMotor fr = hardwareMap.get(DcMotor.class, FR_NAME);
        DcMotor bl = hardwareMap.get(DcMotor.class, BL_NAME);
        DcMotor br = hardwareMap.get(DcMotor.class, BR_NAME);
        fl.setDirection(REVERSE_FL ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        bl.setDirection(REVERSE_BL ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        fr.setDirection(REVERSE_FR ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        br.setDirection(REVERSE_BR ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        DcMotor[] wheels = {fl, fr, bl, br};
        for (DcMotor w : wheels) {
            w.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            w.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        Servo gate = hardwareMap.get(Servo.class, GATE_NAME);
        gate.setPosition(GATE_BLOCK_POS);

        DcMotor turret = hardwareMap.get(DcMotor.class, TURRET_NAME);
        if (REVERSE_TURRET) turret.setDirection(DcMotorSimple.Direction.REVERSE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        Limelight3A limelight = null;
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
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

        // ----- INIT: pick alliance, show checks -----
        boolean red = false;
        while (opModeInInit()) {
            if (gamepad1.dpad_left) red = false;
            if (gamepad1.dpad_right) red = true;
            if (pinpoint != null) pinpoint.update();
            telemetry.addLine("D-pad LEFT = BLUE | D-pad RIGHT = RED");
            telemetry.addLine(red ? ">>> RED (tags 30-37)" : ">>> BLUE (tags 38-45)");
            telemetry.addLine("Turret CENTERED? Robot STILL? Robot can be anywhere.");
            telemetry.addData("Pinpoint", pinpoint == null ? "NOT FOUND (test can't run odometry)" : pinpoint.getDeviceStatus().toString());
            StringBuilder ids = new StringBuilder();
            if (limelight != null) {
                LLResult r = limelight.getLatestResult();
                if (r != null && r.isValid()) {
                    for (LLResultTypes.FiducialResult f : r.getFiducialResults()) ids.append(f.getFiducialId()).append(' ');
                }
            }
            telemetry.addData("Limelight", limelight == null ? "NOT FOUND" : ("tags seen now: " + (ids.length() > 0 ? ids : "none")));
            telemetry.addData("Turret deg", String.format("%.1f", turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG));
            telemetry.update();
        }

        double[] cellX = new double[2], cellY = new double[2];
        boolean[] cellKnown = new boolean[2];
        int raisedCell = red ? RED_START_RAISED : BLUE_START_RAISED;
        int tipVotes = 0;
        boolean correctionOn = true, odoOnlyAim = false;
        double lastTurretCmd = 0;
        // Error statistics: odometry prediction vs what the camera actually sees
        int nChecks = 0;
        double sumBearErr = 0, maxBearErr = 0, sumDistErr = 0, maxDistErr = 0, lastBearErr = 0, lastDistErr = 0;
        double maxTurretErr = 0;

        while (opModeIsActive()) {
            // ----- Odometry -----
            boolean odoOk = false;
            double px = 0, py = 0, heading = 0, turnRateDeg = 0;
            if (pinpoint != null) {
                pinpoint.update();
                odoOk = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
                if (odoOk) {
                    px = pinpoint.getPosX(DistanceUnit.MM);
                    py = pinpoint.getPosY(DistanceUnit.MM);
                    heading = pinpoint.getHeading(AngleUnit.RADIANS);
                    turnRateDeg = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                }
            }

            // ----- Drive (robot-centric, so drive problems can't hide odometry problems) -----
            double y = -gamepad1.left_stick_y, x = gamepad1.left_stick_x * STRAFE_FIX, rx = gamepad1.right_stick_x;
            double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0) / DRIVE_SCALE;
            fl.setPower((y + x + rx) / denom);
            bl.setPower((y - x + rx) / denom);
            fr.setPower((y - x - rx) / denom);
            br.setPower((y + x - rx) / denom);

            // ----- Buttons -----
            if (edge(gamepad1.a, 0)) correctionOn = !correctionOn;
            if (edge(gamepad1.b, 1)) odoOnlyAim = !odoOnlyAim;
            if (edge(gamepad1.x, 2)) { raisedCell = 1 - raisedCell; tipVotes = 0; }
            if (edge(gamepad1.y, 3)) { cellKnown[0] = false; cellKnown[1] = false; }
            if (edge(gamepad1.back, 4)) {
                nChecks = 0; sumBearErr = 0; maxBearErr = 0; sumDistErr = 0; maxDistErr = 0; maxTurretErr = 0;
            }

            // ----- Camera pose on the field (odometry frame) -----
            double turretLeftDeg = turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
            double camX, camY, camHead;
            double pivX = px + TURRET_X_MM * Math.cos(heading) - TURRET_Y_MM * Math.sin(heading);
            double pivY = py + TURRET_X_MM * Math.sin(heading) + TURRET_Y_MM * Math.cos(heading);
            if (CAMERA_ON_TURRET) {
                double tHead = heading + Math.toRadians(turretLeftDeg);
                camX = pivX + CAMERA_FWD_OF_PIVOT_MM * Math.cos(tHead);
                camY = pivY + CAMERA_FWD_OF_PIVOT_MM * Math.sin(tHead);
                camHead = tHead + Math.toRadians(CAMERA_YAW_OFFSET_DEG);
            } else {
                camX = px + CAMERA_X_MM * Math.cos(heading) - CAMERA_Y_MM * Math.sin(heading);
                camY = py + CAMERA_X_MM * Math.sin(heading) + CAMERA_Y_MM * Math.cos(heading);
                camHead = heading + Math.toRadians(CAMERA_YAW_OFFSET_DEG);
            }

            // ----- Vision: average every visible tag per cell -----
            int[] nTags = new int[2], n3d = new int[2];
            double[] sumBear = new double[2], sumDist = new double[2], sumHeight = new double[2];
            StringBuilder seenIds = new StringBuilder();
            if (limelight != null) {
                LLResult r = limelight.getLatestResult();
                if (r != null && r.isValid() && r.getStaleness() < VISION_MAX_STALE_MS) {
                    for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                        int c = cellOf(f.getFiducialId(), red);
                        if (c < 0) continue;
                        seenIds.append(f.getFiducialId()).append(' ');
                        Pose3D camPose = f.getTargetPoseCameraSpace();
                        if (camPose != null) {
                            Position p = camPose.getPosition().toUnit(DistanceUnit.MM);
                            double fwdFlat = p.z * Math.cos(pitch) + p.y * Math.sin(pitch);
                            double up = p.z * Math.sin(pitch) - p.y * Math.cos(pitch);
                            double dist = Math.hypot(p.x, fwdFlat);
                            if (dist > VISION_MIN_DIST_MM && dist < VISION_MAX_DIST_MM) {
                                sumBear[c] += Math.toDegrees(Math.atan2(-p.x, fwdFlat));
                                sumDist[c] += dist;
                                sumHeight[c] += CAMERA_HEIGHT_MM + up;
                                n3d[c]++;
                                nTags[c]++;
                                continue;
                            }
                        }
                        sumBear[c] += -f.getTargetXDegrees();
                        nTags[c]++;
                    }
                }
            }
            double[] cellBear = new double[2], cellDist = new double[2];
            for (int c = 0; c < 2; c++) {
                if (nTags[c] > 0) cellBear[c] = sumBear[c] / nTags[c];
                if (n3d[c] > 0) cellDist[c] = sumDist[c] / n3d[c];
            }

            if (heightDetect) {
                int vote = -1;
                for (int c = 0; c < 2 && vote < 0; c++) {
                    if (n3d[c] > 0) vote = (sumHeight[c] / n3d[c] > RAISED_THRESHOLD_MM) ? c : 1 - c;
                }
                if (vote >= 0 && vote != raisedCell) {
                    if (++tipVotes >= HIVE_STATE_FRAMES) { raisedCell = vote; tipVotes = 0; }
                } else if (vote == raisedCell) tipVotes = 0;
            }

            boolean steady = Math.abs(turnRateDeg) < VISION_MAX_TURN_DEG_S && Math.abs(lastTurretCmd) < VISION_MAX_TURRET_POWER;
            for (int c = 0; c < 2; c++) {
                if (n3d[c] == 0 || !odoOk) continue;
                // 1) CHECK: where does odometry think the cell is, vs where the camera sees it?
                if (cellKnown[c] && steady) {
                    double predBear = wrapDeg(Math.toDegrees(Math.atan2(cellY[c] - camY, cellX[c] - camX) - camHead));
                    double predDist = Math.hypot(cellX[c] - camX, cellY[c] - camY);
                    lastBearErr = wrapDeg(predBear - cellBear[c]);
                    lastDistErr = predDist - cellDist[c];
                    nChecks++;
                    sumBearErr += Math.abs(lastBearErr);
                    sumDistErr += Math.abs(lastDistErr);
                    maxBearErr = Math.max(maxBearErr, Math.abs(lastBearErr));
                    maxDistErr = Math.max(maxDistErr, Math.abs(lastDistErr));
                }
                // 2) CORRECT (only if correction is ON, or the cell was never learned)
                if (steady && (correctionOn || !cellKnown[c])) {
                    double ray = camHead + Math.toRadians(cellBear[c]);
                    double mx = camX + cellDist[c] * Math.cos(ray), my = camY + cellDist[c] * Math.sin(ray);
                    if (!cellKnown[c]) { cellX[c] = mx; cellY[c] = my; cellKnown[c] = true; }
                    else { cellX[c] += VISION_BLEND * (mx - cellX[c]); cellY[c] += VISION_BLEND * (my - cellY[c]); }
                }
            }

            // ----- Turret -----
            String aimStatus;
            double cmd = 0, target = Double.NaN;
            int aimCell = raisedCell;
            if (!odoOnlyAim && nTags[aimCell] > 0 && CAMERA_ON_TURRET) {
                target = turretLeftDeg + CAMERA_YAW_OFFSET_DEG + cellBear[aimCell];
                aimStatus = "CAMERA";
            } else {
                if (!cellKnown[aimCell] && cellKnown[1 - aimCell]) aimCell = 1 - aimCell;
                if (cellKnown[aimCell] && odoOk) {
                    target = wrapDeg(Math.toDegrees(Math.atan2(cellY[aimCell] - pivY, cellX[aimCell] - pivX) - heading));
                    aimStatus = "ODOMETRY" + (aimCell != raisedCell ? " (other cell, approx)" : "");
                } else {
                    aimStatus = "nothing learned yet: point camera at the HIVE";
                }
            }
            double turretErr = 0;
            if (!Double.isNaN(target)) {
                double maxDeg = TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG;
                if (Math.abs(target) > maxDeg) aimStatus += " | OUT OF RANGE";
                target = clamp(target, maxDeg);
                turretErr = target - turretLeftDeg;
                if (Math.abs(turretErr) > TURRET_DEADBAND_DEG) cmd = TURRET_KP * turretErr;
                if (odoOk) cmd += -TURRET_FF_GAIN * turnRateDeg / TURRET_MAX_DEG_PER_SEC;
                cmd = clamp(cmd, TURRET_MAX_POWER);
                maxTurretErr = Math.max(maxTurretErr, Math.abs(turretErr));
            }
            double stopAt = TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG;
            if (turretLeftDeg >= stopAt && cmd > 0) cmd = 0;
            if (turretLeftDeg <= -stopAt && cmd < 0) cmd = 0;
            lastTurretCmd = cmd;
            turret.setPower(turretDir * cmd);

            // ----- Telemetry -----
            telemetry.addLine(red ? "RED (30-37)" : "BLUE (38-45)");
            telemetry.addData("MODE", String.format("correction %s | aim %s",
                    correctionOn ? "ON" : "OFF (testing drift)", odoOnlyAim ? "ODOMETRY ONLY" : "camera first"));
            telemetry.addData("ODO", odoOk ? String.format("X %.1f in | Y %.1f in | hdg %.1f deg | turn %.0f deg/s",
                    px / 25.4, py / 25.4, Math.toDegrees(heading), turnRateDeg)
                    : (pinpoint == null ? "NO PINPOINT" : "NOT READY: " + pinpoint.getDeviceStatus()));
            telemetry.addData("TURRET", String.format("%.1f deg | target %s | err %.1f | %s", turretLeftDeg,
                    Double.isNaN(target) ? "-" : String.format("%.1f", target), turretErr, aimStatus));
            telemetry.addData("HIVE", String.format("UP: %s %s | our tags seen: %s",
                    raisedCell == CELL_FAR ? "FAR" : "AUDIENCE", heightDetect ? "(auto)" : "(manual X)",
                    seenIds.length() > 0 ? seenIds : "none"));
            for (int c = 0; c < 2; c++) {
                String nm = c == CELL_FAR ? "FAR cell" : "AUD cell";
                String seen = nTags[c] > 0 ? String.format("cam %.1f deg %.1f in%s | ", cellBear[c], cellDist[c] / 25.4,
                        n3d[c] > 0 ? String.format(" h %.1f in", sumHeight[c] / n3d[c] / 25.4) : "") : "";
                telemetry.addData(nm, seen + (cellKnown[c]
                        ? String.format("learned at %.1f, %.1f in", cellX[c] / 25.4, cellY[c] / 25.4) : "not learned"));
            }
            telemetry.addLine("---- ODO vs CAMERA (odometry error) ----");
            telemetry.addData("last", String.format("bearing %.2f deg | distance %.2f in", lastBearErr, lastDistErr / 25.4));
            telemetry.addData("average", nChecks == 0 ? "no checks yet" : String.format("bearing %.2f deg | distance %.2f in (%d checks)",
                    sumBearErr / nChecks, sumDistErr / nChecks / 25.4, nChecks));
            telemetry.addData("worst", String.format("bearing %.2f deg | distance %.2f in | turret err %.1f deg",
                    maxBearErr, maxDistErr / 25.4, maxTurretErr));
            telemetry.addLine("A corr on/off | B odo-only aim | X other cell up | Y forget | BACK reset stats");
            telemetry.update();
        }

        for (DcMotor w : wheels) w.setPower(0);
        turret.setPower(0);
        if (limelight != null) limelight.stop();
    }
}
