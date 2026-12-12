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
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/*
 * ============== AUTO SHOOTER: turret aims with Limelight + odometry, RPM set from distance ==============
 * Config names: outtake, intake, gate, turret, limelight, pinpoint. Turret CENTERED before INIT.
 *
 * INIT ............. D-pad left/right picks the HIVE cell to aim at (pick the one that is UP)
 *
 *   A ............... shooter ON (RPM follows the distance automatically)
 *   X ............... intake ON / OFF
 *   RIGHT TRIGGER ... (hold) SHOOT: opens the stopper and feeds balls
 *   START ........... turret auto-aim ON / OFF
 *   B ............... STOP EVERYTHING (shooter, intake, stopper, turret)
 *
 *   Calibration only: D-pad up/down = RPM +25 / -25,  RIGHT BUMPER = "that went in" (saves this RPM for this distance)
 * =====================================================================================================
 */
@TeleOp(name = "Auto Shooter", group = "Test")
public class TurretShooterTest extends LinearOpMode {
    static final double FEED_OK_RPM = 40;          // only feeds a ball when the wheel is this close: at 55 deg the hit window is about +-40-60 RPM

    static final double GATE_FIRST_MS = 600;       // the stopper gets this long to open before any ball is pushed
    static final double JAM_MS = 500;              // intake pushing but not turning for this long = jammed, so stop

    static final double RELIEF_MS = 250, RELIEF_POWER = 0.5;   // back the balls off the stopper so it's free to move

    static final double TRIM_STEP = 25;            // D-pad up/down RPM step (calibration)

    private final ShotModel model = new ShotModel();
    private final FlywheelControl wheel = new FlywheelControl();
    private final File file = AppUtil.getInstance().getSettingsFile("peak_shooter.txt");
    private DcMotorEx outtake;
    private VoltageSensor battery;
    private String saveNote = "", angleNote = "finding it...";
    private double cameraPitchDeg = CAMERA_PITCH_DEG == 0 ? 43 : CAMERA_PITCH_DEG;   // Limelight tilt, measured from the tags

    private final boolean[] held = new boolean[16];

    private boolean pressed(boolean now, int i) {
        boolean p = now && !held[i];
        held[i] = now;
        return p;
    }

    private void load() {
        wheel.kS = 0;
        wheel.kV = kV * NOMINAL_VOLTS / 12;        // the gains you tuned by hand, until auto-tune is run
        wheel.kP = kP;
        wheel.kI = kI;
        if (!file.exists()) return;
        try {
            for (String line : ReadWriteFile.readFile(file).split("\n")) {
                String[] p = line.trim().split(" ");
                if (p[0].equals("shot")) model.shots.add(new double[]{Double.parseDouble(p[1]), Double.parseDouble(p[2])});
                if (p[0].equals("angle")) { cameraPitchDeg = Double.parseDouble(p[1]); angleNote = "saved"; }   // camera tilt, not the launch angle
                // "gate" lines from older versions are ignored: the stopper positions are GATE_OPEN_POS / GATE_BLOCK_POS
                if (p[0].equals("pid")) {
                    wheel.kS = Double.parseDouble(p[1]);
                    wheel.kV = Double.parseDouble(p[2]);
                    wheel.kP = Double.parseDouble(p[3]);
                    wheel.kI = Double.parseDouble(p[4]);
                    wheel.tuned = true;
                }
            }
        } catch (Exception e) {
            saveNote = "couldn't read the saved shots";
        }
        model.refit();
    }

    private void save() {
        StringBuilder s = new StringBuilder();
        if (wheel.tuned) s.append("pid ").append(wheel.kS).append(' ').append(wheel.kV).append(' ').append(wheel.kP).append(' ').append(wheel.kI).append('\n');
        if (angleNote.equals("found") || angleNote.equals("saved") || !model.shots.isEmpty()) s.append("angle ").append(cameraPitchDeg).append(' ').append(model.exitHeightIn).append('\n');
        for (double[] x : model.shots) s.append("shot ").append(x[0]).append(' ').append(x[1]).append('\n');
        try {
            ReadWriteFile.writeFileOrThrow(file, s.toString());
        } catch (Exception e) {
            saveNote = "COULD NOT SAVE to the robot";
        }
    }

    /** Plain-English reason the Limelight is or isn't working. */
    private static String limelightStatus(Limelight3A ll, String error, int first) {
        if (ll == null) return "NOT IN THE CONFIG: plug it in, Scan, and name it \"" + LIMELIGHT_NAME + "\" (" + error + ")";
        if (!ll.isConnected()) return "NOT CONNECTED: check its USB cable to the Control Hub, then restart the robot";
        if (!ll.isRunning()) return "connected, but not running";
        LLResult r = ll.getLatestResult();
        if (r == null) return "connected, but sending no pictures yet (it takes ~30 s to boot)";
        if (r.getStaleness() > 500) return String.format("FROZEN: last picture was %d ms ago", r.getStaleness());
        if (r.getPipelineIndex() != LIMELIGHT_PIPELINE) return "on pipeline " + r.getPipelineIndex() + ", should be " + LIMELIGHT_PIPELINE;
        StringBuilder all = new StringBuilder();
        boolean ours = false, has3d = false;
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int id = f.getFiducialId();
            all.append(id).append(' ');
            if (id >= first && id <= first + 3) {
                ours = true;
                if (f.getTargetPoseCameraSpace() != null && f.getTargetPoseCameraSpace().getPosition().z > 0.1) has3d = true;
            }
        }
        if (all.length() == 0) return "working, but sees NO TAGS. If it's pointed at them, pipeline 0's ID filter may be set to 20 again: clear it";
        if (!ours) return "working, but only sees tags " + all + "(not " + first + "-" + (first + 3) + ")";
        if (!has3d) return "sees " + first + "-" + (first + 3) + " but no distance: turn on Full 3D in pipeline 0";
        return "OK, sees " + all;
    }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        telemetry.setMsTransmissionInterval(100);
        final double turretDir = TURRET_POSITIVE_IS_LEFT ? 1 : -1;

        outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (REVERSE_OUTTAKE) outtake.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (REVERSE_INTAKE) intake.setDirection(DcMotorSimple.Direction.REVERSE);

        Servo gate = hardwareMap.get(Servo.class, GATE_NAME);

        DcMotor turret = hardwareMap.get(DcMotor.class, TURRET_NAME);
        if (REVERSE_TURRET) turret.setDirection(DcMotorSimple.Direction.REVERSE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        battery = hardwareMap.voltageSensor.iterator().next();

        Limelight3A limelight = null;
        String llError = "";
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
            llError = String.valueOf(e.getMessage());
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

        RobotPose pose = new RobotPose(hardwareMap);
        TagTurretTracker tracker = new TagTurretTracker();
        tracker.aimAtOpening = true;
        load();
        gate.setPosition(GATE_BLOCK_POS);
        AutoAngle auto = new AutoAngle();
        ElapsedTime angleTimer = new ElapsedTime();
        tracker.pitchDeg = cameraPitchDeg;

        final int[] CELLS = {34, 38, 42, 30};
        final String[] CELL_NAMES = {"RED audience (34-37)", "BLUE audience (38-41)", "BLUE far (42-45)", "RED far (30-33)"};
        int cellIdx = 0;
        while (opModeInInit()) {
            if (pinpoint != null) pinpoint.update();
            if (pressed(gamepad1.dpad_right, 10)) cellIdx = (cellIdx + 1) % CELLS.length;
            if (pressed(gamepad1.dpad_left, 11)) cellIdx = (cellIdx + CELLS.length - 1) % CELLS.length;
            if (tracker.firstTag != CELLS[cellIdx]) { tracker.firstTag = CELLS[cellIdx]; tracker.forgetTags(); }
            telemetry.addData("AIM AT", CELL_NAMES[cellIdx] + "   (D-pad left/right to change; pick the cell that is UP)");
            telemetry.addLine("THE TURRET WILL MOVE. Turret CENTERED? Robot STILL? Press START.");
            telemetry.addData("LIMELIGHT", limelightStatus(limelight, llError, tracker.firstTag));
            telemetry.addData("Pinpoint", pinpoint == null ? "NOT IN CONFIG" : pinpoint.getDeviceStatus().toString());
            telemetry.addData("Backup IMU", pose.hasImu() ? "found" : "none");
            telemetry.addData("Saved shots", model.shots.size());
            telemetry.addLine("A shooter | X intake | hold RT shoot | START auto-aim | B STOP ALL");
            telemetry.update();
        }

        boolean wheelOn = false, intakeOn = false, autoAim = true, wasReady = false;
        boolean jammed = false, intakeEncoderWorks = false;
        ElapsedTime gateOpenFor = new ElapsedTime(), jamTimer = new ElapsedTime();
        double distSmooth = 0, targetRpm = 0, trim = 0;
        ElapsedTime loopTimer = new ElapsedTime(), steady = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = Math.max(loopTimer.seconds(), 1e-3);
            loopTimer.reset();

            // ---------- Sensors + turret ----------
            boolean odoOk = false;
            double px = 0, py = 0, h = 0, rate = 0;
            if (pinpoint != null) {
                pinpoint.update();
                odoOk = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
                if (odoOk) {
                    px = pinpoint.getPosX(DistanceUnit.MM);
                    py = pinpoint.getPosY(DistanceUnit.MM);
                    h = pinpoint.getHeading(AngleUnit.RADIANS);
                    rate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                }
            }
            pose.update(odoOk, px, py, h, rate);
            tracker.poseSource = pose.source;

            // ---------- Buttons ----------
            boolean stopAll = gamepad1.b;
            if (pressed(gamepad1.start, 0)) {
                if (tracker.fault != null) { tracker.clearFault(); autoAim = true; } else autoAim = !autoAim;
            }
            if (gamepad1.a) wheelOn = true;
            if (pressed(gamepad1.x, 8)) { intakeOn = !intakeOn; jammed = false; }
            if (stopAll) { wheelOn = false; intakeOn = false; autoAim = false; }
            boolean shooting = gamepad1.right_trigger > 0.2 && !stopAll;
            double step = 0;
            if (pressed(gamepad1.dpad_up, 3)) step += TRIM_STEP;
            if (pressed(gamepad1.dpad_down, 4)) step -= TRIM_STEP;
            trim += step;

            double turretDeg = turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
            tracker.update(limelight, pose.ok, pose.x, pose.y, pose.heading, pose.turnRateDeg, turretDeg, autoAim);
            turret.setPower(turretDir * tracker.cmd);

            // ---------- Launch angle, from the tags (frozen once real shots are saved) ----------
            tracker.auto = model.shots.isEmpty() ? auto : null;
            if (model.shots.isEmpty() && !wheelOn && angleTimer.seconds() > 1) {
                angleTimer.reset();
                if (auto.solve()) {
                    if (!auto.trusted()) angleNote = angleNote.equals("saved") || angleNote.equals("found") ? angleNote : String.format("NOT SURE (tags look like %.0f deg): is the %d-%d cell UP on a real hive?", auto.tagLookDeg, tracker.firstTag, tracker.firstTag + 3);
                    else {
                        boolean first = !angleNote.equals("found");
                        angleNote = "found";
                        if (first || Math.abs(auto.angleDeg - cameraPitchDeg) > 0.8) {
                            cameraPitchDeg = auto.angleDeg;      // camera tilt only: the launch angle stays ShotModel.LAUNCH_ANGLE_DEG
                            tracker.pitchDeg = auto.angleDeg;
                            tracker.forgetTags();
                            distSmooth = 0;
                            save();
                        }
                    }
                }
            }

            // ---------- Distance -> RPM (held steady while shooting) ----------
            double d = tracker.shotDistIn;
            if (d > 0) distSmooth = distSmooth == 0 || Math.abs(d - distSmooth) > 12 ? d : distSmooth + 0.15 * (d - distSmooth);
            double modelRpm = distSmooth > 0 ? model.rpm(distSmooth) : Double.NaN;
            boolean reachable = d > 0 && !Double.isNaN(modelRpm) && modelRpm <= ShotModel.MAX_RPM;
            if (!shooting || step != 0) {
                double base = reachable ? modelRpm : outtakeRpm;   // no distance -> the TeleOp default RPM
                double want = Math.max(0, Math.min(ShotModel.MAX_RPM, base + trim));
                if (step != 0 || Math.abs(want - targetRpm) > 8) targetRpm = want;
            }

            double volts = battery.getVoltage();
            double velocity = outtake.getVelocity();
            double rpm = velocity * 60 / (TICKS_PER_REV * GEAR_RATIO);
            double errRpm = targetRpm - rpm;
            double power = 0;
            if (wheelOn) power = wheel.power(targetRpm * GEAR_RATIO * TICKS_PER_REV / 60, velocity, dt, volts, shooting, 0);
            else wheel.reset();
            outtake.setPower(power);
            if (!wheelOn || Math.abs(errRpm) > 40) steady.reset();
            boolean atSpeed = steady.milliseconds() > 150;
            boolean ready = atSpeed && tracker.locked;
            if (ready && !wasReady) gamepad1.rumble(80);
            wasReady = ready;

            // ---------- Stopper + intake ----------
            gate.setPosition(shooting ? GATE_OPEN_POS : GATE_BLOCK_POS);
            if (!shooting) gateOpenFor.reset();
            boolean relieving = false;   // no backward push: the intake only ever runs forward while shooting
            if (pressed(gamepad1.right_trigger > 0.2, 9)) jammed = false;
            double push;
            if (stopAll) push = 0;
            else if (relieving) push = -RELIEF_POWER;
            else if (shooting) push = gateOpenFor.milliseconds() > GATE_FIRST_MS && wheelOn && Math.abs(errRpm) < FEED_OK_RPM ? FEED_INTAKE_POWER : 0;
            else push = intakeOn ? INTAKE_POWER : 0;
            // Jam protection: pushing but not turning. (Only works if the intake's encoder cable is plugged in.)
            double intakeSpeed = Math.abs(intake.getVelocity());
            if (intakeSpeed > 300) intakeEncoderWorks = true;
            if (push <= 0 || intakeSpeed > 150) jamTimer.reset();
            if (intakeEncoderWorks && jamTimer.milliseconds() > JAM_MS) { jammed = true; intakeOn = false; }
            if (jammed && push > 0) push = 0;
            intake.setPower(push);

            // ---------- Calibration: save a shot that went in ----------
            if (pressed(gamepad1.right_bumper, 7)) {
                if (d > 0 && wheelOn && targetRpm > 500) {
                    model.shots.add(new double[]{distSmooth, targetRpm});
                    saveNote = String.format("%.0f in = %.0f RPM", distSmooth, targetRpm);
                    model.refit();
                    trim = 0;
                    save();
                } else saveNote = "not saved: need the shooter ON and the tags found";
            }

            // ---------- Telemetry ----------
            telemetry.addData("SHOOTER", (wheelOn ? (atSpeed ? "ON, at speed" : "ON, spinning up") : "OFF (press A)")
                    + String.format(" | LOOP %.0f ms%s", dt * 1000, dt > 0.025 ? " (SLOW)" : ""));
            telemetry.addData("RPM", String.format("%.0f / target %.0f (%s%s)", rpm, targetRpm,
                    reachable ? "from distance" : d > 0 ? "too far for the model: default" : "no distance yet: default",
                    trim != 0 ? String.format(", trim %+.0f", trim) : ""));
            telemetry.addData("DISTANCE", d > 0 ? String.format("%.1f in%s", distSmooth, tracker.offAxisDeg > 45 ? " (too far sideways)" : "") : "-");
            telemetry.addData("TURRET", String.format("%.1f deg | %s%s", turretDeg, !autoAim ? "auto-aim OFF (START)" : tracker.status, tracker.locked ? " | LOCKED" : ""));
            telemetry.addData("INTAKE / STOPPER", (shooting ? (push > 0 ? "FEEDING" : "waiting for speed") : intakeOn ? "ON" : "OFF")
                    + " / " + (shooting ? "OPEN" : "CLOSED")
                    + (jammed ? " | JAMMED: press X to retry" : shooting && !wheelOn ? " | press A first" : ""));
            telemetry.addData("LIMELIGHT", limelightStatus(limelight, llError, tracker.firstTag));
            telemetry.addData("SHOT", String.format("launch %.1f deg | camera tilt %.1f deg (%s)", model.angleDeg, cameraPitchDeg, angleNote));
            telemetry.addData("CALIBRATION", model.shots.isEmpty() ? "none yet: RPM is a guess (D-pad + RB to teach it)"
                    : String.format("%d shots, worst miss %.0f RPM%s", model.shots.size(), model.worstMissRpm,
                    model.outsideTested(distSmooth) ? " | NOT TESTED AT THIS DISTANCE" : ""));
            if (!saveNote.isEmpty()) telemetry.addData("Saved", saveNote);
            telemetry.addData("POSITION", String.format("%s | camera fix %.1f, %.1f in", pose.source, tracker.offX / 25.4, tracker.offY / 25.4));
            telemetry.addLine("A shooter | X intake | hold RT shoot | START auto-aim | B STOP ALL");
            telemetry.update();
        }
        outtake.setPower(0);
        intake.setPower(0);
        turret.setPower(0);
        gate.setPosition(GATE_BLOCK_POS);
        if (limelight != null) limelight.stop();
    }
}
