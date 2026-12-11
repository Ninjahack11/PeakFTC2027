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
 * ============== SHOOTER WITH CONTROLS: intake + outtake + gate + turret (wheels NOT used) ==============
 * Config names: outtake, intake, gate, turret, limelight, pinpoint. Turret CENTERED before INIT.
 * The turret aims at tags 34-37 and the RPM is set from the distance. Everything else is on gamepad 1:
 *
 *   A ............... shooter wheel ON           B ............. STOP shooter, intake and gate
 *   X ............... intake ON                  Y ............. intake OFF
 *   RIGHT TRIGGER ... (hold) SHOOT: opens the gate and feeds balls
 *   LEFT TRIGGER .... (hold) intake BACKWARD     LEFT BUMPER ... gate (stopper) open / close
 *   Left stick ...... up/down: slide the gate servo (to test it or fix its position)
 *   Right stick ..... turn the turret by hand    START ......... turret auto-aim on / off
 *   D-pad up/down ... RPM +50 / -50              right/left .... +10 / -10
 *   BACK ............ automatic RPM on / off     RIGHT BUMPER .. "that went in": save this RPM for this distance
 * =====================================================================================================
 */
@TeleOp(name = "Auto Shooter", group = "Test")
public class TurretShooterTest extends LinearOpMode {
    static final double FEED_OK_RPM = 100;         // while shooting, only feeds a ball when the wheel is this close to its target

    static final double GATE_FIRST_MS = 600;       // the gate gets this long to open before any ball is pushed
    static final double JAM_MS = 500;              // intake pushing but not turning for this long = jammed, so stop

    static final double RELIEF_MS = 250, RELIEF_POWER = 0.5;   // back the balls off the gate so it's free to move

    // Gate servo positions. The left stick changes them, and they're remembered on the robot.
    private double gateOpenPos = 0.35, gateClosedPos = GATE_BLOCK_POS;

    private final ShotModel model = new ShotModel();
    private final FlywheelControl wheel = new FlywheelControl();
    private final File file = AppUtil.getInstance().getSettingsFile("peak_shooter.txt");
    private DcMotorEx outtake;
    private VoltageSensor battery;
    private String saveNote = "", angleNote = "finding it...";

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
                if (p[0].equals("angle")) { model.baseAngleDeg = Double.parseDouble(p[1]); model.exitHeightIn = Double.parseDouble(p[2]); angleNote = "saved"; }
                if (p[0].equals("gate")) { gateOpenPos = Double.parseDouble(p[1]); gateClosedPos = Double.parseDouble(p[2]); }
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
        s.append("gate ").append(gateOpenPos).append(' ').append(gateClosedPos).append('\n');
        if (wheel.tuned) s.append("pid ").append(wheel.kS).append(' ').append(wheel.kV).append(' ').append(wheel.kP).append(' ').append(wheel.kI).append('\n');
        if (angleNote.equals("found") || angleNote.equals("saved") || !model.shots.isEmpty()) s.append("angle ").append(model.baseAngleDeg).append(' ').append(model.exitHeightIn).append('\n');
        for (double[] x : model.shots) s.append("shot ").append(x[0]).append(' ').append(x[1]).append('\n');
        try {
            ReadWriteFile.writeFileOrThrow(file, s.toString());
        } catch (Exception e) {
            saveNote = "COULD NOT SAVE to the robot";
        }
    }

    /** Plain-English reason the Limelight is or isn't working. */
    private static String limelightStatus(Limelight3A ll, String error) {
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
            if (id >= TagTurretTracker.FIRST_TAG && id <= TagTurretTracker.LAST_TAG) {
                ours = true;
                if (f.getTargetPoseCameraSpace() != null && f.getTargetPoseCameraSpace().getPosition().z > 0.1) has3d = true;
            }
        }
        if (all.length() == 0) return "working, but sees NO TAGS. If it's pointed at them, pipeline 0's ID filter may be set to 20 again: clear it";
        if (!ours) return "working, but only sees tags " + all + "(not 34-37)";
        if (!has3d) return "sees 34-37 but no distance: turn on Full 3D in pipeline 0";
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
        gate.setPosition(gateClosedPos);
        AutoAngle auto = new AutoAngle();
        ElapsedTime angleTimer = new ElapsedTime();
        tracker.pitchDeg = model.baseAngleDeg;

        while (opModeInInit()) {
            if (pinpoint != null) pinpoint.update();
            telemetry.addLine("THE TURRET WILL MOVE. Turret CENTERED? Robot STILL? Press START.");
            telemetry.addData("LIMELIGHT", limelightStatus(limelight, llError));
            telemetry.addData("Pinpoint", pinpoint == null ? "NOT IN CONFIG" : pinpoint.getDeviceStatus().toString());
            telemetry.addData("Backup IMU", pose.hasImu() ? "found" : "none");
            telemetry.addData("Saved shots", model.shots.size());
            telemetry.update();
        }

        boolean wheelOn = false, intakeOn = false, gateOpen = false, autoAim = true, autoRpm = true, wasReady = false;
        boolean gateMoved = false, jammed = false, intakeEncoderWorks = false;
        ElapsedTime gateOpenFor = new ElapsedTime(), jamTimer = new ElapsedTime();
        double distSmooth = 0, targetRpm = 0, trim = 0, manualRpm = outtakeRpm;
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

            if (pressed(gamepad1.start, 0)) {
                if (tracker.fault != null) { tracker.clearFault(); autoAim = true; } else autoAim = !autoAim;
            }
            double turretDeg = turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
            double stick = -gamepad1.right_stick_x;                  // + = LEFT
            boolean manual = Math.abs(stick) > 0.15;
            tracker.update(limelight, pose.ok, pose.x, pose.y, pose.heading, pose.turnRateDeg, turretDeg, autoAim && !manual);
            double cmd = tracker.cmd, limit = TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG;
            if (manual) {
                cmd = stick * TURRET_POWER;
                if (turretDeg >= limit && cmd > 0) cmd = 0;
                if (turretDeg <= -limit && cmd < 0) cmd = 0;
            }
            turret.setPower(turretDir * cmd);

            // ---------- Buttons ----------
            boolean shooting = gamepad1.right_trigger > 0.2 && !gamepad1.b;
            if (gamepad1.a) wheelOn = true;
            if (pressed(gamepad1.x, 8)) { intakeOn = true; jammed = false; }
            if (gamepad1.y) intakeOn = false;
            if (pressed(gamepad1.left_bumper, 1)) gateOpen = !gateOpen;
            if (gamepad1.b) { wheelOn = false; intakeOn = false; gateOpen = false; }
            if (pressed(gamepad1.back, 2)) autoRpm = !autoRpm;
            double step = 0;
            if (pressed(gamepad1.dpad_up, 3)) step += STEP_BIG;
            if (pressed(gamepad1.dpad_down, 4)) step -= STEP_BIG;
            if (pressed(gamepad1.dpad_right, 5)) step += STEP_SMALL;
            if (pressed(gamepad1.dpad_left, 6)) step -= STEP_SMALL;

            // ---------- Launch angle, from the tags (frozen once real shots are saved) ----------
            tracker.auto = model.shots.isEmpty() ? auto : null;
            if (model.shots.isEmpty() && !wheelOn && angleTimer.seconds() > 1) {
                angleTimer.reset();
                if (auto.solve()) {
                    if (!auto.trusted()) angleNote = angleNote.equals("saved") || angleNote.equals("found") ? angleNote : String.format("NOT SURE (tags look like %.0f deg): is the 34-37 cell UP on a real hive?", auto.tagLookDeg);
                    else {
                        boolean first = !angleNote.equals("found");
                        angleNote = "found";
                        if (first || Math.abs(auto.angleDeg - model.baseAngleDeg) > 0.8) {
                            model.baseAngleDeg = auto.angleDeg;
                            model.exitHeightIn = auto.heightIn;
                            model.refit();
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
            boolean useModel = autoRpm && reachable;
            if (useModel) trim += step;
            else manualRpm = Math.max(0, Math.min(ShotModel.MAX_RPM, manualRpm + step));
            if (!shooting || step != 0) {
                double want = useModel ? Math.max(0, Math.min(ShotModel.MAX_RPM, modelRpm + trim)) : manualRpm;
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

            // ---------- Gate (stopper) + intake ----------
            boolean gateNow = shooting || gateOpen;
            // Left stick up/down slides whichever position (open or closed) it's in right now
            if (Math.abs(gamepad1.left_stick_y) > 0.15) {
                double move = -gamepad1.left_stick_y * 0.5 * Math.min(dt, 0.1);
                if (gateNow) gateOpenPos = Math.max(0, Math.min(1, gateOpenPos + move));
                else gateClosedPos = Math.max(0, Math.min(1, gateClosedPos + move));
                gateMoved = true;
            } else if (gateMoved) {
                gateMoved = false;
                save();
            }
            gate.setPosition(gateNow ? gateOpenPos : gateClosedPos);
            if (!gateNow) gateOpenFor.reset();
            boolean relieving = gateNow && gateOpenFor.milliseconds() < RELIEF_MS;
            if (pressed(gamepad1.right_trigger > 0.2, 9)) jammed = false;
            double push;
            if (gamepad1.left_trigger > 0.2) { push = -INTAKE_POWER; jammed = false; }
            else if (relieving) push = -RELIEF_POWER;
            else if (shooting) push = gateOpenFor.milliseconds() > GATE_FIRST_MS && wheelOn && Math.abs(errRpm) < FEED_OK_RPM ? FEED_INTAKE_POWER : 0;
            else push = intakeOn && !gateOpen ? INTAKE_POWER : 0;
            // Jam protection: pushing but not turning. (Only works if the intake's encoder cable is plugged in.)
            double intakeSpeed = Math.abs(intake.getVelocity());
            if (intakeSpeed > 300) intakeEncoderWorks = true;
            if (push <= 0 || intakeSpeed > 150) jamTimer.reset();
            if (intakeEncoderWorks && jamTimer.milliseconds() > JAM_MS) { jammed = true; intakeOn = false; }
            if (jammed && push > 0) push = 0;
            intake.setPower(push);

            // ---------- Save a shot that went in ----------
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
            telemetry.addData("LIMELIGHT", limelightStatus(limelight, llError));
            telemetry.addData("SHOOTER", wheelOn ? (atSpeed ? "ON, at speed" : "ON, spinning up") : "OFF (press A)");
            telemetry.addData("INTAKE / GATE", (gamepad1.left_trigger > 0.2 ? "BACKWARD" : shooting ? (push > 0 ? "FEEDING" : "waiting") : intakeOn ? "ON" : "OFF")
                    + " / " + (gateNow ? "OPEN" : "CLOSED")
                    + (jammed ? " | JAMMED, stopped: hold LT to back it out" : shooting && !wheelOn ? " | turn the shooter ON first (A)" : ""));
            telemetry.addData("GATE SERVO", String.format("told to go to %.2f (open %.2f, closed %.2f) | port %d | %s",
                    gateNow ? gateOpenPos : gateClosedPos, gateOpenPos, gateClosedPos, gate.getPortNumber(), gate.getConnectionInfo()));
            telemetry.addData("RPM MODE", !autoRpm ? "MANUAL" : useModel ? String.format("AUTO %+.0f", trim)
                    : d > 0 ? "manual (can't reach from here)" : "manual (no distance yet)");
            telemetry.addData("Distance", String.format("%.1f in | %.0f deg to the side%s", distSmooth, tracker.offAxisDeg,
                    tracker.offAxisDeg > 45 ? " (too far sideways)" : ""));
            telemetry.addData("RPM", String.format("%.0f, target %.0f, power %.2f", rpm, targetRpm, power));
            if (reachable) telemetry.addData("Should go in between", String.format("%.0f and %.0f RPM", model.lowest(distSmooth), model.highest(distSmooth)));
            telemetry.addData("CALIBRATION", model.shots.isEmpty() ? "none yet: RPM is a guess. RB saves a shot that went in"
                    : String.format("learned from %d shots, worst miss %.0f RPM, angle %.0f%s", model.shots.size(), model.worstMissRpm, model.angleDeg,
                    model.outsideTested(distSmooth) ? " | NOT TESTED AT THIS DISTANCE" : ""));
            telemetry.addData("SHOOTER ANGLE", String.format("%.1f deg, %.0f in high | %s", model.baseAngleDeg, model.exitHeightIn, angleNote));
            if (!saveNote.isEmpty()) telemetry.addData("Saved", saveNote);
            telemetry.addData("TURRET", String.format("%.1f deg | %s%s", turretDeg, manual ? "MANUAL" : !autoAim ? "auto-aim OFF" : tracker.status, tracker.locked ? " | LOCKED" : ""));
            telemetry.addData("POSITION", String.format("%s | camera fixed it by %.1f, %.1f in (%d fixes)", pose.source,
                    tracker.offX / 25.4, tracker.offY / 25.4, tracker.odoFixes));
            telemetry.addData("PIDF", String.format("kV %.6f kP %.5f kI %.5f kS %.3f %s%s", wheel.kV, wheel.kP, wheel.kI, wheel.kS,
                    wheel.tuned ? "AUTO" : "hand", ""));
            telemetry.addLine("A shooter | B stop | X/Y intake on/off | RT shoot | LT intake back | LB gate");
            telemetry.addLine("Left stick gate servo | Right stick turret | START auto-aim | dpad RPM | BACK auto RPM | RB save shot");
            telemetry.update();
        }
        outtake.setPower(0);
        intake.setPower(0);
        turret.setPower(0);
        gate.setPosition(gateClosedPos);
        if (limelight != null) limelight.stop();
    }
}
