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
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/*
 * ============== AUTO SHOOTER: turret aims with Limelight + odometry, RPM set from the LIMELIGHT distance ==============
 * Config names: outtake, intake, gate, turret, limelight, pinpoint. Turret CENTERED before INIT.
 * RPM + AIM = CellShot: the MEASURED BIOBUZZ CELL (20 x 14 in pentagon on a 30 deg arm), real POLLEN/NECTAR flight, solved
 * for the robot's exact spot (Limelight distance AND side angle to the cell's 4 tags). Works from any reachable angle:
 * close "rising" shots, far "falling" shots, and from the side (it also aims the turret a little inward when needed).
 *
 * INIT ............. D-pad left/right picks the HIVE cell to aim at (pick the one that is UP), X = POLLEN / NECTAR
 *
 *   A ............... shooter ON (RPM follows the distance automatically)
 *   X ............... intake ON / OFF
 *   RIGHT TRIGGER ... (hold) SHOOT FAST + ACCURATE (use this): opens the stopper, recovers at full power after each ball,
 *                     feeds the next ball the moment the wheel is back in the hit window. ~1.85 s for 4 balls, all in window (sim)
 *   LEFT TRIGGER .... (hold) RAPID FIRE: waits for speed once, then shoves every ball in at full intake power and drives
 *                     the shooter at FULL power whenever it drops below target. About 1.0 s for 4 balls instead of ~1.7 s,
 *                     but simulated accuracy is lower (roughly 40-85% in the window vs ~100%), worst far away
 *   START ........... turret auto-aim ON / OFF
 *   B ............... STOP EVERYTHING (shooter, intake, stopper, turret)
 *
 *   Calibration only: D-pad up/down = RPM +25 / -25,  Y = back to the model's RPM (trim 0)
 *     RIGHT BUMPER = "that went in" at this RPM. Press it on EVERY RPM that goes in at a spot: the model uses the
 *     MIDDLE of them. Calibrate at 3 spots: ~30 in straight in front, ~48 in at 30 deg, ~60 in at 50 deg to the side.
 *     With 2+ spots it also learns the real launch angle (+-3 deg).
 *     LEFT BUMPER = undo the last RIGHT BUMPER.
 * =====================================================================================================
 */
@TeleOp(name = "Auto Shooter", group = "Test")
public class TurretShooterTest extends LinearOpMode {
    // Feed only when the wheel is this close to target: 60% of the hit window at this spot, kept between these limits.
    static final double FEED_OK_RPM = 40, FEED_MIN_RPM = 15;
    static final double SPEED_FILTER = 0.3;        // smoothing of the measured RPM for the feed gate (hub reads in ~43 RPM steps)
    static final double EXIT_HEIGHT_IN = 15;       // ball leaves the shooter about 1 ft off the floor (12 in vs 13 in = +6 to +43 RPM)
    static final double MAX_MOVE_IN_S = 4;         // only feed when the robot drives slower than this: the ball flies 0.5-1 s, so
                                                   // 6 in/s of drift already misses at 144 in (sideways room ~ +-5.2 in)
    static final double MAX_SPIN_DEG_S = 30;       // ...and turns slower than this (the turret can follow about 120 deg/s at most)
    static final double RECOVER_RPM = 80;          // shooting and this far below target -> full shooter power to recover faster
    static final double FEED_POWER = 1.0;          // intake power while shooting: full power so the LAST ball gets pushed into the wheel
    static final double RISKY_RPM = 15;            // hit window smaller than +- this: tell the driver to move
    static final double RESOLVE_IN = 0.75, RESOLVE_DEG = 2;   // re-solve the shot when the spot moves this much

    static final double GATE_FIRST_MS = 600;       // the stopper gets this long to open before any ball is pushed
    static final double JAM_MS = 500;              // intake pushing but not turning for this long = jammed, so stop

    static final double RELIEF_MS = 250, RELIEF_POWER = 0.5;   // back the balls off the stopper so it's free to move

    static final double TRIM_STEP = 25;            // D-pad up/down RPM step (calibration)

    private final CellShot shot = new CellShot();
    private final ExecutorService solver = Executors.newSingleThreadExecutor();   // shot math runs here, never in the loop
    private volatile CellShot.Window win = null;   // the shot for the current spot (null = no clean shot from here)
    private volatile boolean winReady = false, fitBusy = false;
    private volatile int fitVersion = 0;
    private volatile String fitNote = "";
    private Future<?> solveJob = null;
    private double reqD = -1, reqSide = 999;
    private int reqFit = -1;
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
        shot.exitHeightIn = EXIT_HEIGHT_IN;
        wheel.kS = 0;
        wheel.kV = kV * NOMINAL_VOLTS / 12;        // the gains you tuned by hand, until auto-tune is run
        wheel.kP = FlywheelControl.SHOOT_KP;
        wheel.kI = FlywheelControl.SHOOT_KI;
        if (!file.exists()) return;
        try {
            for (String line : ReadWriteFile.readFile(file).split("\n")) {
                String[] p = line.trim().split(" ");
                // only "make3" (measured geometry, Dec 12); older make2 / make / shot lines are ignored
                if (p[0].equals("make3")) makes.add(new double[]{Double.parseDouble(p[1]), Double.parseDouble(p[2]), Double.parseDouble(p[3])});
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
        scheduleFit();
    }

    // ---------- Calibration: every RPM that went in, grouped by spot ----------
    static final double GROUP_IN = 3, GROUP_DEG = 10;   // makes this close together count as the same spot
    private final List<double[]> makes = new ArrayList<>();   // {inches, side deg, rpm} for every RIGHT BUMPER

    private boolean sameSpot(double[] m, double d, double side) {
        return Math.abs(m[0] - d) <= GROUP_IN && Math.abs(Math.abs(m[1]) - Math.abs(side)) <= GROUP_DEG;
    }

    /** One calibration point per spot: the MIDDLE of the RPMs that went in there. Fitted on the solver thread. */
    private void scheduleFit() {
        final List<double[]> spots = new ArrayList<>();
        boolean[] used = new boolean[makes.size()];
        for (int i = 0; i < makes.size(); i++) {
            if (used[i]) continue;
            double sumD = 0, sumS = 0, lo = 1e9, hi = -1e9;
            int n = 0;
            for (int j = i; j < makes.size(); j++) {
                if (used[j] || !sameSpot(makes.get(j), makes.get(i)[0], makes.get(i)[1])) continue;
                used[j] = true;
                sumD += makes.get(j)[0];
                sumS += Math.abs(makes.get(j)[1]);
                lo = Math.min(lo, makes.get(j)[2]);
                hi = Math.max(hi, makes.get(j)[2]);
                n++;
            }
            spots.add(new double[]{sumD / n, sumS / n, (lo + hi) / 2});
        }
        fitBusy = true;
        solver.submit(() -> {
            fitNote = shot.fit(spots);
            fitBusy = false;
            fitVersion++;
        });
    }

    /** {count, lowest, highest} RPM that went in at this spot. */
    private double[] makesNear(double d, double side) {
        double lo = 1e9, hi = -1e9;
        int n = 0;
        for (double[] m : makes) if (sameSpot(m, d, side)) { lo = Math.min(lo, m[2]); hi = Math.max(hi, m[2]); n++; }
        return new double[]{n, lo, hi};
    }

    // ---------- Limelight distance to the chosen cell's 4 tags ----------
    private double llLastTs = -1, llDistIn = 0, llDistMs = -1e9, llSideDeg = Double.NaN;
    private int llTags = 0, llSamples = 0;
    static final double LL_FRESH_MS = 200;          // a Limelight distance counts as "seeing it now" for this long

    /**
     * Turret pivot to the middle of the opening, straight from the Limelight's 3D pose of tags first..first+3.
     * Each camera frame is used once. The tags are averaged as POINTS (not distances), so it measures to their middle.
     */
    private void readLimelightDistance(Limelight3A ll, double pitchDeg, int first) {
        if (ll == null) return;
        LLResult r = ll.getLatestResult();
        if (r == null || r.getTimestamp() == llLastTs) return;
        llLastTs = r.getTimestamp();
        if (!r.isValid() || r.getStaleness() > VISION_MAX_STALE_MS) return;
        double pitch = Math.toRadians(pitchDeg), sumFwd = 0, sumLeft = 0;
        double[] fx = new double[8], fy = new double[8];
        int n = 0;
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int id = f.getFiducialId();
            if (id < first || id > first + 3) continue;
            Pose3D cp = f.getTargetPoseCameraSpace();
            if (cp == null) continue;
            Position p = cp.getPosition().toUnit(DistanceUnit.MM);   // camera space: x right, y down, z forward
            if (p.z <= 0) continue;                                  // no 3D pose (Full 3D off)
            double fwd = p.z * Math.cos(pitch) + p.y * Math.sin(pitch); // level distance: undo the camera's tilt
            double flat = Math.hypot(p.x, fwd);
            if (flat < VISION_MIN_DIST_MM || flat > VISION_MAX_DIST_MM) continue;
            if (n < fx.length) { fx[n] = fwd; fy[n] = -p.x; }
            sumFwd += fwd;
            sumLeft -= p.x;
            n++;
        }
        if (n == 0) return;
        llTags = n;
        // middle of the tags, from the turret pivot (inches; x = forward, y = left)
        double tx = (sumFwd / n + (CAMERA_ON_TURRET ? CAMERA_FWD_OF_PIVOT_MM : 0)) / 25.4, ty = sumLeft / n / 25.4;
        // Which way the cell faces: across the line the tags sit on (needs 3+ tags). nx,ny points from the cell toward us.
        double nx = -tx, ny = -ty, side = Double.NaN;
        int m = Math.min(n, fx.length);
        if (m >= 3) {
            double xx = 0, yy = 0, xy = 0, mx = sumFwd / n, my = sumLeft / n;
            for (int i = 0; i < m; i++) { xx += (fx[i] - mx) * (fx[i] - mx); yy += (fy[i] - my) * (fy[i] - my); xy += (fx[i] - mx) * (fy[i] - my); }
            if (xx + yy > 20000) {
                double line = 0.5 * Math.atan2(2 * xy, xx - yy);
                nx = -Math.sin(line); ny = Math.cos(line);
                if (nx * -tx + ny * -ty < 0) { nx = -nx; ny = -ny; }
                double rx = -tx, ry = -ty;   // cell -> robot
                side = Math.toDegrees(Math.atan2(nx * ry - ny * rx, nx * rx + ny * ry));   // signed, + = robot is to the cell's left
            }
        }
        double len = Math.hypot(nx, ny);
        nx /= len; ny /= len;
        // the mouth sits MOUTH_FWD_OF_TAGS_IN in front of the tags, straight out of the cell
        double mxIn = tx + nx * CellShot.MOUTH_FWD_OF_TAGS_IN, myIn = ty + ny * CellShot.MOUTH_FWD_OF_TAGS_IN;
        llDistIn = Math.hypot(mxIn, myIn) - ShotModel.EXIT_FWD_OF_PIVOT_IN;
        llSideDeg = side;
        llDistMs = System.nanoTime() / 1e6;
        llSamples++;
    }

    private void save() {
        StringBuilder s = new StringBuilder();
        if (wheel.tuned) s.append("pid ").append(wheel.kS).append(' ').append(wheel.kV).append(' ').append(wheel.kP).append(' ').append(wheel.kI).append('\n');
        if (angleNote.equals("found") || angleNote.equals("saved") || !makes.isEmpty()) s.append("angle ").append(cameraPitchDeg).append(' ').append(shot.exitHeightIn).append('\n');
        for (double[] x : makes) s.append("make3 ").append(x[0]).append(' ').append(x[1]).append(' ').append(x[2]).append('\n');   // every RPM that went in
        // keep every other saved line (aim trim, tag order, Match TeleOp's settings)
        try {
            if (file.exists()) for (String l : ReadWriteFile.readFile(file).split("\n")) {
                String k = l.trim().split(" ")[0];
                if (l.trim().isEmpty() || k.equals("pid") || k.equals("angle") || k.startsWith("make") || k.equals("shot")) continue;
                s.append(l.trim()).append('\n');
            }
        } catch (Exception ignored) { }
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
            if (pressed(gamepad1.x, 14)) { shot.setBall(!shot.nectar); scheduleFit(); }
            telemetry.addData("AIM AT", CELL_NAMES[cellIdx] + "   (D-pad left/right to change; pick the cell that is UP)");
            telemetry.addLine("THE TURRET WILL MOVE. Turret CENTERED? Robot STILL? Press START.");
            telemetry.addData("LIMELIGHT", limelightStatus(limelight, llError, tracker.firstTag));
            telemetry.addData("Pinpoint", pinpoint == null ? "NOT IN CONFIG" : pinpoint.getDeviceStatus().toString());
            telemetry.addData("Backup IMU", pose.hasImu() ? "found" : "none");
            telemetry.addData("BALL", (shot.nectar ? "NECTAR (3.6 in)" : "POLLEN (2.8 in)") + "   (X to change)");
            telemetry.addData("Saved shots", makes.size() + (fitNote.isEmpty() ? "" : " | " + fitNote));
            telemetry.addLine("A shooter | X intake | hold RT shoot | START auto-aim | B STOP ALL");
            telemetry.update();
        }

        boolean wheelOn = false, intakeOn = false, autoAim = true, wasReady = false;
        boolean jammed = false, intakeEncoderWorks = false;
        ElapsedTime gateOpenFor = new ElapsedTime(), jamTimer = new ElapsedTime();
        double distSmooth = 0, sideSmooth = Double.NaN, targetRpm = 0, trim = 0, rpmFilt = 0, holdRpm = 0;
        int seenFit = -1;
        boolean rapidGo = false, steadyAim = true;
        int usedSample = 0;
        ElapsedTime loopTimer = new ElapsedTime(), steady = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = Math.max(loopTimer.seconds(), 1e-3);
            loopTimer.reset();

            // ---------- Sensors + turret ----------
            boolean odoOk = false;
            double px = 0, py = 0, h = 0, rate = 0, driveSpeed = 0;
            if (pinpoint != null) {
                pinpoint.update();
                odoOk = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
                if (odoOk) {
                    px = pinpoint.getPosX(DistanceUnit.MM);
                    py = pinpoint.getPosY(DistanceUnit.MM);
                    h = pinpoint.getHeading(AngleUnit.RADIANS);
                    rate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                    driveSpeed = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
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
            boolean rapid = gamepad1.left_trigger > 0.2 && !stopAll;
            boolean shooting = (gamepad1.right_trigger > 0.2 || rapid) && !stopAll;
            double step = 0;
            if (pressed(gamepad1.dpad_up, 3)) step += TRIM_STEP;
            if (pressed(gamepad1.dpad_down, 4)) step -= TRIM_STEP;
            trim += step;
            if (pressed(gamepad1.y, 13) && trim != 0) { step = -trim; trim = 0; }   // back to the model's RPM

            double turretDeg = turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
            // aim a little inward from the side when the physics says so (only when we know WHICH side we're on)
            CellShot.Window aimW = winReady ? win : null;
            tracker.aimOffsetDeg = aimW != null && !Double.isNaN(llSideDeg) ? aimW.aimMid() : 0;
            tracker.update(limelight, pose.ok, pose.x, pose.y, pose.heading, pose.turnRateDeg, turretDeg, autoAim);
            turret.setPower(turretDir * tracker.cmd);

            // ---------- Launch angle, from the tags (frozen once real shots are saved) ----------
            tracker.auto = makes.isEmpty() ? auto : null;
            if (makes.isEmpty() && !wheelOn && angleTimer.seconds() > 1) {
                angleTimer.reset();
                if (auto.solve()) {
                    if (!auto.trusted()) angleNote = angleNote.equals("saved") || angleNote.equals("found") ? angleNote : String.format("NOT SURE (tags look like %.0f deg): is the %d-%d cell UP on a real hive?", auto.tagLookDeg, tracker.firstTag, tracker.firstTag + 3);
                    else {
                        boolean first = !angleNote.equals("found");
                        angleNote = "found";
                        if (first || Math.abs(auto.angleDeg - cameraPitchDeg) > 0.8) {
                            cameraPitchDeg = auto.angleDeg;      // camera tilt only: the launch angle is CellShot.launchDeg
                            tracker.pitchDeg = auto.angleDeg;
                            tracker.forgetTags();
                            distSmooth = 0;
                            save();
                        }
                    }
                }
            }

            // ---------- Limelight distance -> RPM (held steady while shooting) ----------
            readLimelightDistance(limelight, cameraPitchDeg, tracker.firstTag);
            boolean llFresh = System.nanoTime() / 1e6 - llDistMs < LL_FRESH_MS;
            double d = llFresh ? llDistIn : 0;                      // 0 = the Limelight doesn't see the cell's tags right now
            if (llSamples != usedSample) {                          // smooth once per NEW camera frame
                usedSample = llSamples;
                distSmooth = distSmooth == 0 || Math.abs(llDistIn - distSmooth) > 12 ? llDistIn : distSmooth + 0.15 * (llDistIn - distSmooth);
                // side angle: from the tags when 3+ are seen, else the tracker's (unsigned) estimate
                double sNow = !Double.isNaN(llSideDeg) ? llSideDeg : (tracker.offAxisDeg > 0 ? tracker.offAxisDeg * (Double.isNaN(sideSmooth) ? 1 : Math.signum(sideSmooth + 1e-9)) : Double.NaN);
                if (!Double.isNaN(sNow)) sideSmooth = Double.isNaN(sideSmooth) || Math.abs(sNow - sideSmooth) > 20 ? sNow : sideSmooth + 0.2 * (sNow - sideSmooth);
            }
            boolean sideSigned = !Double.isNaN(llSideDeg);
            double side = Double.isNaN(sideSmooth) ? 0 : sideSmooth;
            // Re-solve the shot (solver thread) when the spot moved, or after a new calibration. Never while a ball is going.
            boolean jobFree = solveJob == null || solveJob.isDone();
            if (distSmooth > 0 && jobFree && !fitBusy && (!shooting || !winReady)
                    && (Math.abs(distSmooth - reqD) > RESOLVE_IN || Math.abs(side - reqSide) > RESOLVE_DEG || reqFit != fitVersion)) {
                reqD = distSmooth; reqSide = side; reqFit = fitVersion;
                final double sd = reqD, ss = reqSide;
                solveJob = solver.submit(() -> { win = shot.solveRobust(sd, ss); winReady = true; });   // must still go in if angle/distance/side are a bit off
            }
            CellShot.Window w = winReady ? win : null;
            boolean noShot = winReady && w == null;                 // nothing goes in reliably from here (see CellShot.solveRobust)
            boolean reachable = w != null && shot.rpm(w) <= ShotModel.MAX_RPM;
            // after RB: keep the wheel at the same RPM once the new calibration is in, so the D-pad keeps stepping from there
            if (holdRpm > 0 && seenFit != fitVersion && reqFit == fitVersion && jobFree && reachable) {
                trim = holdRpm - shot.rpm(w);
                holdRpm = 0;
                seenFit = fitVersion;
            }
            if (!shooting || step != 0) {
                double base = reachable ? shot.rpm(w) : targetRpm > 0 && distSmooth > 0 ? targetRpm - trim : outtakeRpm;   // no solution yet -> keep / default
                double want = Math.max(0, Math.min(ShotModel.MAX_RPM, base + trim));
                if (step != 0 || Math.abs(want - targetRpm) > 8) targetRpm = want;
            }

            double volts = battery.getVoltage();
            double velocity = outtake.getVelocity();
            double rpm = velocity * 60 / (TICKS_PER_REV * GEAR_RATIO);
            double errRpm = targetRpm - rpm;
            rpmFilt = wheelOn ? rpmFilt + SPEED_FILTER * (rpm - rpmFilt) : rpm;
            // Feed gate: 60% of the hit window at this spot, between FEED_MIN_RPM and FEED_OK_RPM
            double halfWindow = reachable ? shot.halfWindowRpm(w) : Double.NaN;
            double feedOk = Double.isNaN(halfWindow) ? FEED_OK_RPM : Math.max(FEED_MIN_RPM, Math.min(FEED_OK_RPM, 0.6 * halfWindow));
            double power = 0;
            if (wheelOn) power = wheel.power(targetRpm * GEAR_RATIO * TICKS_PER_REV / 60, velocity, dt, volts, shooting, 0);
            else wheel.reset();
            if (!rapid) rapidGo = false;
            // Rapid fire: once balls are flowing, full shooter power whenever the wheel is below target (fastest recovery)
            if (wheelOn && rapidGo && rpm < targetRpm) power = 1.0;
            // Fast + accurate: after each ball, full power until the wheel is back within RECOVER_RPM, then the PID finishes.
            // Simulated: 4 balls ~1.85 s instead of ~2.1 s, every ball still inside the hit window.
            else if (wheelOn && shooting && targetRpm - rpm > RECOVER_RPM) power = 1.0;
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
            else if (shooting) {
                // Steady enough to aim: robot nearly stopped, and (with auto-aim) the turret on target
                boolean still = !odoOk || (driveSpeed < MAX_MOVE_IN_S && Math.abs(rate) < MAX_SPIN_DEG_S);
                double aimTol = w != null ? Math.max(0.5, Math.min(AIM_TOLERANCE_DEG, 0.6 * w.aimHalf())) : AIM_TOLERANCE_DEG;
                boolean aimed = !autoAim || (tracker.locked && Math.abs(tracker.aimErrDeg) < aimTol);
                boolean shotOk = !noShot || trim != 0;              // no clean shot from here: only feed while calibrating by hand
                steadyAim = still && aimed;
                boolean atTarget = gateOpenFor.milliseconds() > GATE_FIRST_MS && wheelOn && Math.abs(targetRpm - rpmFilt) < feedOk
                        && (rapidGo || (steadyAim && shotOk));
                if (rapid && atTarget) rapidGo = true;              // rapid: wait for speed ONCE, then never stop pushing
                push = (rapidGo || atTarget) && wheelOn ? FEED_POWER : 0;
            }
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
                    makes.add(new double[]{distSmooth, side, CellShot.makeRpmToSave(targetRpm)});
                    holdRpm = targetRpm;                             // keep the wheel at this RPM after the refit
                    scheduleFit();
                    double[] g = makesNear(distSmooth, side);
                    saveNote = g[0] > 1
                            ? String.format("%.0f in, %.0f deg: went in from %.0f to %.0f RPM -> uses %.0f", distSmooth, side, g[1], g[2], (g[1] + g[2]) / 2)
                            : String.format("%.0f in, %.0f deg: went in at %.0f. Now try higher AND lower (D-pad), RB on every one that goes in", distSmooth, side, targetRpm);
                    save();
                } else saveNote = "not saved: need the shooter ON and the Limelight seeing the tags right now";
            }
            if (pressed(gamepad1.left_bumper, 12) && !makes.isEmpty()) {
                double[] gone = makes.remove(makes.size() - 1);
                scheduleFit();
                save();
                saveNote = String.format("removed %.0f in, %.0f deg = %.0f RPM", gone[0], gone[1], gone[2]);
            }

            // ---------- Live numbers for FTC Dashboard / AdvantageScope graphs ----------
            TelemetryPacket live = new TelemetryPacket();
            live.put("shooter/rpm", rpm);
            live.put("shooter/targetRpm", targetRpm);
            live.put("shooter/rpmError", targetRpm - rpm);
            live.put("shooter/feedWindow", feedOk);
            live.put("shooter/power", power);
            live.put("feed/intakePower", push);
            live.put("vision/limelightDistIn", distSmooth);
            live.put("vision/tagsSeen", llFresh ? llTags : 0);
            live.put("vision/sideDeg", side);
            live.put("shot/halfWindowRpm", reachable ? shot.halfWindowRpm(w) : 0);
            live.put("shot/aimOffsetDeg", tracker.aimOffsetDeg);
            live.put("shot/aimHalfDeg", w != null ? w.aimHalf() : 0);
            live.put("turret/aimErrDeg", tracker.aimErrDeg);
            live.put("turret/deg", turretDeg);
            live.put("turret/locked", tracker.locked ? 1 : 0);
            live.put("robot/speedInPerS", driveSpeed);
            live.put("robot/turnDegPerS", rate);
            FtcDashboard.getInstance().sendTelemetryPacket(live);

            // ---------- Telemetry ----------
            telemetry.addData("SHOOTER", (wheelOn ? (atSpeed ? "ON, at speed" : "ON, spinning up") : "OFF (press A)")
                    + String.format(" | LOOP %.0f ms%s", dt * 1000, dt > 0.025 ? " (SLOW)" : ""));
            telemetry.addData("RPM", String.format("%.0f / target %.0f (%s%s) | feeds within +-%.0f", rpm, targetRpm,
                    reachable ? "from Limelight spot" : noShot ? "NO CLEAN SHOT here" : distSmooth > 0 ? "solving..." : "no distance yet: default",
                    trim != 0 ? String.format(", trim %+.0f (Y = 0)", trim) : "", feedOk));
            telemetry.addData("DISTANCE", distSmooth <= 0 ? "- (Limelight hasn't seen " + tracker.firstTag + "-" + (tracker.firstTag + 3) + ")"
                    : String.format("LIMELIGHT %.1f in, %s %s", distSmooth,
                        Double.isNaN(sideSmooth) ? "side ? (need 3 tags)" : String.format("%.0f deg to the side%s", side, sideSigned ? "" : " (side unsure)"),
                        llFresh ? "(" + llTags + " tag" + (llTags == 1 ? ")" : "s)")
                                : String.format("(HELD, tags lost %.1f s ago)", (System.nanoTime() / 1e6 - llDistMs) / 1000)));
            if (reachable) {
                double[] g = makesNear(distSmooth, side), hw = {shot.halfWindowRpm(w)};
                telemetry.addData("HIT WINDOW", String.format("+-%.0f RPM, aim +-%.1f deg%s%s%s", hw[0], w.aimHalf(),
                        Math.abs(w.aimMid()) > 0.5 ? String.format(" (aiming %+.1f deg inward)", w.aimMid()) : "",
                        hw[0] < RISKY_RPM || w.aimHalf() < 1 ? " | RISKY SPOT: move closer / more in front" : "",
                        g[0] > 0 ? String.format(" | went in here: %.0f-%.0f (%d)", g[1], g[2], (int) g[0]) : ""));
            } else if (noShot) telemetry.addData("HIT WINDOW", "NO SAFE SHOT FROM HERE (misses or too touchy): move. Easiest: 24-34 in straight in front, or 54-66 in from the side");
            telemetry.addData("TURRET", String.format("%.1f deg | %s%s", turretDeg, !autoAim ? "auto-aim OFF (START)" : tracker.status, tracker.locked ? " | LOCKED" : ""));
            telemetry.addData("INTAKE / STOPPER", (shooting ? (rapidGo ? "RAPID FIRE" : push > 0 ? "FEEDING" : !steadyAim ? "waiting: STOP DRIVING / aim" : "waiting for speed") : intakeOn ? "ON" : "OFF")
                    + " / " + (shooting ? "OPEN" : "CLOSED")
                    + (jammed ? " | JAMMED: press X to retry" : shooting && !wheelOn ? " | press A first" : ""));
            telemetry.addData("LIMELIGHT", limelightStatus(limelight, llError, tracker.firstTag));
            telemetry.addData("SHOT", String.format("%s | launch %.0f deg | camera tilt %.1f deg (%s)", shot.nectar ? "NECTAR" : "POLLEN", shot.launchDeg, cameraPitchDeg, angleNote));
            telemetry.addData("CALIBRATION", makes.isEmpty() ? "none yet: RPM is a guess (D-pad + RB on every RPM that goes in, at 3 spots)"
                    : fitBusy ? "fitting..." : String.format("%d makes at %d spots (want 3: close, mid, side) | %s", makes.size(), shot.fitGroups, fitNote));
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
        solver.shutdownNow();
    }
}
