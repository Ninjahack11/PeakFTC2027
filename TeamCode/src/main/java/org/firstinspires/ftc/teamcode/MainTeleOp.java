package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/*
 * ============================ SHARED TELEOP ============================
 * This file holds ALL the robot code. It is not run directly.
 * Run "TeleOp BLUE" (BlueTeleOp.java) or "TeleOp RED" (RedTeleOp.java).
 * The only difference: which HIVE tags are ours. BIOBUZZ: RED 30-37, BLUE 38-45
 * (4 tags per CELL, on the CELL's underside, facing the floor).
 *
 * DRIVER  (gamepad 1)
 *   Left stick ........ drive + strafe (FIELD-CENTRIC: up on the stick = away from you)
 *   Right stick X ..... turn
 *   BACK .............. reset field-centric "forward" (point the robot AWAY from you, then press)
 *   D-pad down ........ switch field-centric <-> robot-centric
 *   A ................. OUTTAKE (shooter) ON          B ...... OUTTAKE OFF (also cancels a burst)
 *   X ................. INTAKE ON (full power)        Y ...... INTAKE OFF (small hold power stays on)
 *   RIGHT TRIGGER ..... (hold) SHOOT: opens the stopper and feeds; let go to stop
 *
 * OPERATOR (gamepad 2) -- NO JOYSTICKS
 *   D-pad up / down ... shooter RPM +50 / -50     D-pad right / left ... RPM +10 / -10
 *   BACK .............. pick gain (kV -> kP -> kI -> kD)   R / L bumper ... gain up / down
 *   Right trigger ..... gate open / close          Y / A ... gate position +0.05 / -0.05
 *   X / B ............. turret left / right (hold, overrides auto)
 *   START ............. turret auto-aim on / off
 *   Left trigger ...... "the OTHER cell is up now" (manual fix if the auto hive-state is wrong)
 *
 * The robot must START every match with the TURRET CENTERED and stay still during INIT.
 * ======================================================================
 */
public abstract class MainTeleOp extends LinearOpMode {

    /** Each alliance file answers this. */
    protected abstract boolean isRedAlliance();

    /** true = new Limelight + odometry tracking (TagTurretTracker, tags 34-37 only). false = original tracking. */
    protected boolean useNewTracking() { return false; }

    // ---------- Which gamepad is which ----------
    static final boolean SWAP_CONTROLLERS = false;

    // ---------- Drivetrain (mecanum) ----------
    static final String FL_NAME = "FL", FR_NAME = "FR", BL_NAME = "BL", BR_NAME = "BR";
    static final boolean REVERSE_FL = true;
    static final boolean REVERSE_BL = true;
    static final boolean REVERSE_FR = false;
    static final boolean REVERSE_BR = false;

    // ---------- Field-centric driving (uses the Pinpoint heading) ----------
    static final boolean FIELD_CENTRIC_DEFAULT = true;
    static final double START_HEADING_DEG = 0;      // robot's heading at START vs "away from the driver" (CCW +). 0 = starts facing away
    static final double STRAFE_FIX = 1.1;           // mecanum strafes a bit slow; 1.0 = no correction

    // ---------- Shooter + intake hardware ----------
    static final String OUTTAKE_NAME = "outtake";
    static final String INTAKE_NAME = "intake";
    static final boolean REVERSE_OUTTAKE = true;
    static final boolean REVERSE_INTAKE = true;

    // ---------- Intake ----------
    static final double INTAKE_POWER = 1.0;          // manual ON = max power
    static final double INTAKE_IDLE_POWER = 0.15;    // "OFF" still pushes gently so the 4th ball can't slip out
    static final double INTAKE_TICKS_PER_REV = 537.7; // goBILDA 312 RPM motor

    // Backing up: intake RPM follows backward speed (on top of the idle hold)
    static final boolean BACKWARD_HOLD_ENABLED = true;
    static final double BACKWARD_RPM_PER_MM_S = 0.3;
    static final double BACKWARD_RPM_MIN = 40;
    static final double BACKWARD_RPM_MAX = 312;
    static final double BACKWARD_STICK_MM_S = 1000;
    static final double BACKWARD_STICK_MIN = 0.15;
    static final double BACKWARD_HOLD_MS = 300;
    static final double BACKWARD_SPEED_MIN = 100;    // mm/s

    // ---------- goBILDA Pinpoint ----------
    static final boolean USE_ODOMETRY = true;
    static final String PINPOINT_NAME = "pinpoint";
    static final boolean USE_4_BAR_PODS = true;
    static final double POD_X_OFFSET_MM = 0;         // X pod: mm LEFT of robot center
    static final double POD_Y_OFFSET_MM = 0;         // Y pod: mm FORWARD of robot center
    // The X pod direction is fixed at the source now (was ODO_INVERT_FORWARD = true). Pushing the robot
    // FORWARD must make "ODO X" go UP; pushing LEFT must make "ODO Y" go UP; turning LEFT must make heading go UP.
    static final boolean REVERSE_X_POD = true;
    static final boolean REVERSE_Y_POD = false;
    static final boolean ODO_SWAP_XY = false;
    static final boolean ODO_INVERT_FORWARD = false;
    static final boolean ODO_INVERT_LEFT = false;

    // ---------- Turret ----------
    static final boolean USE_TURRET = true;
    static final String TURRET_NAME = "turret";
    static final boolean REVERSE_TURRET = false;
    static final boolean TURRET_POSITIVE_IS_LEFT = true; // true if +power turns the turret LEFT (counter-clockwise from above)
    static final double TURRET_POWER = 0.3;           // manual X / B speed
    static final double TURRET_LIMIT_DEG = 90;        // max each side of center
    static final double TURRET_LIMIT_MARGIN_DEG = 3;
    // !!! MUST BE REAL: motor revs per ONE turret rev. Wrong value = wrong limits = turret hits its stop.
    static final double TURRET_MOTOR_TICKS_PER_REV = 537.7;   // 312 RPM motor
    static final double TURRET_MOTOR_RPM = 312;
    // 24-tooth on the motor, 120-tooth on the turret = 5:1. (If the motor gear is really 20 teeth, use 6.0.)
    static final double TURRET_GEAR_RATIO = 120.0 / 24.0;
    static final double TURRET_TICKS_PER_DEG = TURRET_MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO / 360.0;
    static final double TURRET_MAX_DEG_PER_SEC = TURRET_MOTOR_RPM * 360.0 / 60.0 / TURRET_GEAR_RATIO;
    // Tracking controller (one controller for camera AND odometry aim)
    static final double TURRET_KP = 0.02;             // power per degree of aim error
    static final double TURRET_MAX_POWER = 0.6;
    static final double TURRET_DEADBAND_DEG = 1.0;
    static final double TURRET_FF_GAIN = 1.0;         // counter-rotates while the robot spins (0 = off)
    static final double AIM_TOLERANCE_DEG = 2.0;      // telemetry/rumble "LOCKED" window

    // Where the turret pivot is on the robot, and the camera (mm)
    static final double TURRET_X_MM = 38.1;           // pivot FORWARD of robot center (measured: 1.5 in)
    static final double TURRET_Y_MM = 0;              // pivot LEFT of robot center
    static final boolean CAMERA_ON_TURRET = true;     // true = Limelight turns with the turret
    static final double CAMERA_FWD_OF_PIVOT_MM = 127; // (on turret) camera in front of the pivot: ~5 in (robot photos, Dec 12)
    static final double CAMERA_X_MM = 0, CAMERA_Y_MM = 0; // (NOT on turret) camera position on the robot
    static final double CAMERA_YAW_OFFSET_DEG = 0;    // camera aimed this many deg LEFT of the shooter (0 = lined up)

    // ---------- Limelight ----------
    static final boolean USE_LIMELIGHT = true;
    static final String LIMELIGHT_NAME = "limelight";
    static final int LIMELIGHT_PIPELINE = 0;          // an AprilTag pipeline
    // BIOBUZZ HIVE tags (Competition Manual 9.9). 4 tags per CELL, 2 CELLS per HIVE.
    // The Limelight pipeline MUST be set to tag family 36h11, tag size 82.55 mm (3.25 in), Full 3D ON.
    static final int[] RED_AUDIENCE_TAGS = {34, 35, 36, 37};
    static final int[] RED_FAR_TAGS      = {30, 31, 32, 33};
    static final int[] BLUE_AUDIENCE_TAGS = {38, 39, 40, 41};
    static final int[] BLUE_FAR_TAGS      = {42, 43, 44, 45};
    static final int CELL_AUDIENCE = 0, CELL_FAR = 1;
    // Match start (Field Setup Guide): BLUE's FAR-side cell is up, RED's AUDIENCE-side cell is up.
    static final int BLUE_START_RAISED = CELL_FAR, RED_START_RAISED = CELL_AUDIENCE;

    // Camera mount, needed to measure tag HEIGHT (raised vs lowered cell) and true flat distance.
    static final double CAMERA_HEIGHT_MM = 0;         // !!! SET: lens height above the tiles (0 = auto hive-state OFF)
    static final double CAMERA_PITCH_DEG = 0;         // !!! SET: how far the camera tilts UP from level
    // From the manual drawings (estimates): raised cluster ~49.1 in, lowered ~33.6 in above the tiles.
    static final double RAISED_THRESHOLD_MM = 41.3 * 25.4;
    static final int HIVE_STATE_FRAMES = 5;           // frames in a row before believing the hive tipped
    static final double VISION_MAX_STALE_MS = 100;    // ignore old frames
    static final double VISION_MIN_DIST_MM = 300, VISION_MAX_DIST_MM = 5000;
    static final double VISION_BLEND = 0.3;           // how hard each sighting corrects odometry (1 = trust fully)
    static final double VISION_MAX_TURN_DEG_S = 90;   // don't correct while the robot spins fast (camera lag)
    static final double VISION_MAX_TURRET_POWER = 0.3; // don't correct while the turret slews fast

    // Optional starting guess of the BLUE goal, from the start spot (mm, +X = robot's front at start, +Y = left).
    // Leave 0/0: the first time the camera sees the tag it fills this in. Red mirrors the Y automatically.
    static final double GOAL_X_GUESS_MM = 0;
    static final double GOAL_Y_GUESS_MM = 0;

    // ---------- Gate servo ----------
    static final String GATE_NAME = "gate";
    static final double GATE_STEP = 0.05;
    static double GATE_BLOCK_POS = 0.16;    // stopper CLOSED (team checked on the robot, Dec 13)
    static double GATE_OPEN_POS = 0.0;      // stopper OPEN (team checked on the robot, Dec 13)

    // ---------- Fire-all sequence ----------
    static final int BALLS_PER_BURST = 4;
    static final double FIRE_SPINUP_TPS = 60;         // only waits if the wheel is MORE than this far below target (~130 RPM)
    static final double FIRE_SPINUP_TIMEOUT_MS = 1500;
    static final double GATE_OPEN_LEAD_MS = 80;       // let the gate move before the intake pushes
    static final double FEED_TIME_MS = 1400;          // how long the intake pushes balls through
    static final double FEED_INTAKE_POWER = 0.8;      // feed push (lower = more consistent, slower)
    static final double FIRE_BOOST_POWER = 0.20;      // extra wheel power while balls go through (replaces lost energy)
    static final double FIRE_END_AFTER_LAST_MS = 150; // stop early this long after the 4th ball is detected
    static final double FEED_OK_RPM = 40;             // only push a ball when the wheel is this close (55 deg: hit window ~+-40-60 RPM)

    // ---------- Outtake speed ----------
    static final double TICKS_PER_REV = 28.0;
    static final double GEAR_RATIO = 1.0;
    static double outtakeRpm = 1800.0;
    static final double STEP_BIG = 50.0, STEP_SMALL = 10.0, MAX_RPM = 5800.0;

    // ---------- Outtake PIDF (ballpark; tune live) ----------
    // kV was measured: power needed per tick/s.  1800 RPM = 840 tick/s -> F = 0.60 power, leaving 0.40 to recover.
    // kP: put that 0.40 to work by ~150 tick/s (~320 RPM) of drop -> 0.40/150 = 0.0027 -> 0.0025.
    static double kS_PWR = 0;                         // set by Shooter Tune (friction), 0 = hand-tuned gains
    static double kV = 2.007992 / 2800.0;
    static double kP = 0.0025;
    static double kI = 0.0004;                        // frozen during a burst so it can't wind up
    static double kD = 0.0;
    static final double[] GAIN_STEPS = {0.00002, 0.0001, 0.0002, 0.00001};
    static final String[] GAIN_NAMES = {"kV (F)", "kP", "kI", "kD"};

    static final double I_MAX_POWER = 0.15;
    static final double BOOST_TPS = 50;
    static final double OVERSPEED_TPS = 50;
    static final double NOMINAL_VOLTS = 11.5, MIN_VOLTS = 9.0;
    static final double TOLERANCE_TPS = 20;
    static final double SETTLE_MS = 60;
    static final double SHOT_DIP_TPS = 60;

    // ---------- Buttons ----------
    private static final int B_UP = 0, B_DOWN = 1, B_LEFT = 2, B_RIGHT = 3, B_BACK = 4, B_RB = 5, B_LB = 6,
            B_Y = 7, B_A = 8, B_RT = 9, B_START = 10, D_RB = 11, D_LB = 12, D_BACK = 13, D_DOWN = 14, B_LT = 15;
    private final boolean[] prev = new boolean[16];

    private boolean edge(boolean now, int idx) {
        boolean pressed = now && !prev[idx];
        prev[idx] = now;
        return pressed;
    }

    static double getGain(int i) {
        switch (i) { case 0: return kV; case 1: return kP; case 2: return kI; default: return kD; }
    }

    static void changeGain(int i, double d) {
        switch (i) {
            case 0: kV = Math.max(0, kV + d); break;
            case 1: kP = Math.max(0, kP + d); break;
            case 2: kI = Math.max(0, kI + d); break;
            default: kD = Math.max(0, kD + d); break;
        }
    }

    /** Which of OUR cells a tag belongs to, or -1 if it is not ours. */
    static int cellOf(int id, boolean red) {
        int[] aud = red ? RED_AUDIENCE_TAGS : BLUE_AUDIENCE_TAGS;
        int[] far = red ? RED_FAR_TAGS : BLUE_FAR_TAGS;
        for (int t : aud) if (t == id) return CELL_AUDIENCE;
        for (int t : far) if (t == id) return CELL_FAR;
        return -1;
    }

    static double wrapDeg(double a) { return ((a + 180) % 360 + 360) % 360 - 180; }

    static double clamp(double v, double lim) { return Math.max(-lim, Math.min(lim, v)); }

    private static double forwardSpeedMmPerSec(GoBildaPinpointDriver p) {
        double h = p.getHeading(AngleUnit.RADIANS);
        double vx = p.getVelX(DistanceUnit.MM), vy = p.getVelY(DistanceUnit.MM);
        double f = (ODO_SWAP_XY ? vy : vx) * (ODO_INVERT_FORWARD ? -1 : 1);
        double l = (ODO_SWAP_XY ? vx : vy) * (ODO_INVERT_LEFT ? -1 : 1);
        return f * Math.cos(h) + l * Math.sin(h);
    }

    private void showControls() {
        telemetry.addLine("DRIVER: sticks drive (field-centric) | BACK reset fwd | dpad-down FC on/off");
        telemetry.addLine("A shooter ON | B OFF | X intake ON | Y OFF | hold RT SHOOT");
        telemetry.addLine("OPERATOR: dpad RPM | BACK pick gain | bumpers gain | RT gate | Y/A gate pos");
        telemetry.addLine("X/B turret manual | START auto-aim on/off");
    }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        final boolean red = isRedAlliance();
        final double turretDir = TURRET_POSITIVE_IS_LEFT ? 1 : -1;

        Gamepad driver = SWAP_CONTROLLERS ? gamepad2 : gamepad1;
        Gamepad operator = SWAP_CONTROLLERS ? gamepad1 : gamepad2;

        // ----- Drivetrain -----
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

        // ----- Outtake -----
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (REVERSE_OUTTAKE) outtake.setDirection(DcMotorSimple.Direction.REVERSE);

        // ----- Intake -----
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (REVERSE_INTAKE) intake.setDirection(DcMotorSimple.Direction.REVERSE);

        // ----- Gate -----
        Servo gate = hardwareMap.get(Servo.class, GATE_NAME);
        gate.setPosition(GATE_BLOCK_POS);

        // ----- Turret: its position at INIT = center (0 deg) -----
        DcMotor turret = null;
        if (USE_TURRET) {
            turret = hardwareMap.get(DcMotor.class, TURRET_NAME);
            if (REVERSE_TURRET) turret.setDirection(DcMotorSimple.Direction.REVERSE);
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // ----- Limelight (optional) -----
        Limelight3A limelight = null;
        String llNote = "OFF";
        if (USE_LIMELIGHT) {
            try {
                limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
                limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
                limelight.start();
                llNote = "found";
            } catch (Exception e) {
                limelight = null;
                llNote = "NOT FOUND (odometry aim only)";
            }
        }

        final TagTurretTracker tracker = useNewTracking() ? new TagTurretTracker() : null;
        final RobotPose pose = tracker != null ? new RobotPose(hardwareMap) : null;   // Pinpoint, or the hub IMU if it fails

        // ----- Pinpoint (optional) -----
        GoBildaPinpointDriver pinpoint = null;
        String odoNote = "OFF";
        if (USE_ODOMETRY) {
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
                odoNote = "found";
            } catch (Exception e) {
                pinpoint = null;
                odoNote = "NOT FOUND (robot-centric drive, no odometry aim)";
            }
        }

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        // ----- Shooter gains: use the ones Shooter Tune measured, if it has been run -----
        String pidNote = "hand-tuned (run Shooter Tune)";
        double[] g = FlywheelControl.loadSavedGains();
        if (g != null) {
            double k = 12.0 / NOMINAL_VOLTS;    // Shooter Tune gains are power at 12 V; this file scales from NOMINAL_VOLTS
            kS_PWR = g[0] * k; kV = g[1] * k; kP = g[2] * k; kI = g[3] * k;
            pidNote = "from Shooter Tune";
        }

        // ----- State -----
        ElapsedTime settleTimer = new ElapsedTime(), recoveryTimer = new ElapsedTime(), loopTimer = new ElapsedTime();
        ElapsedTime backwardTimer = new ElapsedTime(), fireTimer = new ElapsedTime(), lastBallTimer = new ElapsedTime();
        boolean outtakeOn = false, intakeOn = false, gateClosed = true, wasReady = false;
        boolean backwardActive = false, intakeVelocityMode = false, inDip = false;
        boolean fieldCentric = FIELD_CENTRIC_DEFAULT, autoAim = true, wasLocked = false;
        int selected = 1, shots = 0, shotsAtFire = 0;
        double integral = 0, prevVelocity = 0, accelEma = 0, lastTargetTps = -1, peakRpm = 0;
        double minRpmThisShot = 0, lastDipRpm = 0, lastRecoveryMs = 0;
        double headingOffset = Math.toRadians(START_HEADING_DEG);
        double lastTurretCmd = 0;
        // Position of each of OUR two cells in odometry coordinates, corrected by every clean sighting.
        double[] cellX = new double[2], cellY = new double[2];
        boolean[] cellKnown = new boolean[2];
        int raisedCell = red ? RED_START_RAISED : BLUE_START_RAISED;
        if (GOAL_X_GUESS_MM != 0 || GOAL_Y_GUESS_MM != 0) {
            cellX[raisedCell] = GOAL_X_GUESS_MM;
            cellY[raisedCell] = red ? -GOAL_Y_GUESS_MM : GOAL_Y_GUESS_MM;
            cellKnown[raisedCell] = true;
        }
        int tipVotes = 0;
        int visionFixes = 0;
        double lastTagDistMm = 0;
        final boolean heightDetect = CAMERA_HEIGHT_MM > 0;
        final double pitch = Math.toRadians(CAMERA_PITCH_DEG);

        final int FIRE_IDLE = 0, FIRE_SPINUP = 1, FIRE_OPEN = 2, FIRE_FEED = 3;
        int fireState = FIRE_IDLE;
        String[] FIRE_NAMES = {"idle", "SPINNING UP", "OPENING GATE", "FEEDING"};

        // ----- INIT: live pre-match check -----
        while (opModeInInit()) {
            if (pinpoint != null) pinpoint.update();
            telemetry.addLine(red ? "=== RED ALLIANCE (HIVE tags 30-37) ===" : "=== BLUE ALLIANCE (HIVE tags 38-45) ===");
            telemetry.addLine("Turret CENTERED? Robot STILL? Then press START.");
            telemetry.addData("Pinpoint", odoNote + (pinpoint != null ? " / " + pinpoint.getDeviceStatus() : ""));
            telemetry.addData("Limelight", llNote);
            if (limelight != null) {
                LLResult r = limelight.getLatestResult();
                StringBuilder ids = new StringBuilder();
                if (r != null && r.isValid()) {
                    for (LLResultTypes.FiducialResult f : r.getFiducialResults())
                        if (cellOf(f.getFiducialId(), red) >= 0) ids.append(f.getFiducialId()).append(' ');
                }
                telemetry.addData("Our HIVE tags visible now", ids.length() > 0 ? ids.toString() : "none");
            }
            if (turret != null) telemetry.addData("Turret deg", String.format("%.1f", turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG));
            telemetry.addData("Battery", String.format("%.2f V", battery.getVoltage()));
            if (!heightDetect) telemetry.addLine("NOTE: CAMERA_HEIGHT_MM not set -> hive tip detection is manual (operator LT)");
            telemetry.update();
        }

        while (opModeIsActive()) {
            // =================== SENSORS ===================
            boolean odoOk = false;
            double px = 0, py = 0, heading = 0, turnRateDeg = 0, forwardSpeed = 0;
            if (pinpoint != null) {
                pinpoint.update();
                odoOk = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
                if (odoOk) {
                    px = pinpoint.getPosX(DistanceUnit.MM);
                    py = pinpoint.getPosY(DistanceUnit.MM);
                    heading = pinpoint.getHeading(AngleUnit.RADIANS);
                    turnRateDeg = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                    forwardSpeed = forwardSpeedMmPerSec(pinpoint);
                }
            }

            double dt = Math.max(loopTimer.seconds(), 1e-3);
            loopTimer.reset();
            double velocity = outtake.getVelocity();
            double accel = (velocity - prevVelocity) / dt;
            accelEma = 0.8 * accelEma + 0.2 * accel;
            prevVelocity = velocity;
            double rpm = velocity * 60.0 / (TICKS_PER_REV * GEAR_RATIO);
            peakRpm = Math.max(peakRpm, rpm);

            // =================== DRIVER: DRIVE ===================
            if (edge(driver.back, D_BACK) && odoOk) headingOffset = -heading;   // "now facing away from me"
            if (edge(driver.dpad_down, D_DOWN)) fieldCentric = !fieldCentric;
            double y = -driver.left_stick_y, x = driver.left_stick_x, rx = driver.right_stick_x;
            double dy = y, dx = x;
            boolean fcActive = fieldCentric && odoOk;
            if (fcActive) {
                double h = heading + headingOffset;
                dx = x * Math.cos(-h) - y * Math.sin(-h);
                dy = x * Math.sin(-h) + y * Math.cos(-h);
            }
            dx *= STRAFE_FIX;
            double denom = Math.max(Math.abs(dy) + Math.abs(dx) + Math.abs(rx), 1.0);
            fl.setPower((dy + dx + rx) / denom);
            bl.setPower((dy - dx + rx) / denom);
            fr.setPower((dy - dx - rx) / denom);
            br.setPower((dy + dx - rx) / denom);

            // =================== DRIVER: SHOOTER / INTAKE ===================
            if (driver.a && !outtakeOn) peakRpm = 0;
            if (driver.a) outtakeOn = true;
            if (driver.b) { outtakeOn = false; fireState = FIRE_IDLE; }
            if (driver.x) intakeOn = true;
            if (driver.y) intakeOn = false;

            // =================== OPERATOR ===================
            if (edge(operator.dpad_up, B_UP)) outtakeRpm += STEP_BIG;
            if (edge(operator.dpad_down, B_DOWN)) outtakeRpm -= STEP_BIG;
            if (edge(operator.dpad_right, B_RIGHT)) outtakeRpm += STEP_SMALL;
            if (edge(operator.dpad_left, B_LEFT)) outtakeRpm -= STEP_SMALL;
            outtakeRpm = Math.max(0, Math.min(MAX_RPM, outtakeRpm));
            double targetTps = outtakeRpm * GEAR_RATIO * TICKS_PER_REV / 60.0;
            double error = targetTps - velocity;

            if (edge(operator.back, B_BACK)) selected = (selected + 1) % GAIN_NAMES.length;
            if (edge(operator.right_bumper, B_RB)) changeGain(selected, GAIN_STEPS[selected]);
            if (edge(operator.left_bumper, B_LB)) changeGain(selected, -GAIN_STEPS[selected]);

            if (edge(operator.right_trigger > 0.5, B_RT)) gateClosed = !gateClosed;
            if (edge(operator.y, B_Y)) {
                if (gateClosed) GATE_BLOCK_POS = Math.min(1.0, Math.round((GATE_BLOCK_POS + GATE_STEP) * 100) / 100.0);
                else GATE_OPEN_POS = Math.min(1.0, Math.round((GATE_OPEN_POS + GATE_STEP) * 100) / 100.0);
            }
            if (edge(operator.a, B_A)) {
                if (gateClosed) GATE_BLOCK_POS = Math.max(0.0, Math.round((GATE_BLOCK_POS - GATE_STEP) * 100) / 100.0);
                else GATE_OPEN_POS = Math.max(0.0, Math.round((GATE_OPEN_POS - GATE_STEP) * 100) / 100.0);
            }

            // =================== SHOOT: HOLD DRIVER RIGHT TRIGGER ===================
            boolean rtHeld = driver.right_trigger > 0.2;
            if (rtHeld && fireState == FIRE_IDLE) {
                if (!outtakeOn) peakRpm = 0;
                outtakeOn = true;
                shotsAtFire = shots;
                fireTimer.reset();
                // Already near speed? Fire immediately. Only a cold wheel waits (max FIRE_SPINUP_TIMEOUT_MS).
                fireState = (error > FIRE_SPINUP_TPS) ? FIRE_SPINUP : FIRE_OPEN;
            }
            if (!rtHeld && fireState != FIRE_IDLE) {   // let go = stop feeding and close the stopper
                fireState = FIRE_IDLE;
                gateClosed = true;
            }
            if (fireState == FIRE_SPINUP && (error <= FIRE_SPINUP_TPS || fireTimer.milliseconds() > FIRE_SPINUP_TIMEOUT_MS)) {
                fireState = FIRE_OPEN;
                fireTimer.reset();
            }
            if (fireState == FIRE_OPEN && fireTimer.milliseconds() > GATE_OPEN_LEAD_MS) {
                fireState = FIRE_FEED;   // keeps feeding for as long as RT is held
                fireTimer.reset();
            }
            boolean firing = fireState == FIRE_OPEN || fireState == FIRE_FEED;
            gate.setPosition(firing ? GATE_OPEN_POS : (gateClosed ? GATE_BLOCK_POS : GATE_OPEN_POS));

            // =================== LIMELIGHT: all 8 of our tags -> cells, hive state, odometry fix ===================
            if (edge(operator.left_trigger > 0.5, B_LT)) { raisedCell = 1 - raisedCell; tipVotes = 0; }
            double turretLeftDeg = turret != null ? turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG : 0;
            // Per cell: averages over every visible tag of that cell (more tags = less noise)
            int[] nTags = new int[2], n3d = new int[2];
            double[] sumBear = new double[2], sumDist = new double[2], sumHeight = new double[2];
            if (limelight != null && tracker == null) {
                LLResult r = limelight.getLatestResult();
                if (r != null && r.isValid() && r.getStaleness() < VISION_MAX_STALE_MS) {
                    for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                        int c = cellOf(f.getFiducialId(), red);
                        if (c < 0) continue;
                        Pose3D camPose = f.getTargetPoseCameraSpace();
                        if (camPose != null) {
                            // Limelight camera space: x right, y down, z forward (mm after toUnit)
                            Position p = camPose.getPosition().toUnit(DistanceUnit.MM);
                            double fwdFlat = p.z * Math.cos(pitch) + p.y * Math.sin(pitch);
                            double up = p.z * Math.sin(pitch) - p.y * Math.cos(pitch);
                            double dist = Math.hypot(p.x, fwdFlat);
                            if (dist > VISION_MIN_DIST_MM && dist < VISION_MAX_DIST_MM) {
                                sumBear[c] += Math.toDegrees(Math.atan2(-p.x, fwdFlat));   // + = LEFT
                                sumDist[c] += dist;
                                sumHeight[c] += CAMERA_HEIGHT_MM + up;
                                n3d[c]++;
                                nTags[c]++;
                                continue;
                            }
                        }
                        // No usable 3D pose: angle only (aims, but cannot correct odometry)
                        sumBear[c] += -f.getTargetXDegrees();
                        nTags[c]++;
                    }
                }
            }
            boolean[] cellSeen = new boolean[2];
            double[] cellBear = new double[2], cellDist = new double[2];
            for (int c = 0; c < 2; c++) {
                cellSeen[c] = nTags[c] > 0;
                if (cellSeen[c]) cellBear[c] = sumBear[c] / nTags[c];
                if (n3d[c] > 0) cellDist[c] = sumDist[c] / n3d[c];
            }

            // Hive state from tag height: a raised cell's tags sit high, a lowered cell's sit low.
            if (heightDetect) {
                int vote = -1;
                for (int c = 0; c < 2; c++) {
                    if (n3d[c] == 0) continue;
                    boolean high = sumHeight[c] / n3d[c] > RAISED_THRESHOLD_MM;
                    vote = high ? c : 1 - c;
                    break;
                }
                if (vote >= 0 && vote != raisedCell) {
                    if (++tipVotes >= HIVE_STATE_FRAMES) { raisedCell = vote; tipVotes = 0; }
                } else if (vote == raisedCell) tipVotes = 0;
            }

            // Odometry fix: every clean sighting re-measures where that cell is in odometry coordinates.
            boolean steady = Math.abs(turnRateDeg) < VISION_MAX_TURN_DEG_S && Math.abs(lastTurretCmd) < VISION_MAX_TURRET_POWER;
            for (int c = 0; c < 2; c++) {
                if (n3d[c] == 0 || !odoOk || !steady) continue;
                double camX, camY, camHead;
                if (CAMERA_ON_TURRET) {
                    double pivX = px + TURRET_X_MM * Math.cos(heading) - TURRET_Y_MM * Math.sin(heading);
                    double pivY = py + TURRET_X_MM * Math.sin(heading) + TURRET_Y_MM * Math.cos(heading);
                    double tHead = heading + Math.toRadians(turretLeftDeg);
                    camX = pivX + CAMERA_FWD_OF_PIVOT_MM * Math.cos(tHead);
                    camY = pivY + CAMERA_FWD_OF_PIVOT_MM * Math.sin(tHead);
                    camHead = tHead + Math.toRadians(CAMERA_YAW_OFFSET_DEG);
                } else {
                    camX = px + CAMERA_X_MM * Math.cos(heading) - CAMERA_Y_MM * Math.sin(heading);
                    camY = py + CAMERA_X_MM * Math.sin(heading) + CAMERA_Y_MM * Math.cos(heading);
                    camHead = heading + Math.toRadians(CAMERA_YAW_OFFSET_DEG);
                }
                double ray = camHead + Math.toRadians(cellBear[c]);
                double mx = camX + cellDist[c] * Math.cos(ray), my = camY + cellDist[c] * Math.sin(ray);
                if (!cellKnown[c]) { cellX[c] = mx; cellY[c] = my; cellKnown[c] = true; }
                else { cellX[c] += VISION_BLEND * (mx - cellX[c]); cellY[c] += VISION_BLEND * (my - cellY[c]); }
                visionFixes++;
                lastTagDistMm = cellDist[c];
            }

            // =================== TURRET ===================
            String aimStatus = "-";
            boolean locked = false;
            if (turret != null) {
                if (edge(operator.start, B_START)) {
                    if (tracker != null && tracker.fault != null) { tracker.clearFault(); autoAim = true; }
                    else autoAim = !autoAim;
                }
                if (tracker != null) {
                    pose.update(odoOk, px, py, heading, turnRateDeg);
                    tracker.poseSource = pose.source;
                    tracker.update(limelight, pose.ok, pose.x, pose.y, pose.heading, pose.turnRateDeg, turretLeftDeg,
                            autoAim && !operator.x && !operator.b);
                }
                double cmd = 0;   // + = turn LEFT
                if (operator.x || operator.b) {
                    if (operator.x) cmd += TURRET_POWER;
                    if (operator.b) cmd -= TURRET_POWER;
                    aimStatus = "MANUAL";
                } else if (autoAim && tracker != null) {
                    cmd = tracker.cmd;
                    locked = tracker.locked;
                    aimStatus = tracker.status;
                } else if (autoAim) {
                    double target = Double.NaN;
                    int aimCell = raisedCell;
                    if (cellSeen[aimCell] && CAMERA_ON_TURRET) {
                        target = turretLeftDeg + CAMERA_YAW_OFFSET_DEG + cellBear[aimCell];
                        aimStatus = "CAMERA (" + nTags[aimCell] + " tags)";
                    } else {
                        if (!cellKnown[aimCell] && cellKnown[1 - aimCell]) aimCell = 1 - aimCell;   // fallback: the other cell
                        if (cellKnown[aimCell] && odoOk) {
                            double pivX = px + TURRET_X_MM * Math.cos(heading) - TURRET_Y_MM * Math.sin(heading);
                            double pivY = py + TURRET_X_MM * Math.sin(heading) + TURRET_Y_MM * Math.cos(heading);
                            target = wrapDeg(Math.toDegrees(Math.atan2(cellY[aimCell] - pivY, cellX[aimCell] - pivX) - heading));
                            aimStatus = aimCell == raisedCell ? "ODOMETRY" : "ODOMETRY (approx: up-cell not seen yet)";
                        } else {
                            aimStatus = "no tags yet, holding (point camera at the HIVE once)";
                        }
                    }
                    if (!Double.isNaN(target)) {
                        double maxDeg = TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG;
                        if (Math.abs(target) > maxDeg) aimStatus += " | OUT OF RANGE: turn robot";
                        target = clamp(target, maxDeg);
                        double err = target - turretLeftDeg;
                        locked = Math.abs(err) < AIM_TOLERANCE_DEG;
                        if (Math.abs(err) > TURRET_DEADBAND_DEG) cmd = TURRET_KP * err;
                        // Robot turning left -> turret must turn right by the same rate to stay on target
                        if (odoOk) cmd += -TURRET_FF_GAIN * turnRateDeg / TURRET_MAX_DEG_PER_SEC;
                        cmd = clamp(cmd, TURRET_MAX_POWER);
                    }
                } else {
                    aimStatus = "AUTO OFF (operator START)";
                }
                double stopAt = TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG;
                if (turretLeftDeg >= stopAt && cmd > 0) cmd = 0;
                if (turretLeftDeg <= -stopAt && cmd < 0) cmd = 0;
                lastTurretCmd = cmd;
                turret.setPower(turretDir * cmd);
            }
            if (locked && !wasLocked) gamepad2.rumble(80);
            wasLocked = locked;

            // =================== INTAKE ===================
            boolean movingBackward = odoOk ? forwardSpeed < -BACKWARD_SPEED_MIN : y < -BACKWARD_STICK_MIN;
            if (movingBackward) { backwardActive = true; backwardTimer.reset(); }
            else if (backwardTimer.milliseconds() > BACKWARD_HOLD_MS) backwardActive = false;
            boolean backwardHold = BACKWARD_HOLD_ENABLED && backwardActive;
            double backSpeed = odoOk ? Math.max(0, -forwardSpeed) : Math.max(0, -y) * BACKWARD_STICK_MM_S;
            double holdRpm = Math.max(BACKWARD_RPM_MIN, Math.min(BACKWARD_RPM_MAX, backSpeed * BACKWARD_RPM_PER_MM_S));

            boolean feeding = fireState == FIRE_FEED;
            // Only push the next ball when the wheel has recovered to within FEED_OK_RPM, so every ball leaves at the right speed
            boolean pushing = feeding && Math.abs(error) <= FEED_OK_RPM * GEAR_RATIO * TICKS_PER_REV / 60.0;
            boolean wantVelocity = !feeding && !intakeOn && backwardHold;
            if (wantVelocity != intakeVelocityMode) {
                intake.setMode(wantVelocity ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                intakeVelocityMode = wantVelocity;
            }
            String intakeStatus;
            if (pushing)            { intake.setPower(FEED_INTAKE_POWER); intakeStatus = "FEEDING"; }
            else if (feeding)       { intake.setPower(0); intakeStatus = "WAITING for wheel speed"; }
            else if (intakeOn)      { intake.setPower(INTAKE_POWER); intakeStatus = "ON (full)"; }
            else if (wantVelocity)  { intake.setVelocity(holdRpm * INTAKE_TICKS_PER_REV / 60.0); intakeStatus = "BACKING HOLD " + (int) holdRpm + " RPM"; }
            else                    { intake.setPower(INTAKE_IDLE_POWER); intakeStatus = "idle hold " + INTAKE_IDLE_POWER; }

            // =================== OUTTAKE PIDF ===================
            if (targetTps != lastTargetTps) integral = 0;
            lastTargetTps = targetTps;
            double ff = 0, pTerm = 0, iTerm = 0, dTerm = 0, boost = 0, power = 0;
            if (outtakeOn) {
                double scale = NOMINAL_VOLTS / Math.max(battery.getVoltage(), MIN_VOLTS);
                if (error > BOOST_TPS) {
                    power = 1.0;
                    integral = 0;
                } else if (error < -OVERSPEED_TPS) {
                    power = 0;
                    integral = 0;
                } else {
                    ff = kS_PWR + kV * targetTps;
                    pTerm = kP * error;
                    if (kI > 0) {
                        if (!feeding) integral += error * dt;          // frozen during a burst
                        double maxI = I_MAX_POWER / kI;
                        integral = Math.max(-maxI, Math.min(maxI, integral));
                        iTerm = kI * integral;
                    } else integral = 0;
                    dTerm = -kD * accelEma;
                    boost = pushing ? FIRE_BOOST_POWER : 0;           // balls take energy: pay it in advance
                    power = Math.max(0, Math.min(1, (ff + pTerm + iTerm + dTerm + boost) * scale));
                }
            } else integral = 0;
            outtake.setPower(power);

            if (!outtakeOn || Math.abs(error) > TOLERANCE_TPS) settleTimer.reset();
            boolean ready = outtakeOn && settleTimer.milliseconds() > SETTLE_MS;
            if (ready && !wasReady) { gamepad1.rumble(60); gamepad2.rumble(60); }
            wasReady = ready;

            // ----- Shot detection (counts dips) -----
            if (outtakeOn && !inDip && error > SHOT_DIP_TPS) {
                inDip = true;
                minRpmThisShot = rpm;
                recoveryTimer.reset();
                shots++;                       // counted at the dip so rapid fire still counts every ball
                lastBallTimer.reset();
            }
            if (inDip) {
                minRpmThisShot = Math.min(minRpmThisShot, rpm);
                if (error < SHOT_DIP_TPS / 2) {
                    inDip = false;
                    lastDipRpm = minRpmThisShot;
                    lastRecoveryMs = recoveryTimer.milliseconds();
                }
            }
            if (!outtakeOn) inDip = false;

            // =================== TELEMETRY ===================
            telemetry.addLine(red ? "RED (tags 30-37)" : "BLUE (tags 38-45)");
            telemetry.addData("SHOOTER", String.format("%s | target %.0f | actual %.0f RPM | %s",
                    outtakeOn ? "ON" : "OFF", outtakeRpm, rpm, ready ? "READY" : "-"));
            telemetry.addData("BURST", FIRE_NAMES[fireState] + " | balls this burst: " + Math.max(0, shots - shotsAtFire));
            telemetry.addData("TURRET", String.format("%.1f deg (+-%.0f) | %s%s", turretLeftDeg, TURRET_LIMIT_DEG, aimStatus, locked ? " | LOCKED" : ""));
            if (tracker != null) telemetry.addData("TAGS 34-37", String.format("seen: %s | learned %d of 4 | %.0f in | odo fixed by %.1f, %.1f in",
                    tracker.seenTags, tracker.learnedTags, tracker.distIn, tracker.offX / 25.4, tracker.offY / 25.4));
            else telemetry.addData("HIVE", String.format("UP cell: %s %s | tags seen aud/far: %d/%d",
                    raisedCell == CELL_FAR ? "FAR" : "AUDIENCE", heightDetect ? "(auto)" : "(manual: op LT)", nTags[0], nTags[1]));
            for (int c = 0; c < 2 && tracker == null; c++) {
                String nm = c == CELL_FAR ? "FAR cell" : "AUD cell";
                String h = n3d[c] > 0 ? String.format(" h %.0f in", sumHeight[c] / n3d[c] / 25.4) : "";
                telemetry.addData(nm, (cellSeen[c] ? String.format("seen, %.1f deg, %.0f in%s | ", cellBear[c], cellDist[c] / 25.4, h) : "")
                        + (cellKnown[c] ? String.format("odo %.0f, %.0f mm", cellX[c], cellY[c]) : "unknown"));
            }
            if (tracker == null) telemetry.addData("camera odometry fixes", visionFixes + String.format(" (last dist %.0f in)", lastTagDistMm / 25.4));
            telemetry.addData("DRIVE", fcActive ? "FIELD-CENTRIC" : (fieldCentric ? "robot-centric (no odometry!)" : "robot-centric"));
            telemetry.addData("INTAKE", intakeStatus);
            telemetry.addData("GATE", firing ? "OPEN (burst)" : (gateClosed ? "CLOSED" : "OPEN"));
            if (pinpoint != null) telemetry.addData("ODO", String.format("%s | X %.0f Y %.0f mm | hdg %.0f deg",
                    odoOk ? "READY" : pinpoint.getDeviceStatus().toString(), px, py, Math.toDegrees(heading)));
            telemetry.addData("last shot low RPM / recovery ms", String.format("%.0f / %.0f", lastDipRpm, lastRecoveryMs));
            telemetry.addData("power F/P/I/D/boost", String.format("%.2f %.3f %.3f %.3f %.2f", ff, pTerm, iTerm, dTerm, boost));
            telemetry.addData("volts", String.format("%.2f", battery.getVoltage()) + " | PIDF " + pidNote
                    + String.format(" | LOOP %.0f ms%s", dt * 1000, dt > 0.025 ? " (SLOW: shooter less exact)" : ""));
            for (int i = 0; i < GAIN_NAMES.length; i++) {
                telemetry.addData((i == selected ? "> " : "  ") + GAIN_NAMES[i], String.format("%.6f", getGain(i)));
            }
            showControls();
            telemetry.update();
        }

        for (DcMotor w : wheels) w.setPower(0);
        outtake.setPower(0);
        intake.setPower(0);
        if (turret != null) turret.setPower(0);
        if (limelight != null) limelight.stop();
    }
}
