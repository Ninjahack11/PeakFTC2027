package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Pedro Pathing v3 autonomous: drive to the shooting spot, fire all preloads, park.
 * BlueAuto.java / RedAuto.java pick the alliance. Red mirrors every Y and heading.
 *
 * COORDINATES are measured from where the robot STARTS (Pinpoint is zeroed at INIT):
 *   +X = straight ahead of the robot at the start (inches)
 *   +Y = to the robot's LEFT at the start (inches)
 *   heading + = turned LEFT / counter-clockwise (degrees)
 * Write them for the BLUE side. To find a spot: run Pedro "Tests > Localization Test" from the
 * start spot, push the robot to where it shoots well, and copy the X / Y / heading it shows.
 *
 * Shooter, gate and feed values are copied from MainTeleOp so auto shoots like TeleOp does.
 * Turret: must be centered at INIT (same as TeleOp). Auto holds it at TURRET_AIM_DEG.
 */
public abstract class MainAuto extends LinearOpMode {

    protected abstract boolean isRedAlliance();

    // =================== !!! MEASURE THESE (BLUE side) ===================
    static double SHOOT_X_IN = 0, SHOOT_Y_IN = 0, SHOOT_HEADING_DEG = 0;   // 0,0,0 = shoot from the start spot
    // From the team's Auto Pseudo-code sketch (blue robot starts on the top wall in column D, facing the HIVE):
    // shoot from the start, go past the flower on the blue side, down the blue wall, park in the BLUE LOADING ZONE.
    // Read off a drawing, so +-6 in: CHECK each spot on the field with Pedro's Localization Test.
    static double[][] VIA_IN = {
            {32, 39},   // beside the blue-side FLOWER
            {54, 43},   // next to the blue ALLIANCE AREA
    };
    static double PARK_X_IN = 92, PARK_Y_IN = 47, PARK_HEADING_DEG = 0;   // inside the BLUE LOADING ZONE (PARK = 5 pts)
    static boolean DO_PARK = true;
    static double START_DELAY_MS = 0;       // wait before moving (stay out of a partner's way)
    static double TURRET_AIM_DEG = 0;       // turret angle while shooting (+ = left). 0 = straight ahead
    static double SHOOT_RPM = 1800;

    // =================== Timeouts (auto is 30 s) ===================
    static final double DRIVE_TIMEOUT_MS = 7000;   // the park route is ~100 in long
    static final double AT_POSE_IN = 1.5;           // "close enough" to a spot
    static final double SETTLE_AT_SHOOT_MS = 250;   // let the robot stop wobbling before firing

    // =================== Copied from MainTeleOp ===================
    static final String OUTTAKE_NAME = "outtake", INTAKE_NAME = "intake", GATE_NAME = "gate", TURRET_NAME = "turret";
    static final boolean REVERSE_OUTTAKE = true, REVERSE_INTAKE = true, REVERSE_TURRET = false;
    static final boolean TURRET_POSITIVE_IS_LEFT = true;

    static final double GATE_BLOCK_POS = 0.16, GATE_OPEN_POS = 0.0;   // stopper closed / open
    static final double INTAKE_IDLE_POWER = 0.15;   // gently holds the balls in
    static final double FEED_INTAKE_POWER = 0.8;
    static final double FIRE_SPINUP_TPS = 60, FIRE_SPINUP_TIMEOUT_MS = 1500;
    static final double GATE_OPEN_LEAD_MS = 80, FEED_TIME_MS = 3000;   // longer: feeding pauses while the wheel recovers
    static final double FIRE_BOOST_POWER = 0.20;

    static final double TICKS_PER_REV = 28.0, GEAR_RATIO = 1.0;
    static double kS = 0, kV = 2.007992 / 2800.0, kP = 0.0025, kI = 0.0004;   // replaced by Shooter Tune's gains if saved
    static final double I_MAX_POWER = 0.15, BOOST_TPS = 50, OVERSPEED_TPS = 50;
    static final double NOMINAL_VOLTS = 11.5, MIN_VOLTS = 9.0;
    static final double SHOT_DIP_TPS = 60;
    static final double FEED_OK_RPM = 40;           // only push a ball when the wheel is this close to target

    static final double TURRET_TICKS_PER_DEG = 537.7 * (120.0 / 24.0) / 360.0;
    static final double TURRET_KP = 0.02, TURRET_MAX_POWER = 0.6, TURRET_DEADBAND_DEG = 1.0, TURRET_LIMIT_DEG = 87;

    // =================== State ===================
    private enum Step { DELAY, DRIVE_TO_SHOOT, SETTLE, SPINUP, OPEN_GATE, FEED, DRIVE_TO_PARK, DONE }

    private Follower follower;
    private DcMotorEx outtake, intake;
    private DcMotor turret;
    private Servo gate;
    private VoltageSensor battery;

    private double integral = 0;
    private boolean inDip = false;
    private int shots = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        boolean red = isRedAlliance();
        double side = red ? -1 : 1;   // red mirrors Y and heading

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.create(hardwareMap);

        outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (REVERSE_OUTTAKE) outtake.setDirection(DcMotorSimple.Direction.REVERSE);

        intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (REVERSE_INTAKE) intake.setDirection(DcMotorSimple.Direction.REVERSE);

        gate = hardwareMap.get(Servo.class, GATE_NAME);
        gate.setPosition(GATE_BLOCK_POS);

        turret = hardwareMap.get(DcMotor.class, TURRET_NAME);
        if (REVERSE_TURRET) turret.setDirection(DcMotorSimple.Direction.REVERSE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // position at INIT = center
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        battery = hardwareMap.voltageSensor.iterator().next();
        double[] g = FlywheelControl.loadSavedGains();
        if (g != null) {
            double k = 12.0 / NOMINAL_VOLTS;
            kS = g[0] * k; kV = g[1] * k; kP = g[2] * k; kI = g[3] * k;
        }

        Pose start = Pose.zero();
        Pose shoot = new Pose(SHOOT_X_IN, side * SHOOT_Y_IN, Math.toRadians(side * SHOOT_HEADING_DEG));
        Pose park = new Pose(PARK_X_IN, side * PARK_Y_IN, Math.toRadians(side * PARK_HEADING_DEG));
        double turretAim = side * TURRET_AIM_DEG;

        Thread.sleep(500);              // let the Pinpoint boot before zeroing
        follower.setPose(start);

        while (opModeInInit()) {
            follower.update();
            telemetry.addLine(red ? "RED AUTO" : "BLUE AUTO");
            telemetry.addLine("Turret must be CENTERED now. Shooter spins up at START.");
            telemetry.addData("Pose", fmt(follower.pose()));
            telemetry.addData("Shoot at", fmt(shoot));
            telemetry.addData("Park at", DO_PARK ? fmt(park) : "off");
            telemetry.update();
        }
        if (isStopRequested()) return;

        follower.setPose(start);
        ElapsedTime stepTimer = new ElapsedTime(), loopTimer = new ElapsedTime(), matchTimer = new ElapsedTime();
        Step step = Step.DELAY;
        boolean shooterOn = true;

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();
            follower.update();
            Pose now = follower.pose();

            double velocity = outtake.getVelocity();
            double targetTps = SHOOT_RPM * GEAR_RATIO * TICKS_PER_REV / 60.0;
            double error = targetTps - velocity;
            boolean feeding = step == Step.FEED;

            switch (step) {
                case DELAY:
                    if (stepTimer.milliseconds() >= START_DELAY_MS) {
                        if (now.distance(shoot) > AT_POSE_IN || Math.abs(shoot.heading()) > Math.toRadians(2)) {
                            follower.follow(line(start, shoot).linear(start, shoot));
                        } else {
                            follower.hold(shoot);
                        }
                        step = Step.DRIVE_TO_SHOOT;
                        stepTimer.reset();
                    }
                    break;

                case DRIVE_TO_SHOOT:
                    if (arrived(shoot) || stepTimer.milliseconds() > DRIVE_TIMEOUT_MS) {
                        follower.hold(shoot);
                        step = Step.SETTLE;
                        stepTimer.reset();
                    }
                    break;

                case SETTLE:
                    if (stepTimer.milliseconds() > SETTLE_AT_SHOOT_MS) {
                        step = Step.SPINUP;
                        stepTimer.reset();
                    }
                    break;

                case SPINUP:   // same rule as TeleOp: fire once within 60 tick/s, or after 1.5 s
                    if (error <= FIRE_SPINUP_TPS || stepTimer.milliseconds() > FIRE_SPINUP_TIMEOUT_MS) {
                        step = Step.OPEN_GATE;
                        stepTimer.reset();
                    }
                    break;

                case OPEN_GATE:
                    if (stepTimer.milliseconds() > GATE_OPEN_LEAD_MS) {
                        step = Step.FEED;
                        stepTimer.reset();
                    }
                    break;

                case FEED:
                    if (stepTimer.milliseconds() > FEED_TIME_MS) {
                        shooterOn = false;
                        if (DO_PARK) {
                            follower.follow(parkPath(shoot, park, side));
                            step = Step.DRIVE_TO_PARK;
                        } else {
                            step = Step.DONE;
                        }
                        stepTimer.reset();
                    }
                    break;

                case DRIVE_TO_PARK:
                    if (arrived(park) || stepTimer.milliseconds() > DRIVE_TIMEOUT_MS) {
                        follower.hold(park);
                        step = Step.DONE;
                    }
                    break;

                case DONE:
                    break;
            }

            // ----- Gate -----
            boolean gateOpen = step == Step.OPEN_GATE || step == Step.FEED;
            gate.setPosition(gateOpen ? GATE_OPEN_POS : GATE_BLOCK_POS);

            // ----- Intake: push balls through while feeding, otherwise hold them gently -----
            boolean pushing = feeding && Math.abs(error) <= FEED_OK_RPM * GEAR_RATIO * TICKS_PER_REV / 60.0;
            intake.setPower(pushing ? FEED_INTAKE_POWER : feeding ? 0 : INTAKE_IDLE_POWER);

            // ----- Outtake PIDF (same as MainTeleOp) -----
            double power = 0;
            if (shooterOn) {
                double scale = NOMINAL_VOLTS / Math.max(battery.getVoltage(), MIN_VOLTS);
                if (error > BOOST_TPS) {
                    power = 1.0;
                    integral = 0;
                } else if (error < -OVERSPEED_TPS) {
                    power = 0;
                    integral = 0;
                } else {
                    if (!feeding) integral += error * dt;   // frozen during the burst
                    double maxI = I_MAX_POWER / kI;
                    integral = Math.max(-maxI, Math.min(maxI, integral));
                    double boost = pushing ? FIRE_BOOST_POWER : 0;
                    power = Math.max(0, Math.min(1, (kS + kV * targetTps + kP * error + kI * integral + boost) * scale));
                }
            } else integral = 0;
            outtake.setPower(power);

            // ----- Shot counter (telemetry only) -----
            if (shooterOn && !inDip && error > SHOT_DIP_TPS) { inDip = true; shots++; }
            if (inDip && error < SHOT_DIP_TPS / 2) inDip = false;

            // ----- Turret: hold at the aim angle -----
            double dir = TURRET_POSITIVE_IS_LEFT ? 1 : -1;
            double turretLeftDeg = dir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
            double aim = Math.max(-TURRET_LIMIT_DEG, Math.min(TURRET_LIMIT_DEG, turretAim));
            double turretErr = aim - turretLeftDeg;
            double cmd = Math.abs(turretErr) < TURRET_DEADBAND_DEG ? 0
                    : Math.max(-TURRET_MAX_POWER, Math.min(TURRET_MAX_POWER, TURRET_KP * turretErr));
            turret.setPower(dir * cmd);

            telemetry.addData("Step", step);
            telemetry.addData("Time", "%.1f s", matchTimer.seconds());
            telemetry.addData("Pose", fmt(now));
            telemetry.addData("Shooter RPM", "%.0f / %.0f", velocity * 60.0 / (TICKS_PER_REV * GEAR_RATIO), SHOOT_RPM);
            telemetry.addData("Shots seen", shots);
            telemetry.addData("Turret deg", "%.1f -> %.1f", turretLeftDeg, aim);
            telemetry.update();
        }

        outtake.setPower(0);
        intake.setPower(0);
        turret.setPower(0);
    }

    /** Shooting spot -> each VIA point -> park, straight lines, facing the same way until the last leg. */
    private static com.pedropathing.paths.Path parkPath(Pose shoot, Pose park, double side) {
        com.pedropathing.paths.Path[] legs = new com.pedropathing.paths.Path[VIA_IN.length + 1];
        Pose from = shoot;
        for (int i = 0; i < VIA_IN.length; i++) {
            Pose to = new Pose(VIA_IN[i][0], side * VIA_IN[i][1], shoot.heading());
            legs[i] = line(from, to).constant(shoot.heading());
            from = to;
        }
        legs[VIA_IN.length] = line(from, park).linear(from, park);
        return path(legs);
    }

    /** True once the path is finished or the robot is already on the spot. */
    private boolean arrived(Pose target) {
        return !follower.isBusy() || follower.atParametricEnd() || follower.pose().distance(target) < AT_POSE_IN;
    }

    private static String fmt(Pose p) {
        return String.format("x %.1f  y %.1f  h %.0f°", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
