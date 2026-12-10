package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Shooter + Intake")
public class ShooterAndIntake extends LinearOpMode {

    // ---------- Hardware ----------
    static final String OUTTAKE_NAME = "outtake";
    static final String INTAKE_NAME = "intake";
    static final boolean REVERSE_OUTTAKE = true;
    static final boolean REVERSE_INTAKE = true;   // flip if balls get pushed out instead of in

    // ---------- Outtake speed ----------
    static final double TICKS_PER_REV = 28.0;
    static final double GEAR_RATIO = 1.0;          // measured 1:1 with Tick Reader
    static double outtakeRpm = 1800.0;             // D-pad changes it live
    static final double STEP_BIG = 50.0;           // D-pad up/down
    static final double STEP_SMALL = 10.0;         // D-pad right/left
    static final double MAX_RPM = 5800.0;

    // ---------- Outtake PIDF gains (live-tunable; write final values here) ----------
    static double kV = 2.007992 / 2800.0;   // F: power per tick/sec of target (feedforward)
    static double kP = 0.0025;        // P: power per tick/sec of error (raised for faster recovery between balls)
    static double kI = 0.0004;            // I: power per tick of accumulated error (start at 0)
    static double kD = 0.0;            // D: damps fast speed changes (start at 0)

    // Step size for live tuning, in the same order: kV, kP, kI, kD
    static final double[] GAIN_STEPS = {0.00002, 0.0001, 0.0002, 0.00001};
    static final String[] GAIN_NAMES = {"kV (F)", "kP", "kI", "kD"};

    // ---------- Limits and safety rules ----------
    static final double I_MAX_POWER = 0.15;        // I term can never add more than this much power
    static final double BOOST_TPS = 50;            // this far below target = full power (lowered so recovery starts sooner)
    static final double OVERSPEED_TPS = 50;        // this far above target = power off, coast down
    static final double NOMINAL_VOLTS = 11.5;
    static final double MIN_VOLTS = 9.0;
    static final double TOLERANCE_TPS = 20;      // READY window
    static final double SETTLE_MS = 60;
    static final double SHOT_DIP_TPS = 60;

    // ---------- Intake speed ----------
    static final double INTAKE_RPM = 1150.0;
    static final double INTAKE_TICKS_PER_REV = 28.0;

    // ---------- Gate servo (blocks balls from reaching the outtake) ----------
    static final double GATE_STEP = 0.05;          // gamepad 2 D-pad up/down changes the current gate position by this much
    static final String GATE_NAME = "gate";       //AKSH IS A POOP
    static double GATE_BLOCK_POS = 0.63;      // CLOSED: blocks the balls (gate ON). Also the starting position.
    static double GATE_OPEN_POS = 0.5;        // OPEN: lets balls through (gate OFF)

    static double getGain(int i) {
        switch (i) {
            case 0: return kV;
            case 1: return kP;
            case 2: return kI;
            default: return kD;
        }
    }

    static void changeGain(int i, double delta) {
        switch (i) {
            case 0: kV = Math.max(0, kV + delta); break;
            case 1: kP = Math.max(0, kP + delta); break;
            case 2: kI = Math.max(0, kI + delta); break;
            default: kD = Math.max(0, kD + delta); break;
        }
    }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // ----- Outtake: our own PIDF, no built-in velocity mode -----
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (REVERSE_OUTTAKE) outtake.setDirection(DcMotorSimple.Direction.REVERSE);

        // ----- Intake: built-in velocity control -----
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (REVERSE_INTAKE) intake.setDirection(DcMotorSimple.Direction.REVERSE);

        // ----- Gate servo: starts CLOSED (0.65 ) so no ball can reach the outtake by accident -----
        Servo gate = hardwareMap.get(Servo.class, GATE_NAME);
        gate.setPosition(GATE_BLOCK_POS);

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        ElapsedTime settleTimer = new ElapsedTime();
        ElapsedTime recoveryTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();
        boolean outtakeOn = false;
        boolean intakeOn = false;
        boolean gateOn = true;
        boolean lastGateBtn = false;
        boolean lastG2Up = false, lastG2Down = false;
        boolean lastUp = false, lastDown = false, lastRight = false, lastLeft = false;
        boolean lastBack = false, lastRB = false, lastLB = false;
        boolean wasReady = false;
        boolean inDip = false;
        int selected = 1;                // which gain the bumpers change (starts on kP)
        double integral = 0;
        double prevVelocity = 0, accelEma = 0;
        double lastTargetTps = -1;
        double peakRpm = 0;
        int shots = 0;
        double minRpmThisShot = 0;
        double lastDipRpm = 0;
        double lastRecoveryMs = 0;

        telemetry.addLine("OUTTAKE: A on | B off | D-pad = RPM");
        telemetry.addLine("INTAKE:  X on | Y off");
        telemetry.addLine("GATE:    RIGHT trigger = flip on/off | GAMEPAD 2 D-pad up/down = position +-0.05");
        telemetry.addLine("TUNE: BACK = pick gain | R bumper + | L bumper -");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // ----- On / off buttons -----
            if (gamepad1.a && !outtakeOn) peakRpm = 0;   // fresh peak on each spin-up
            if (gamepad1.a) outtakeOn = true;
            if (gamepad1.b) outtakeOn = false;
            if (gamepad1.x) intakeOn = true;
            if (gamepad1.y) intakeOn = false;
            boolean gateBtn = gamepad1.right_trigger > 0.5;     // RIGHT trigger = flip the gate
            if (gateBtn) gateOn = false;       // one press = one flip
            else gateOn = true;
            // ----- Gamepad 2 D-pad: nudge the gate position (changes whichever position is active now) -----
            if (gamepad2.dpad_up && !lastG2Up) {
                if (gateOn) GATE_BLOCK_POS = Math.min(1.0, Math.round((GATE_BLOCK_POS + GATE_STEP) * 100) / 100.0);
                else        GATE_OPEN_POS  = Math.min(1.0, Math.round((GATE_OPEN_POS  + GATE_STEP) * 100) / 100.0);
            }
            if (gamepad2.dpad_down && !lastG2Down) {
                if (gateOn) GATE_BLOCK_POS = Math.max(0.0, Math.round((GATE_BLOCK_POS - GATE_STEP) * 100) / 100.0);
                else        GATE_OPEN_POS  = Math.max(0.0, Math.round((GATE_OPEN_POS  - GATE_STEP) * 100) / 100.0);
            }
            lastG2Up = gamepad2.dpad_up; lastG2Down = gamepad2.dpad_down;

            gate.setPosition(gateOn ? GATE_BLOCK_POS : GATE_OPEN_POS);

            // ----- Live outtake RPM adjust (one press = one step) -----
            if (gamepad1.dpad_up && !lastUp) outtakeRpm += STEP_BIG;
            if (gamepad1.dpad_down && !lastDown) outtakeRpm -= STEP_BIG;
            if (gamepad1.dpad_right && !lastRight) outtakeRpm += STEP_SMALL;
            if (gamepad1.dpad_left && !lastLeft) outtakeRpm -= STEP_SMALL;
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastRight = gamepad1.dpad_right; lastLeft = gamepad1.dpad_left;
            outtakeRpm = Math.max(0, Math.min(MAX_RPM, outtakeRpm));
            double targetTps = outtakeRpm * GEAR_RATIO * TICKS_PER_REV / 60.0;

            // ----- Live gain tuning: BACK picks the gain, bumpers change it -----
            if (gamepad1.back && !lastBack) selected = (selected + 1) % GAIN_NAMES.length;
            if (gamepad1.right_bumper && !lastRB) changeGain(selected, GAIN_STEPS[selected]);
            if (gamepad1.left_bumper && !lastLB) changeGain(selected, -GAIN_STEPS[selected]);
            lastBack = gamepad1.back; lastRB = gamepad1.right_bumper; lastLB = gamepad1.left_bumper;

            // ----- Intake -----
            if (intakeOn) {
                intake.setVelocity(INTAKE_RPM * INTAKE_TICKS_PER_REV / 60.0);
            } else {
                intake.setPower(0);
            }

            // ----- Outtake measurements -----
            double dt = Math.max(loopTimer.seconds(), 1e-3);
            loopTimer.reset();
            double velocity = outtake.getVelocity();   // ticks/sec
            double accel = (velocity - prevVelocity) / dt;
            accelEma = 0.8 * accelEma + 0.2 * accel;    // smoothed so D is not jittery
            prevVelocity = velocity;
            double error = targetTps - velocity;
            double rpm = velocity * 60.0 / (TICKS_PER_REV * GEAR_RATIO);
            peakRpm = Math.max(peakRpm, rpm);

            if (targetTps != lastTargetTps) integral = 0;   // new target: forget old accumulated error
            lastTargetTps = targetTps;

            // ----- Outtake PIDF -----
            double ff = 0, pTerm = 0, iTerm = 0, dTerm = 0;
            double power = 0;
            if (outtakeOn) {
                double scale = NOMINAL_VOLTS / Math.max(battery.getVoltage(), MIN_VOLTS);
                if (error > BOOST_TPS) {
                    power = 1.0;                 // far below target: full power, no integral buildup
                    integral = 0;
                } else if (error < -OVERSPEED_TPS) {
                    power = 0;                   // well above target: coast down
                    integral = 0;
                } else {
                    ff = kV * targetTps;                         // F
                    pTerm = kP * error;                          // P
                    if (kI > 0) {                                // I (clamped so it cannot wind up)
                        integral += error * dt;
                        double maxIntegral = I_MAX_POWER / kI;
                        integral = Math.max(-maxIntegral, Math.min(maxIntegral, integral));
                        iTerm = kI * integral;
                    } else {
                        integral = 0;
                    }
                    dTerm = -kD * accelEma;                      // D (on measured speed, no kick)
                    power = (ff + pTerm + iTerm + dTerm) * scale;
                    power = Math.max(0, Math.min(1, power));
                }
            } else {
                integral = 0;
            }
            outtake.setPower(power);

            // ----- Ready gate + rumble -----
            if (!outtakeOn || Math.abs(error) > TOLERANCE_TPS) settleTimer.reset();
            boolean ready = outtakeOn && settleTimer.milliseconds() > SETTLE_MS;
            if (ready && !wasReady) gamepad1.rumble(60);
            wasReady = ready;

            // ----- Shot detection -----
            if (outtakeOn && !inDip && error > SHOT_DIP_TPS) {
                inDip = true;
                minRpmThisShot = rpm;
                recoveryTimer.reset();
            }
            if (inDip) {
                minRpmThisShot = Math.min(minRpmThisShot, rpm);
                if (ready) {
                    inDip = false;
                    shots++;
                    lastDipRpm = minRpmThisShot;
                    lastRecoveryMs = recoveryTimer.milliseconds();
                }
            }
            if (!outtakeOn) inDip = false;

            telemetry.addData("OUTTAKE", outtakeOn ? "ON" : "OFF");
            telemetry.addData("outtake target RPM", outtakeRpm);
            telemetry.addData("outtake actual RPM", rpm);
            telemetry.addData("outtake peak RPM", peakRpm);
            telemetry.addData("READY", ready);
            telemetry.addData("shots detected", shots);
            telemetry.addData("last shot lowest RPM", lastDipRpm);
            telemetry.addData("last recovery (ms)", lastRecoveryMs);
            telemetry.addData("power F/P/I/D", String.format("%.3f / %.3f / %.3f / %.3f", ff, pTerm, iTerm, dTerm));
            telemetry.addData("INTAKE", intakeOn ? "ON" : "OFF");
            telemetry.addData("GATE", gateOn ? "ON (blocking)" : "OFF (open)");
            telemetry.addData("gate block pos / open pos", String.format("%.2f / %.2f", GATE_BLOCK_POS, GATE_OPEN_POS));
            telemetry.addData("intake actual RPM", intake.getVelocity() * 60.0 / INTAKE_TICKS_PER_REV);
            telemetry.addData("volts", battery.getVoltage());
            telemetry.addLine("---- GAINS (> = selected) ----");
            for (int i = 0; i < GAIN_NAMES.length; i++) {
                telemetry.addData((i == selected ? "> " : "  ") + GAIN_NAMES[i], String.format("%.8f", getGain(i)));
            }
            telemetry.addLine("OUTTAKE: A on | B off | D-pad up/down +-50, left/right +-10");
            telemetry.addLine("INTAKE:  X on | Y off");
            telemetry.addLine("GATE:    RIGHT trigger = flip on/off | GAMEPAD 2 D-pad up/down = position +-0.05");
            telemetry.addLine("TUNE: BACK = pick gain | R bumper + | L bumper -");
            telemetry.update();
        }

        outtake.setPower(0);
        intake.setPower(0);
    }
}