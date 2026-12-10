package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Shooter Outtake")
public class ShooterPIDF extends LinearOpMode {

    // ---------- Hardware ----------
    static final String MOTOR_NAME = "outtake";
    static final boolean REVERSE_MOTOR = true;     // true if actual RPM reads negative

    // ---------- Conversion ----------
    static final double TICKS_PER_REV = 28.0;      // 6000 RPM goBILDA-style encoder
    static final double GEAR_RATIO = 1.0;          // motor revs per wheel rev (1.0 = direct)
    static double targetRpm = 1800.0;              // wheel RPM; D-pad changes it live while running
    static final double STEP_BIG = 50.0;           // D-pad up/down
    static final double STEP_SMALL = 10.0;         // D-pad right/left
    static final double MAX_RPM = 5800.0;

    // ---------- Tune these ----------
    static double kV = 1.0 / 2800.0;   // step 1: raise until steady RPM ~ 2846 with kP = 0
    static double kP = 0.0;            // step 2: try 0.0003 after kV is right
    static final double BOOST_TPS = 300;       // error above this = full power for fast recovery

    // ---------- Voltage + readiness ----------
    static final double NOMINAL_VOLTS = 12.0;
    static final double MIN_VOLTS = 9.0;
    static final double TOLERANCE_TPS = 25.0;  // ~54 RPM window
    static final double SETTLE_MS = 60;        // time in tolerance before READY

    // ---------- Shot detection ----------
    static final double SHOT_DIP_TPS = 60;     // drop this far below target = a ball was fired

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (REVERSE_MOTOR) outtake.setDirection(DcMotorSimple.Direction.REVERSE);

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        ElapsedTime settleTimer = new ElapsedTime();
        ElapsedTime recoveryTimer = new ElapsedTime();
        boolean spinning = false;
        double peakRpm = 0;
        double settledRpm = 0;
        double prevVelocity = 0, accelEma = 0;
        ElapsedTime loopTimer = new ElapsedTime();
        boolean lastUp = false, lastDown = false, lastRight = false, lastLeft = false;
        boolean lastLB = false, lastRB = false, lastLT = false, lastRT = false, lastY = false;
        boolean wasReady = false;
        boolean inDip = false;
        int shots = 0;
        double minRpmThisShot = 0;
        double lastDipRpm = 0;
        double lastRecoveryMs = 0;

        telemetry.addLine("A spin up | B stop | X reset peak | D-pad = target");
        telemetry.addLine("Bumpers = kV +-5% | Triggers = kP +-0.0001 | Y = apply suggested kV");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a && !spinning) peakRpm = 0;   // fresh peak on every spin-up
            if (gamepad1.a) spinning = true;
            if (gamepad1.b) spinning = false;

            // ----- Live target adjust (edge-triggered so one press = one step) -----
            if (gamepad1.dpad_up && !lastUp) targetRpm += STEP_BIG;
            if (gamepad1.dpad_down && !lastDown) targetRpm -= STEP_BIG;
            if (gamepad1.dpad_right && !lastRight) targetRpm += STEP_SMALL;
            if (gamepad1.dpad_left && !lastLeft) targetRpm -= STEP_SMALL;
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastRight = gamepad1.dpad_right; lastLeft = gamepad1.dpad_left;
            targetRpm = Math.max(0, Math.min(MAX_RPM, targetRpm));

            // ----- Live gain tuning (edge-triggered: one press = one step) -----
            boolean lt = gamepad1.left_trigger > 0.5;
            boolean rt = gamepad1.right_trigger > 0.5;
            if (gamepad1.right_bumper && !lastRB) kV *= 1.05;
            if (gamepad1.left_bumper && !lastLB) kV /= 1.05;
            if (rt && !lastRT) kP += 0.0001;
            if (lt && !lastLT) kP = Math.max(0, kP - 0.0001);
            lastRB = gamepad1.right_bumper; lastLB = gamepad1.left_bumper;
            lastRT = rt; lastLT = lt;
            double targetTps = targetRpm * GEAR_RATIO * TICKS_PER_REV / 60.0;

            double velocity = outtake.getVelocity();   // ticks/sec
            double error = targetTps - velocity;
            double rpm = velocity * 60.0 / (TICKS_PER_REV * GEAR_RATIO);
            if (gamepad1.x) peakRpm = 0;               // X = reset peak readout
            peakRpm = Math.max(peakRpm, rpm);

            // Smoothed acceleration, used to know when the wheel has reached steady speed
            double dt = Math.max(loopTimer.seconds(), 1e-3);
            loopTimer.reset();
            accelEma = 0.9 * accelEma + 0.1 * ((velocity - prevVelocity) / dt);
            prevVelocity = velocity;

            // ----- Control: boost when far below target, feedforward + P otherwise -----
            double power = 0;
            if (spinning) {
                double volts = Math.max(battery.getVoltage(), MIN_VOLTS);
                if (error > BOOST_TPS) {
                    power = 1.0;
                } else {
                    power = (kV * targetTps + kP * error) * (NOMINAL_VOLTS / volts);
                }
                power = Math.max(0, Math.min(1, power));
                if (error < -TOLERANCE_TPS) power = 0;   // above target: coast down, never push
            }
            outtake.setPower(power);

            // ----- Ready gate -----
            if (!spinning || Math.abs(error) > TOLERANCE_TPS) settleTimer.reset();
            boolean ready = spinning && settleTimer.milliseconds() > SETTLE_MS;
            if (ready) settledRpm = rpm;

            // Rumble once each time the wheel becomes ready (feed the next ball now)
            if (ready && !wasReady) gamepad1.rumble(60);
            wasReady = ready;

            // ----- Shot detection: dip below target = ball fired, recovered = ready again -----
            if (spinning && !inDip && error > SHOT_DIP_TPS) {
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
            if (!spinning) inDip = false;

            telemetry.addData("READY", ready);
            telemetry.addData("target RPM", targetRpm);
            telemetry.addData("actual RPM", rpm);
            telemetry.addData("peak RPM (X resets)", peakRpm);
            telemetry.addData("encoder ticks", outtake.getCurrentPosition());
            telemetry.addData("shots detected", shots);
            telemetry.addData("last shot lowest RPM", lastDipRpm);
            telemetry.addData("last recovery (ms)", lastRecoveryMs);
            telemetry.addData("power", power);
            telemetry.addData("volts", battery.getVoltage());
            telemetry.addData("kV", String.format("%.8f", kV));
            telemetry.addData("kP", String.format("%.5f", kP));
            // ----- Plain-English diagnosis so you do not have to read raw numbers -----
            String verdict;
            if (!spinning) verdict = "OFF";
            else if (peakRpm - targetRpm > 100) verdict = "OVERSHOOT +" + Math.round(peakRpm - targetRpm) + " RPM";
            else if (ready) verdict = "OK at target";
            else verdict = "not at target yet";
            boolean steady = spinning && velocity > 200 && Math.abs(accelEma) < 150
                    && error <= BOOST_TPS && kP < 0.00001;
            telemetry.addData("VERDICT", verdict);
            telemetry.addData("settled RPM", settledRpm);
            telemetry.addData("suggested kV (steady, kP=0)", steady ? kV * targetTps / velocity : Double.NaN);
            // Y = copy the suggested kV into kV (only works when the wheel is steady and kP is 0)
            if (gamepad1.y && !lastY && steady) kV = kV * targetTps / velocity;
            lastY = gamepad1.y;

            telemetry.addLine("--------- CONTROLS ---------");
            telemetry.addLine("A spin up | B stop | X reset peak");
            telemetry.addLine("D-pad up/down = target +-50 RPM | left/right = +-10");
            telemetry.addLine("kV: RIGHT bumper +5% | LEFT bumper -5%");
            telemetry.addLine("kV: Y = apply suggested kV (steady, kP=0)");
            telemetry.addLine("kP: RIGHT trigger +0.0001 | LEFT trigger -0.0001");
            telemetry.addLine("Tune kV first (kP=0), then kP. Write final values into the code.");
            telemetry.update();
        }

        outtake.setPower(0);
    }
}