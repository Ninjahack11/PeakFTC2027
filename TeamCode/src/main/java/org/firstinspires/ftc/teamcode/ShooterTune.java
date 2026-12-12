package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.MainTeleOp.*;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * ============== SHOOTER TUNE: measures the shooter and calculates its PIDF ==============
 * 1. REMOVE ALL BALLS. Nothing touching the wheel.
 * 2. START: the wheel steps through 30%, 50%, 70%, 100% power (about 5 s). The code measures how the wheel responds
 *    (FlywheelControl: least squares for kS/kV/kA, then pole placement for P and I).
 * 3. The new gains are saved on the robot (peak_shooter.txt). TeleOp, Auto and Auto Shooter load them.
 * 4. Then it holds TEST_RPM so you can see how steady it is.  A = run the test again.  B = stop the wheel.
 * =======================================================================================
 */
@TeleOp(name = "Shooter Tune", group = "Test")
public class ShooterTune extends LinearOpMode {
    static final double[] STEP_POWERS = {0.3, 0.5, 0.7, 1.0};
    static final double STEP_SECONDS = 1.2;
    static final double TEST_RPM = 1800;

    @Override
    public void runOpMode() throws InterruptedException {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        if (REVERSE_OUTTAKE) outtake.setDirection(DcMotorSimple.Direction.REVERSE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        FlywheelControl wheel = new FlywheelControl();
        double[] old = FlywheelControl.loadSavedGains();
        String oldNote = old == null ? "none saved yet (using the hand-tuned ones)"
                : String.format("kS %.3f kV %.6f kP %.5f kI %.5f", old[0], old[1], old[2], old[3]);

        while (opModeInInit()) {
            telemetry.addLine("REMOVE ALL BALLS. The wheel will speed up in 4 steps to FULL power (about 5 s).");
            telemetry.addData("Saved gains", oldNote);
            telemetry.addData("Battery", "%.2f V (charge it if under 12.5)", battery.getVoltage());
            telemetry.update();
        }

        boolean runTest = true;
        String result = "";
        ElapsedTime loop = new ElapsedTime(), hold = new ElapsedTime();
        double sumErr = 0, maxErr = 0;
        int n = 0;
        boolean aPrev = false;

        while (opModeIsActive()) {
            if (runTest) {
                runTest = false;
                // Wait for the wheel to stop so every test starts the same way
                outtake.setPower(0);
                while (opModeIsActive() && Math.abs(outtake.getVelocity()) > 20) {
                    telemetry.addLine("Waiting for the wheel to stop...");
                    telemetry.update();
                }
                outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                wheel.startTune();
                loop.reset();
                double peak = 0;
                // Several power levels: one level can't tell friction apart from speed, several can.
                for (double p : STEP_POWERS) {
                    ElapsedTime t = new ElapsedTime();
                    while (opModeIsActive() && t.seconds() < STEP_SECONDS) {
                        outtake.setPower(p);
                        double dt = loop.seconds();
                        loop.reset();
                        double w = outtake.getVelocity();
                        peak = Math.max(peak, w);
                        wheel.sample(dt, p * battery.getVoltage(), outtake.getCurrentPosition(), w);
                        telemetry.addLine("MEASURING... keep clear");
                        telemetry.addData("Power", "%.1f", p);
                        telemetry.addData("RPM", "%.0f", w * 60 / (TICKS_PER_REV * GEAR_RATIO));
                        telemetry.update();
                    }
                }
                outtake.setPower(0);
                if (wheel.finishTune()) {
                    boolean saved = FlywheelControl.saveGains(wheel);
                    result = String.format("NEW: kS %.3f kV %.6f kP %.5f kI %.5f %s (top speed %.0f RPM)",
                            wheel.kS, wheel.kV, wheel.kP, wheel.kI, saved ? "| SAVED" : "| COULD NOT SAVE",
                            peak * 60 / (TICKS_PER_REV * GEAR_RATIO));
                } else {
                    result = "FAILED: " + wheel.note + " (old gains kept)";
                }
                hold.reset();
                sumErr = 0; maxErr = 0; n = 0;
                wheel.reset();
                loop.reset();
            }

            // ---------- Hold TEST_RPM with the gains (new ones if the test worked) ----------
            boolean useNew = wheel.tuned;
            double dt = Math.max(loop.seconds(), 1e-3);
            loop.reset();
            double target = TEST_RPM * GEAR_RATIO * TICKS_PER_REV / 60;
            double w = outtake.getVelocity();
            double power = 0;
            if (useNew && !gamepad1.b) power = wheel.power(target, w, dt, battery.getVoltage(), false, 0);
            outtake.setPower(power);
            double errRpm = (target - w) * 60 / (TICKS_PER_REV * GEAR_RATIO);
            if (useNew && hold.seconds() > 2.5 && !gamepad1.b) {   // after it settles
                sumErr += Math.abs(errRpm); maxErr = Math.max(maxErr, Math.abs(errRpm)); n++;
            }
            if (gamepad1.a && !aPrev) runTest = true;
            aPrev = gamepad1.a;

            telemetry.addData("RESULT", result);
            telemetry.addData("Old gains", oldNote);
            if (useNew) {
                telemetry.addData("HOLD " + (int) TEST_RPM, "%.0f RPM | error now %+.0f", w * 60 / (TICKS_PER_REV * GEAR_RATIO), -errRpm);
                telemetry.addData("Steady?", n > 0 ? String.format("avg error %.0f RPM, worst %.0f RPM -> %s", sumErr / n, maxErr,
                        maxErr < 25 ? "GOOD (well inside the +-40 hit window)" : maxErr < 40 ? "OK" : "TOO WOBBLY: run again with a charged battery") : "settling...");
            }
            telemetry.addLine("A = run the test again | B (hold) = stop the wheel");
            telemetry.update();
        }
        outtake.setPower(0);
    }
}
