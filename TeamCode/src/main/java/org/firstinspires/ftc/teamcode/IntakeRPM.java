package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Intake RPM")
public class IntakeRPM extends LinearOpMode {

    // ---------- Hardware ----------
    static final String MOTOR_NAME = "intake";
    static final boolean REVERSE_MOTOR = true;    // flip to true if it spins the wrong way

    // ---------- Speed ----------
    static final double TICKS_PER_REV = 28.0;      // 6000 RPM goBILDA-style encoder; change if different
    static double targetRpm = 1150.0;              // base RPM
    static final double STEP_BIG = 50.0;           // D-pad up/down
    static final double STEP_SMALL = 10.0;         // D-pad right/left
    static final double MAX_RPM = 5800.0;

    @Override
    public void runOpMode() {
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);   // built-in velocity control
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (REVERSE_MOTOR) intake.setDirection(DcMotorSimple.Direction.REVERSE);

        boolean running = false;
        boolean lastUp = false, lastDown = false, lastRight = false, lastLeft = false;

        telemetry.addLine("A = run intake | B = stop");
        telemetry.addLine("D-pad up/down = RPM +-50 | left/right = +-10");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) running = true;
            if (gamepad1.b) running = false;

            // ----- Live RPM adjust (one press = one step) -----
            if (gamepad1.dpad_up && !lastUp) targetRpm += STEP_BIG;
            if (gamepad1.dpad_down && !lastDown) targetRpm -= STEP_BIG;
            if (gamepad1.dpad_right && !lastRight) targetRpm += STEP_SMALL;
            if (gamepad1.dpad_left && !lastLeft) targetRpm -= STEP_SMALL;
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastRight = gamepad1.dpad_right; lastLeft = gamepad1.dpad_left;
            targetRpm = Math.max(0, Math.min(MAX_RPM, targetRpm));

            double targetTps = targetRpm * TICKS_PER_REV / 60.0;

            if (running) {
                intake.setVelocity(targetTps);
            } else {
                intake.setPower(0);
            }

            double actualRpm = intake.getVelocity() * 60.0 / TICKS_PER_REV;

            telemetry.addData("running", running);
            telemetry.addData("target RPM", targetRpm);
            telemetry.addData("actual RPM", actualRpm);
            telemetry.addLine("A run | B stop | D-pad up/down +-50 | left/right +-10");
            telemetry.update();
        }

        intake.setPower(0);
    }
}