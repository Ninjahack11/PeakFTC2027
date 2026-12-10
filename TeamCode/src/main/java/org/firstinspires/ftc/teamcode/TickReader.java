package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Tick Reader")
public class TickReader extends LinearOpMode {

    static final String MOTOR_NAME = "outtake";
    static final double TICKS_PER_MOTOR_REV = 28.0;

    @Override
    public void runOpMode() {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // wheel spins freely by hand

        int baseline = 0;

        telemetry.addLine("Motor stays OFF. Press B to zero, then turn the wheel by hand.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            motor.setPower(0);

            int raw = motor.getCurrentPosition();
            if (gamepad1.b) baseline = raw;   // B = zero the count here

            int ticks = raw - baseline;

            telemetry.addData("ticks since zero", ticks);
            telemetry.addData("motor revs", ticks / TICKS_PER_MOTOR_REV);
            telemetry.addData("raw ticks", raw);
            telemetry.addLine("Turn the wheel ONE full revolution, then read motor revs = GEAR_RATIO");
            telemetry.update();
        }
    }
}