
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Mecanum Drive + Intake + Outtake", group = "Competition")
public class MecanumIntakeOuttake extends LinearOpMode {

    // Drivetrain motors
    private DcMotor FL;
    private DcMotor BL;
    private DcMotor FR;
    private DcMotor BR;

    // Mechanism motors
    private DcMotor inttake;
    private DcMotor outtake;

    // Outtake speed settings
    private double outtakePower = 0.0;
    private final double OUTTAKE_INCREMENT = 0.05;

    // Button tracking (prevents repeated increments)
    private boolean previousRightBumper = false;
    private boolean previousLeftBumper = false;

    @Override
    public void runOpMode() {

        // Hardware mapping
        FL = hardwareMap.get(DcMotor.class, "FL");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");

        inttake = hardwareMap.get(DcMotor.class, "inttake");
        outtake = hardwareMap.get(DcMotor.class, "outtake");

        // Motor directions
        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);

        //outake motor direction
        outtake.setDirection(DcMotor.Direction.REVERSE);

        //intake motor direction
        inttake.setDirection(DcMotor.Direction.REVERSE);


        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);

        // Set all motors to run without encoders
        FL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        inttake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Initial motor powers
        inttake.setPower(0);
        outtake.setPower(0);

        telemetry.addLine("Robot Initialized");
        telemetry.addLine("Ready to start!");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // =================================
            // MECANUM DRIVETRAIN
            // =================================

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            // Mecanum wheel calculations
            double frontLeftPower = y + x + rx;
            double backLeftPower = y - x + rx;
            double frontRightPower = y - x - rx;
            double backRightPower = y + x - rx;

            // Normalize motor powers
            double denominator = Math.max(
                    1.0,
                    Math.max(
                            Math.abs(frontLeftPower),
                            Math.max(
                                    Math.abs(backLeftPower),
                                    Math.max(
                                            Math.abs(frontRightPower),
                                            Math.abs(backRightPower)
                                    )
                            )
                    )
            );

            FL.setPower(frontLeftPower / denominator);
            BL.setPower(backLeftPower / denominator);
            FR.setPower(frontRightPower / denominator);
            BR.setPower(backRightPower / denominator);


            // =================================
            // INTAKE
            // =================================

            if (gamepad1.a) {
                inttake.setPower(1);
            } else {
                inttake.setPower(0);
            }


            // =================================
            // OUTTAKE SPEED CONTROL
            // =================================

            // Right bumper: Increase speed by 0.05
            if (gamepad1.right_bumper && !previousRightBumper) {

                outtakePower += OUTTAKE_INCREMENT;

                // Maximum power = 1.0
                outtakePower = Math.min(1.0, outtakePower);
            }

            // Left bumper: Decrease speed by 0.05
            if (gamepad1.left_bumper && !previousLeftBumper) {

                outtakePower -= OUTTAKE_INCREMENT;

                // Minimum power = 0.0
                outtakePower = Math.max(0.0, outtakePower);
            }

            // Remember previous button states
            previousRightBumper = gamepad1.right_bumper;
            previousLeftBumper = gamepad1.left_bumper;

            // Apply outtake power
            outtake.setPower(outtakePower);


            // =================================
            // TELEMETRY
            // =================================

            telemetry.addData("FL Power", frontLeftPower / denominator);
            telemetry.addData("BL Power", backLeftPower / denominator);
            telemetry.addData("FR Power", frontRightPower / denominator);
            telemetry.addData("BR Power", backRightPower / denominator);

            telemetry.addData("Intake", gamepad1.a ? "RUNNING" : "STOPPED");

            telemetry.addData("Outtake Power", "%.2f", outtakePower);
            telemetry.addData("Outtake Percentage", "%.0f%%", outtakePower * 100);

            telemetry.addLine("R1 = Increase Outtake");
            telemetry.addLine("L1 = Decrease Outtake");

            telemetry.update();
        }
    }
}
