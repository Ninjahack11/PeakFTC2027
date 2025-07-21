package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous
public class AutonBlue_Basket extends LinearOpMode {
    IntoTheDeep_Auto_Drivetrain DriveTrain;

    @Override
    public void runOpMode() throws InterruptedException {
        DriveTrain = new IntoTheDeep_Auto_Drivetrain(hardwareMap,telemetry);
        DriveTrain.configDriveTrain();
        waitForStart();
    DriveTrain.OutakeServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_CLOSE);
    sleep(100);
    DriveTrain.ClawServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_OPEN);
    DriveTrain.moveForwardAndBackword(-12,1);
    sleep(100);
    DriveTrain.SlideLeftAndRight(10);
    sleep(100);






    }
}
