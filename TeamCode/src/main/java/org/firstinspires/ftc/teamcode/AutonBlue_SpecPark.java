package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

@Autonomous
public class AutonBlue_SpecPark extends LinearOpMode {
    IntoTheDeep_Auto_Drivetrain DriveTrain;

    @Override
    public void runOpMode() throws InterruptedException {
        DriveTrain = new IntoTheDeep_Auto_Drivetrain(hardwareMap,telemetry);
        DriveTrain.configDriveTrain();
        waitForStart();;
        sleep(12000);
        DriveTrain.armServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_REST);
        DriveTrain.moveForwardAndBackword(12, 0.5);   // move Forward
       // sleep(10);
       // DriveTrain.SlideLeftAndRight(-15);                 //move Left
       // sleep(10);
        DriveTrain.SlideLeftAndRight(15);                 //move Right
        DriveTrain.DropExtendINCH(14.9);                 //extend up

        DriveTrain.moveForwardAndBackword(13.3, 0.5);      // move up
        sleep(10);
        DriveTrain.moveForwardAndBackword(2,0.1);
        sleep(500);
        DriveTrain.DropExtendINCH(-6.3);             //extend down to clip
        sleep(700);
        DriveTrain.SpecClawSrvo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_CLOSE); // open claw
        sleep(100);
        DriveTrain.DropExtendINCH(0);   // extend down till reset position
        DriveTrain.moveForwardAndBackword(-10, -0.5);   // move back Drive train
        sleep(10);

      DriveTrain.SlideLeftAndRight(-30);
      sleep(100);
      DriveTrain.moveForwardAndBackword(40,0.5);
      sleep(100);
      DriveTrain.RotateLeftRight(23);
      DriveTrain.moveForwardAndBackword(-15,0.5);
      sleep(100);
      DriveTrain.armServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_CLOSE);
      /*sleep(10);
      DriveTrain.RotateLeftRight(46);
      sleep(10);,0
      DriveTrain.DropExtendINCH(0);

      while (!DriveTrain.touch.isPressed()){
            DriveTrain.moveForwardAndBackword(2.5,.25);//look at
            }
      DriveTrain.moveForwardAndBackword(-1.5,0.1);
      DriveTrain.SpecClawSrvo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_OPEN);
      sleep(500);
      DriveTrain.DropExtendINCH(14.9);
      sleep(100);
      DriveTrain.moveForwardAndBackword(-10,0.5);
      sleep(10);
      DriveTrain.RotateLeftRight(46);
      sleep(100);
        DriveTrain.SlideLeftAndRight(-60);
        sleep(100);
        DriveTrain.moveForwardAndBackword(17,0.5);
        DriveTrain.moveForwardAndBackword(2.5,0.1);
        sleep(10);
        DriveTrain.DropExtendINCH(-6.3);
        sleep(1000);
        DriveTrain.SpecClawSrvo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_CLOSE);
        DriveTrain.moveForwardAndBackword(-15,-1);
        DriveTrain.DropExtendINCH(0);
        DriveTrain.SlideLeftAndRight(70);
        DriveTrain.moveForwardAndBackword(-1,-1);

     /*   DriveTrain.moveForwardAndBackword(37,0.75);
        sleep(10);
        DriveTrain.SlideLeftAndRight(13);
        sleep(10);
        DriveTrain.RotateLeftRight(46);
        sleep(250);
        DriveTrain.SlideLeftAndRight(-4.8);
        sleep(10);
        DriveTrain.moveForwardAndBackword(50,0.5);
        sleep(10);
        DriveTrain.moveForwardAndBackword(-10,-0.5);//
        sleep(500);
        DriveTrain.DropExtendINCH(-1);
        DriveTrain.SlideLeftAndRight(-5);
        DriveTrain.moveForwardAndBackword(20,0.5);
      // while (!DriveTrain.touch.isPressed()){
            DriveTrain.moveForwardAndBackword(2.5,0.1);//look at
       // }
        DriveTrain.moveForwardAndBackword(-1.5,-0.1);
        DriveTrain.SpecClawSrvo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_REST);
        sleep(1000);
        DriveTrain.DropExtendINCH(15);
        sleep(1000);
        DriveTrain.moveForwardAndBackword(-10,-0.25);
        DriveTrain.SlideLeftAndRight(70);
        sleep(10);
        DriveTrain.RotateLeftRight(46);
        sleep(10);
        DriveTrain.moveForwardAndBackword(15.3,0.5);
        sleep(10);
        DriveTrain.moveForwardAndBackword(-2,0.1);
        sleep(200);
        DriveTrain.DropExtendINCH(-6.6);
        sleep(250);
        DriveTrain.SpecClawSrvo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_CLOSE);
        sleep(100);



       */



      //  DriveTrain.ParkFromScoreZone();
        //  sleep(10);
        //DriveTrain.PickUpSampleToScore();
        //  DriveTrain.HandServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_OPEN);
        //   DriveTrain.ClawServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_OPEN);
        //   DriveTrain.moveForwardAndBackword(4,0.5);
        //   sleep(100);
        //   DriveTrain.ClawServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_CLOSE);
        //    sleep(10);
        //    DriveTrain.DepositTheSample();
        /*
        DriveTrain.DropExtendINCH(0);
        DriveTrain.moveLeftRight(28);
        sleep(10);
        DriveTrain.SlideLeftAndRight(30);
        sleep(10);
        DriveTrain.PickUpSampleToScore();
        sleep(20);
        DriveTrain.DepositTheSample();
        DriveTrain.moveForwardAndBackword(6);
        sleep(10);
      DriveTrain.DropExtendINCH(20);
        sleep(1000);
       // DriveTrain.moveForwardAndBackword(20);
       //  DriveTrain.stopDriveTrain();
        DriveTrain.SpecClawSrvo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_OPEN);
        //DriveTrain.SlideLeftAndRight(15);//slide to the left
        // DriveTrain.stopDriveTrain();
        DriveTrain.DropExtendINCH(19);
        sleep(1000);
        //DriveTrain.moveForwardAndBackword(6.5);//slide to the right
        //DriveTrain.stopDriveTrain();
   sleep(10);
        DriveTrain.DropExtendINCH(-6);
        sleep(10);
        DriveTrain.DropExtendINCH(0);
        sleep(10000);*/

    }
}
