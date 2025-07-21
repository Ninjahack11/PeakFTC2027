package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntoTheDeep_Auto_Drivetrain {
    HardwareMap hardwareMap;
    Telemetry telemetry;
    private DcMotor FLeft;
    private DcMotor BLeft;
    private DcMotor Fright;
    private DcMotor Bright;

    private DcMotor Pick;

    private DcMotor Drop;


// Servos
    private Servo hand;
    private  Servo claw;
    private Servo RoClaw;
    private Servo SpecClaw;

    private Servo arm;

    private Servo outake;

    private ElapsedTime runtime;

    public   peakFTCServo SpecClawSrvo;
    public peakFTCServo ClawServo;
    public peakFTCServo OutakeServo;
    public peakFTCServo HandServo;

    public peakFTCServo armServo;

    // Sensors

    public TouchSensor touch;

    //Calculation for motor to calculate inches
    static final double     COUNTS_PER_MOTOR_REV_5202    = 751.8 ;    // eg: go bilda 5202 Motor Encoder
    static final double     COUNTS_PER_MOTOR_REV_5203    = 384.5 ;    // eg: go bilda 5203 Motor Encoder
    static final double     COUNTS_PER_MOTOR_REV_5203_DriveTrain    = 537.7 ;    // eg: go bilda 5203 Motor Encoder
    static final double     DRIVE_GEAR_REDUCTION    = 1.0 ;     // No External Gearing.
    static final double     WHEEL_DIAMETER_INCHES_GB_MW   = 4.03 ;     // For figuring circumference
    static final double     WHEEL_DIAMETER_INCHES_GB_LS   = 1.5 ;     // For figuring circumference
    static final double     WHEEL_DIAMETER_INCHES_TXT   = 1.5 ;     // For figuring circumference
    static final double     COUNTS_PER_INCH_5203         = (COUNTS_PER_MOTOR_REV_5203 * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES_GB_MW * 3.1415);
    static final double     COUNTS_PER_INCH_5203_DriveTrain         = (COUNTS_PER_MOTOR_REV_5203_DriveTrain * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES_GB_MW * 3.1415);

    static final double     COUNTS_PER_INCH_5203_RS         = (COUNTS_PER_MOTOR_REV_5203 * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES_GB_LS * 3.1415);

    static final double     COUNTS_PER_INCH_5202         = (COUNTS_PER_MOTOR_REV_5202 * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES_TXT * 3.1415);

    public IntoTheDeep_Auto_Drivetrain(HardwareMap hMap, Telemetry tel) {

        hardwareMap = hMap;
        telemetry = tel;

    }
    public void configDriveTrain() {
        // group DriveTranin
        FLeft = hardwareMap.dcMotor.get("FLeft");
        BLeft = hardwareMap.dcMotor.get("BLeft");
        Fright = hardwareMap.dcMotor.get("FRight");
        Bright = hardwareMap.dcMotor.get("BRight");
        hand = hardwareMap.get(Servo.class, "hand");
        claw = hardwareMap.get(Servo.class, "claw");
        RoClaw = hardwareMap.get(Servo.class, "RoClaw");
        SpecClaw = hardwareMap.get(Servo.class, "SpecClaw");
        arm = hardwareMap.get(Servo.class, "arm");
        outake = hardwareMap.get(Servo.class, "outake");
        Pick = hardwareMap.dcMotor.get("pick");
        Drop = hardwareMap.dcMotor.get("drop");
        touch=hardwareMap.get(TouchSensor.class,"touch");

//DriveTrain Motor directions
        Fright.setDirection(DcMotorSimple.Direction.REVERSE);
        Bright.setDirection(DcMotorSimple.Direction.REVERSE);
        BLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        FLeft.setDirection(DcMotorSimple.Direction.FORWARD);

        // Intake and outake motor
        Pick.setDirection(DcMotorSimple.Direction.FORWARD);
        Drop.setDirection(DcMotorSimple.Direction.FORWARD);

        //Servo positions
        RoClaw.setDirection(Servo.Direction.FORWARD);
        claw.setDirection(Servo.Direction.REVERSE);
        hand.setDirection(Servo.Direction.FORWARD);
        SpecClaw.setDirection(Servo.Direction.FORWARD);
        outake.setDirection(Servo.Direction.REVERSE);
        arm.setDirection(Servo.Direction.FORWARD);

        //Encoder STOPING and RESETING
        FLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Fright.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Bright.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);


        //Encoders for Drop and Pick slides
        Drop.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Pick.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

//Running DriveTrain Encoders
        FLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Fright.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Bright.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        //Running Drop and pick encoders
        Pick.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Drop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        //Servo creation group
        SpecClawSrvo = new peakFTCServo(SpecClaw, Servo.Direction.FORWARD, 0, 0.7, 0);
        ClawServo = new peakFTCServo(claw, Servo.Direction.REVERSE, 0.4, 0.8, 0.4);
        OutakeServo = new peakFTCServo(outake, Servo.Direction.REVERSE, 0.75, 0.2, 0.5);
        HandServo = new peakFTCServo(hand, Servo.Direction.FORWARD, 0.05, 0.68, 0.05);
        armServo = new peakFTCServo(arm, Servo.Direction.FORWARD, 0.65, 0.1, 0.65);

        runtime = new ElapsedTime();

        //Thread for dropper slide

    }


    private void setDriveTrainEncoder(double inch){
        double targetCount = inch*COUNTS_PER_INCH_5203_DriveTrain;
        int targetCountFL = FLeft.getCurrentPosition()+(int)targetCount;
        int targetCountFR = Fright.getCurrentPosition()+(int)targetCount;
        int targetCountBL = BLeft.getCurrentPosition()+(int)targetCount;
        int targetCountBR = Bright.getCurrentPosition()+(int)targetCount;

        FLeft.setTargetPosition(targetCountFL);
        Fright.setTargetPosition(targetCountFR);
        BLeft.setTargetPosition(targetCountBL);
        Bright.setTargetPosition(targetCountBR);

        FLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        Fright.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        Bright.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        BLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    }
    public int getFleftEncode(){
        return FLeft.getCurrentPosition();
    }
    public int getFRightEncode(){
        return Fright.getCurrentPosition();
    }
    public int getBleftEncode(){
        return BLeft.getCurrentPosition();
    }
    public int getBRightEncode(){
        return Bright.getCurrentPosition();
    }
    void stopDriveTrain(){
        FLeft.setPower(0);
        Fright.setPower(0);
        Bright.setPower(0);
        BLeft.setPower(0);
    }
private void setMovePower (double p1, double p2, double p3, double p4){
        FLeft.setPower(p1);
        Fright.setPower(p3);
        Bright.setPower(p4);
        BLeft.setPower(p2);

}
    public void moveForwardAndBackword(double inch, double pwr){

        setDriveTrainEncoder(inch);
        FLeft.setPower(pwr);
        Fright.setPower(pwr);
        Bright.setPower(pwr);
        BLeft.setPower(pwr);
        runtime.reset();
        while (FLeft.isBusy() && Fright.isBusy() && BLeft.isBusy() && Bright.isBusy() && runtime.seconds()<10) {
         /*   double FleftPwrFactor =  FLeft.getCurrentPosition()  ;
            double RleftPwrFactor =  BLeft.getCurrentPosition();
            double FrightPwrFactor = Fright.getCurrentPosition();
            double RrightPwrFactor = Bright.getCurrentPosition();

            double factor = Math.min(Math.min(FleftPwrFactor,RleftPwrFactor), Math.min(FrightPwrFactor,RrightPwrFactor));

            double pwr1 = (factor-FleftPwrFactor)/factor*100;
            double pwr2 = (factor-RleftPwrFactor)/factor*100;
            double pwr3 = (factor-FrightPwrFactor)/factor*100;
            double pwr4 = (factor-RrightPwrFactor)/factor*100;

            // correction factor of the macenum sheel
            pwr1 = pwr+ pwr1*pwr;
            pwr2 = pwr+ pwr2*pwr;
            pwr3 = pwr+ pwr3*pwr;
            pwr4 = pwr+ pwr4*pwr;

            setMovePower(pwr1,pwr2,pwr3, pwr4);*/


            telemetry.addData("bot position encode FL, FR, BL, BR","%d,%d,%d,%d",
                    getFleftEncode(),getFRightEncode(),getBleftEncode(),getBRightEncode());
            telemetry.update();
        }
       stopDriveTrain();

    }
    public void RotateLeftRight(double inch) {

        double targetCount = inch*COUNTS_PER_INCH_5203_DriveTrain;
        int targetCountFL = FLeft.getCurrentPosition()-(int)targetCount;
        int targetCountFR = Fright.getCurrentPosition()+(int)targetCount;
        int targetCountBL = BLeft.getCurrentPosition()-(int)targetCount;
        int targetCountBR = Bright.getCurrentPosition()+(int)targetCount;
        double pwr=0.5;
        if(inch<0){
            pwr= pwr *(-1);
        }

        FLeft.setTargetPosition(targetCountFL);
        Fright.setTargetPosition(targetCountFR);
        BLeft.setTargetPosition(targetCountBL);
        Bright.setTargetPosition(targetCountBR);

        FLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        Fright.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        Bright.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        BLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        FLeft.setPower(- pwr);
        Fright.setPower(pwr);
        BLeft.setPower(-pwr);
        Bright.setPower(pwr);
        runtime.reset();

        while (FLeft.isBusy() && Fright.isBusy() && BLeft.isBusy() && Bright.isBusy() && runtime.seconds()<4) {
      }
      stopDriveTrain();
    }
    public void SlideLeftAndRight(double inch) {

        double targetCount = inch*COUNTS_PER_INCH_5203;
        int targetCountFL = FLeft.getCurrentPosition()+(int)targetCount;
        int targetCountFR = Fright.getCurrentPosition()-(int)targetCount;
        int targetCountBL = BLeft.getCurrentPosition()-(int)targetCount;
        int targetCountBR = Bright.getCurrentPosition()+(int)targetCount;
        double pwr=.5;
        if(inch<0){
            pwr= pwr *(-1);
        }

        FLeft.setTargetPosition(targetCountFL);
        Fright.setTargetPosition(targetCountFR);
        BLeft.setTargetPosition(targetCountBL);
        Bright.setTargetPosition(targetCountBR);

        FLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        Fright.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        Bright.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        BLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        FLeft.setPower(- pwr);
        Fright.setPower(pwr);
        BLeft.setPower(-pwr);
        Bright.setPower(pwr);
        runtime.reset();
        while (FLeft.isBusy() && Fright.isBusy() && BLeft.isBusy() && Bright.isBusy() && runtime.seconds()<4) {
        }
        stopDriveTrain();

    }
    private void DropExtendHold(double inchs){
           runtime.reset();
            int timeout = 3;
            double pwr = 0;
            double TargetPosition = inchs * COUNTS_PER_INCH_5203_RS;
            int currentPosition = Drop.getCurrentPosition();
            int NewPosition = currentPosition + (int) TargetPosition;
            if (inchs > 0) {
                pwr = 1;
                timeout = 5;
                Drop.setTargetPosition(NewPosition);// move up/forward to given inches.
            } else if (inchs < 0) {
                pwr = -1;
                Drop.setTargetPosition(NewPosition); // go back to the starting position
            } else {
                pwr = -1;
                Drop.setTargetPosition(0); // go back to the starting position
            }
            Drop.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            Drop.setPower(pwr);
            while (Drop.isBusy() && runtime.seconds() < timeout) {
                Drop.setPower(pwr);
            }
            if(pwr>0) {
                Drop.setPower(0.001);
            }
            else{
                Drop.setPower(0);
            }
    }

    private void PickExtendHold(double inchs){
        runtime.reset();
        int timeout = 3;
        double pwr = 0;
        double TargetPosition = inchs * COUNTS_PER_INCH_5203_RS;
        int currentPosition = Pick.getCurrentPosition();
        int NewPosition = currentPosition + (int) TargetPosition;
        if (inchs > 0) {
            pwr = 1;
            timeout = 5;
            Pick.setTargetPosition(NewPosition);// move up/forward to given inches.
        } else if (inchs < 0) {
            pwr = -1;
            Pick.setTargetPosition(NewPosition); // go back to the starting position
        } else {
            pwr = -1;
            Pick.setTargetPosition(0); // go back to the starting position
        }
        Pick.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        Pick.setPower(pwr);
        while (Pick.isBusy() && runtime.seconds() < timeout) {
            Pick.setPower(pwr);
        }
        Pick.setPower(0);


    }
   public void DropExtendINCH(double Inches) {
       DropExtendHold(Inches);
    }
    public void PickExtendINCH(double Inches) {
        PickExtendHold(Inches);
    }
    public void PickUpSampleToScore(){
        PickExtendINCH(13.5);
        HandServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_CLOSE);
        runtime.reset();
        while (runtime.milliseconds()<500);
        ClawServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_OPEN);
    }
    public void DepositTheSample(){
        runtime.reset();
        ClawServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_CLOSE);
        while (runtime.milliseconds()<25);
        HandServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_OPEN);
        runtime.reset();
        while (runtime.milliseconds()<500);
        PickExtendINCH(-13.5);
        runtime.reset();
        while (runtime.milliseconds()<200);
        OutakeServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_CLOSE);
        runtime.reset();
        while (runtime.milliseconds()<200);
        ClawServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_OPEN);
        armServo.setPosition(peakFTCServo.SERVO_POSITION.POSITION_CLOSE);
        DropExtendINCH(27);

    }
    public void ParkFromSubmersible(){
        moveForwardAndBackword( 65,0.5);
        runtime.reset();
        while (runtime.milliseconds()<200);
        RotateLeftRight(26.4);
        runtime.reset();
        while (runtime.milliseconds()<200);
        moveForwardAndBackword(15,0.5);
        runtime.reset();
        while (runtime.milliseconds()<200);
        arm.setPosition(0.3);
    }
    public void ParkFromScoreZone(){
        RotateLeftRight(-6); // rotate left to get stright
        moveForwardAndBackword( 24,0.5); // move forward to get parallel to the parking jon

        RotateLeftRight(-6);

        moveForwardAndBackword(-15,0.5);
        runtime.reset();
        while (runtime.milliseconds()<200);
        arm.setPosition(0.3);
    }




}



//class
