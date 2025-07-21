package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

public class peakFTCServo {
    private Servo servoMotor;
    private double opPosition;
    private double clPosition;
    private double rstPosition;
    private  Servo.Direction direction;

    enum SERVO_POSITION{
        POSITION_REST,
        POSITION_OPEN,
        POSITION_CLOSE


    }
    public peakFTCServo(Servo servo, Servo.Direction dir ,double openPosition, double closePosition, double resetPosition){

        servoMotor = servo;
        opPosition = openPosition;
        clPosition = closePosition;
        rstPosition = resetPosition;
        direction=dir;
        setPosition(SERVO_POSITION.POSITION_REST);
        setDirection(dir);
    }

    public void setPosition(SERVO_POSITION position){
        if(position == SERVO_POSITION.POSITION_REST){
        servoMotor.setPosition(rstPosition);
        }
        else if(position == SERVO_POSITION.POSITION_OPEN){
            servoMotor.setPosition(opPosition);
        }
        else if(position == SERVO_POSITION.POSITION_CLOSE){
            servoMotor.setPosition(clPosition);
        }

    }
    public void setDirection(Servo.Direction dir){
        servoMotor.setDirection(dir);
    }
   public void setPosition(double position) {
        servoMotor.setPosition(position);

    }


}
