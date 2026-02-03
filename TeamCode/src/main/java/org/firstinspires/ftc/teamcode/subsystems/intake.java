package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class intake {
    private CRServo noahServo,yanServo,abdulServo,gabeServo;
    CRServo[] intake = new CRServo[4];

    public void init(HardwareMap hwm){
        //remember to stagger these ports
        intake[0] = hwm.crservo.get("noahServo");
        intake[1] = hwm.crservo.get("yanServo");
        intake[2] = hwm.crservo.get("abdulServo");
        intake[3] = hwm.crservo.get("gabeServo");

//        intake[0].setDirection(CRServo.Direction.REVERSE);
    }
    public void runIntake(double input){
        for (CRServo servo : intake) {
            servo.setPower(input);
        }
    }
    public void testServos(Gamepad gamepad){
        intake[0].setPower(gamepad.dpad_up ? 1 : 0);
        intake[1].setPower(gamepad.dpad_left ? 1 : 0);
        intake[2].setPower(gamepad.dpad_right ? 1 : 0);
        intake[3].setPower(gamepad.dpad_down ? 1 : 0);
    }
}
