package org.firstinspires.ftc.teamcode.opModes.auto;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
@Config
@Autonomous(name="Drive")
public class Drive extends LinearOpMode {
    public static int flywheelSpeed;
    private DcMotorEx rightFront, rightBack, leftFront, leftBack,shooterL,shooterR,intake,indexer;
    @Override
    public void runOpMode() throws InterruptedException {

        shooterL = (DcMotorEx) hardwareMap.dcMotor.get("shooterL");
        shooterR = (DcMotorEx) hardwareMap.dcMotor.get("shooterL");

        leftFront = (DcMotorEx) hardwareMap.dcMotor.get("leftFront");
        rightFront = (DcMotorEx) hardwareMap.dcMotor.get("rightFront");
        leftBack = (DcMotorEx)  hardwareMap.dcMotor.get("leftBack");
        rightBack = (DcMotorEx)  hardwareMap.dcMotor.get("rightBack");


        shooterL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        indexer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooterL.setDirection(DcMotorSimple.Direction.REVERSE);


        waitForStart();


        if (opModeIsActive()) {

            shooterL.setVelocity(flywheelSpeed);
            shooterR.setVelocity(flywheelSpeed);
            sleep(3000);

            leftFront.setPower(.3);
            rightFront.setPower(.3);
            leftBack.setPower(.3);
            rightBack.setPower(.3);

            sleep(1000);


            leftFront.setPower(0);
            rightFront.setPower(0);
            leftBack.setPower(0);
            rightBack.setPower(0);

            sleep(1000);

            intake.setPower(1);
            indexer.setPower(1);

            sleep(3000);

            leftFront.setPower(-.3);
            rightFront.setPower(-.3);
            leftBack.setPower(.3);
            rightBack.setPower(.3);

            sleep(1500);
        }
    }
}
