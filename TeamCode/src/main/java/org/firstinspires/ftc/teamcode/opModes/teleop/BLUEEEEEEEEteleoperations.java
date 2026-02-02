package org.firstinspires.ftc.teamcode.opModes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.shooter;

@TeleOp(name = "BLUEEEEEEEEteleoperations")

public class BLUEEEEEEEEteleoperations extends LinearOpMode {
    public Gamepad currentGamepad1 = new Gamepad();
    public Gamepad previousGamepad1 = new Gamepad();
    drivetrain drive = new drivetrain();
    shooter shooter = new shooter();

    @Override

    public void runOpMode() throws InterruptedException {

        waitForStart();
        drive.init(hardwareMap);
        shooter.init(hardwareMap,true);

//        shooter.setShooter(1400);
        while (opModeIsActive()) {

//            turretServo.setPosition(.31);
            previousGamepad1.copy(currentGamepad1);
            currentGamepad1.copy(gamepad1);

            drive.move(gamepad1);
//            intake.setPower(gamepad1.left_bumper ? 1 : gamepad1.square ? -1 : .22);

            if(!previousGamepad1.right_bumper && currentGamepad1.right_bumper){
                shooter.fire();
            }
            telemetry.addData("work",previousGamepad1.right_bumper && currentGamepad1.right_bumper);
            telemetry.update();
        }
    }



}