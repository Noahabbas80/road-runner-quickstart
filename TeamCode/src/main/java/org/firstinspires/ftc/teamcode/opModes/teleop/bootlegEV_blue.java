package org.firstinspires.ftc.teamcode.opModes.teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter;

import java.util.List;

@TeleOp(name = "BLUEEEEEEEEteleoperations")

public class bootlegEV_blue extends LinearOpMode {
    public Gamepad currentGamepad1 = new Gamepad();
    public Gamepad previousGamepad1 = new Gamepad();
    drivetrain drive = new drivetrain();
    shooter shooter = new shooter();
    intake intake = new intake();


    @Override

    public void runOpMode() throws InterruptedException {
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            //try manual later
        }

        drive.init(hardwareMap);
        shooter.init(hardwareMap,true);
        intake.init(hardwareMap);

        waitForStart();

        ElapsedTime elapsedtime = new ElapsedTime();
        elapsedtime.reset();
        while (opModeIsActive()) {
            previousGamepad1.copy(currentGamepad1);
            currentGamepad1.copy(gamepad1);

            drive.move(gamepad1);
            intake.runIntake(gamepad1.right_bumper ? 1 : 0);
            shooter.alignAdamshot();

            if(!previousGamepad1.right_bumper && currentGamepad1.right_bumper){
                shooter.fire();
            }
            telemetry.update();
            telemetry.addData("Loop Times", elapsedtime.milliseconds());
            elapsedtime.reset();
        }
    }



}