package org.firstinspires.ftc.teamcode.opModes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.SwerveDrive;

public class swerveTeleop extends LinearOpMode {

    public void runOpMode() throws InterruptedException {

        while (opModeIsActive()) {
            SwerveDrive swerve = new SwerveDrive(telemetry, hardwareMap, telemetry);
        }   
    }
}