package org.firstinspires.ftc.teamcode.opModes.auto;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.shooter;
import org.firstinspires.ftc.teamcode.utils.var;
@Autonomous(name="_67MODEACTIVATE")
public class _67MODEACTIVATE extends LinearOpMode {

    public void runOpMode() throws InterruptedException {
        Vector2d botOffset = var.botOffset;
        Pose2d startPos = var.startPos;
        Vector2d firePos = var.firePos;
        shooter shooter = new shooter();
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPos);
        class fire implements Action {
            ElapsedTime timer;
            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                shooter.fire();
                new SleepAction(1);
                return false;
            }
        }
        class align implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                shooter.alignAdamshot();
                return true;
            }
        }


        waitForStart();

        TrajectoryActionBuilder collectFront = drive.actionBuilder(startPos)
                .setTangent(Math.toRadians(-30))
                .splineToConstantHeading(new Vector2d(-12,24-botOffset.y), Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(-12,63-botOffset.y), Math.toRadians(90));


        TrajectoryActionBuilder frontToFire = drive.actionBuilder(startPos)
                .setTangent(Math.toRadians(270))
                .splineToConstantHeading(firePos, Math.toRadians(270));

        Action fire = new fire();
        Action align = new align();

        Actions.runBlocking(
                new ParallelAction(
                        new SequentialAction(
                        new ParallelAction(
                                collectFront.build(),
                                new SequentialAction(
                                        new SleepAction(1.75),
                                        fire
                                )
                        ),
                                frontToFire.build(),
                                fire
                        ),
                        align
                )
        );

    }
}
