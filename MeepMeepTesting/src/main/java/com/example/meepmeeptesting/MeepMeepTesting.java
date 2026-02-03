package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

public class MeepMeepTesting {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(600);

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15.3543)
                .build();
        Vector2d botOffset = new Vector2d(16.7717/2,15.3543/2);
        Pose2d startPos = new Pose2d(-72+botOffset.x,48-botOffset.y,Math.toRadians(90));
        Vector2d firePos = new Vector2d(-24+botOffset.x,24-botOffset.y);

        myBot.runAction(myBot.getDrive().actionBuilder(startPos)
//                .strafeTo(new Vector2d(-12,24-botOffset.y))
//                .strafeTo(new Vector2d(-12,65-botOffset.y))
                .setTangent(Math.toRadians(-30))
                .splineToConstantHeading(new Vector2d(-12,24-botOffset.y), Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(-12,65-botOffset.y), Math.toRadians(90))
//                .setTangent(Math.toRadians(280))
                .setTangent(Math.toRadians(270))
                .splineToConstantHeading(firePos, Math.toRadians(270))
                .setTangent(Math.toRadians(15))
                .splineToConstantHeading(new Vector2d(12,48-botOffset.y), Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(12,65-botOffset.y), Math.toRadians(90))
                        .setTangent(Math.toRadians(270))
                .splineToConstantHeading(new Vector2d(0,50), Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(0,55), Math.toRadians(90))
                .setTangent(180)
                .splineToConstantHeading(firePos, Math.toRadians(225))
                .setTangent(Math.toRadians(10))
                .splineToConstantHeading(new Vector2d(36,48-botOffset.y), Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(36,65-botOffset.y), Math.toRadians(90))
                .setTangent(180)
                .splineToConstantHeading(firePos, Math.toRadians(225))
                .setTangent(0)
                .splineToLinearHeading(new Pose2d(50-botOffset.x,72-botOffset.y,Math.toRadians(0)),Math.toRadians(0))
                .strafeTo(new Vector2d(72-botOffset.x,72-botOffset.y))
                .setTangent(Math.toRadians(195))
                 .splineToLinearHeading(new Pose2d(firePos,Math.toRadians(90)),Math.toRadians(180))
                .strafeTo(new Vector2d(0,45))
                .build());

        meepMeep.setBackground(MeepMeep.Background.FIELD_DECODE_JUICE_DARK)
                .setDarkMode(false)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}