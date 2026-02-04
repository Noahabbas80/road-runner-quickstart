package org.firstinspires.ftc.teamcode.utils;

import android.graphics.Point;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class var {
    public static Pose2D END_AUTO_POSITION = new Pose2D(DistanceUnit.INCH,0,0, AngleUnit.DEGREES,0);
    public static Point redGoalPoint = new Point(66,66);
    public static Vector2d blueGoalPoint = new Vector2d(-66,66);
    public static double scoreHeight = 26;
    public static double scoreAngle = Math.toRadians(-30);
    public static double PTPradius = 5;
    public static Vector2d botOffset = new Vector2d(16.7717/2,15.3543/2);
    public static Pose2d startPos = new Pose2d(-24-botOffset.x,-24+botOffset.y,Math.toRadians(90));
    public static Vector2d firePos = new Vector2d(-24-botOffset.x,-24+botOffset.y);
}
