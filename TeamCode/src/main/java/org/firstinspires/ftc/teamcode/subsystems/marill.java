package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class marill {
    public double hoodServoToDegrees(double servoPos){
        return (64.7482014388 * servoPos) + 61.1501585;
    }
    public double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
    public double toRadians(double degrees){
        return Math.PI/180 * degrees;
    }
    public double flywheelVelocityToTicks(double velocity){
        return velocity * 69;
    }
    public double getMagnitude(Pose2D robotPose, Vector2d goal, DistanceUnit unit){
        return Math.sqrt(
                Math.pow(goal.x-robotPose.getX(unit),2)
                        + Math.pow(goal.y-robotPose.getY(unit),2)
        );
    }
}
