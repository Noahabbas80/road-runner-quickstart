package org.firstinspires.ftc.teamcode.utils;

public class marill {

    public static double hoodServoToDegrees(double servoPos){
        return (64.7482014388 * servoPos) + 61.1501585;
    }
    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
    public static double toRadians(double degrees){
        return Math.PI/180 * degrees;
    }
    public static double flywheelVelocityToTicks(double velocity){
        return velocity * 69;
    }
    public static double findTheta(double x, double y){
        double value = Math.atan2(y,x)*(180/Math.PI);
        return ((value < 0) ? value + 360 : value);
    }

    public static double getDistance(double x1, double y1, double x2, double y2 ){
        return Math.sqrt(Math.pow(x1-y1,2) + Math.pow(x1-y1,2));
    }
}
