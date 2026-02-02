package org.firstinspires.ftc.teamcode.subsystems;
import android.graphics.Point;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Vector2d;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Vector;

@Config
public class shooter {
    private Servo latchServo,rampServo,turretServo;
    private DcMotorEx shooter1,shooter2;
    private GoBildaPinpointDriver odometry;
    private Point redGoalPoint = new Point(66,66);

    private Vector2d blueGoalPoint = new Vector2d(-66,66);
    private double scoreHeight = 26;
    private double scoreAngle = Math.toRadians(-30);
    private double PTPradius = 5;
    public static double speed = 1400;

    public void init(HardwareMap hwm, boolean isBlue){

        shooter1 = (DcMotorEx) hwm.dcMotor.get("shooter1");
        shooter2 = (DcMotorEx) hwm.dcMotor.get("shooter2");

        turretServo = hwm.servo.get("turretServo");
        latchServo = hwm.servo.get("latchServo");
        rampServo = hwm.servo.get("rampServo");

        odometry = hwm.get(GoBildaPinpointDriver.class,"odometry");
        odometry.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        odometry.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        //switch if needed, x should increase forward and y should increase left
        odometry.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odometry.resetPosAndIMU();  

        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter1.setDirection(DcMotor.Direction.REVERSE);

        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        latchServo.setPosition(.26);
        rampServo.setPosition(.01);

        shooter1.setVelocity(1400);
        shooter2.setVelocity(1400);

    }

    public void fire(){
        ElapsedTime timer = new ElapsedTime();
        timer.reset();
        while(timer.seconds() < 1.25) {
            latchServo.setPosition(.49);
        }
            latchServo.setPosition(.26);
        }

        public void fireAdamshot(double distance){
        //constants
            odometry.update();
            Pose2D pose = odometry.getPosition(); //normalized heading, -180 to
            turretServo.setPosition(pose.getHeading(AngleUnit.DEGREES)/360 + .5);

            double robotToGoalVector = getMagnitude(pose,blueGoalPoint,DistanceUnit.INCH);
            double g = 386.088; //why tf did nathan do 32.174 * 12
            double x = robotToGoalVector - PTPradius;
            double y = scoreHeight;
            double a = scoreAngle;

            //review these
            double hoodAngle = clamp(Math.atan(2 * y/x - Math.tan(a)),0,1);
            double flywheelSpeed = Math.sqrt(g * x * x / (2 * Math.pow(Math.cos(hoodAngle),2) * (x* Math.tan(hoodAngle)-y)));

            Vector2d velocityVector = new Vector2d(odometry.getVelX(DistanceUnit.INCH),odometry.getVelY(DistanceUnit.INCH));

            shooter1.setVelocity(5*distance*distance + 3 * distance + 120);
            shooter2.setVelocity(5*distance*distance + 3 * distance + 120);
            rampServo.setPosition(.0395 * distance * distance + distance * .3 + .24);

        }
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
    public double getMagnitude(Pose2D robotPose, Vector2d goal,DistanceUnit unit){
        return Math.sqrt(
                Math.pow(goal.x-robotPose.getX(unit),2)
                + Math.pow(goal.y-robotPose.getY(unit),2)
        );
  }
    public void regressionShot(double distance){
        odometry.update();
        shooter1.setVelocity(5*distance*distance + 3 * distance + 120);
        shooter2.setVelocity(5*distance*distance + 3 * distance + 120);
        rampServo.setPosition(.0395 * distance * distance + distance * .3 + .24);
        odometry.getVelX(DistanceUnit.MM);
        odometry.getVelY(DistanceUnit.MM);
        Pose2D pose = odometry.getPosition(); //normalized heading, -180 to 180

        turretServo.setPosition(pose.getHeading(AngleUnit.DEGREES)/360 + .5);

    }


}

//use this.alliancecolor = blue;
