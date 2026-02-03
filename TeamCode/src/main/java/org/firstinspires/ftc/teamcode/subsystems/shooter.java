package org.firstinspires.ftc.teamcode.subsystems;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.utils.marill;
import org.firstinspires.ftc.teamcode.utils.var;

@Config
public class shooter {
    private Servo latchServo,rampServo,turretServo;
    private DcMotorEx shooter1,shooter2;
    private GoBildaPinpointDriver odometry;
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
        //make this a thread?
        }
        public void alignAdamshot(){

            odometry.update();
            Pose2D pose = odometry.getPosition(); //normalized heading, -180 to
            turretServo.setPosition(pose.getHeading(AngleUnit.DEGREES)/360 + .5);

            double robotToGoalDistance = marill.getDistance(pose.getX(DistanceUnit.INCH),pose.getY(DistanceUnit.INCH),var.blueGoalPoint.x,var.blueGoalPoint.y);

            double g = 386.088; //why tf did nathan do 32.174 * 12
            double x = robotToGoalDistance - var.PTPradius;
            double y = var.scoreHeight;
            double a = var.scoreAngle;

            //review these

            double hoodAngle = marill.clamp(Math.atan(2 * y/x - Math.tan(a)),0,1);
            double flywheelSpeed = Math.sqrt(g * x * x / (2 * Math.pow(Math.cos(hoodAngle),2) * (x* Math.tan(hoodAngle)-y)));

            double coordinateTheta = marill.findTheta(odometry.getVelX(DistanceUnit.INCH),odometry.getVelY(DistanceUnit.INCH)) - marill.findTheta(pose.getX(DistanceUnit.INCH),pose.getY(DistanceUnit.INCH));
            double parallelComponent = -Math.cos(coordinateTheta) * marill.getDistance(odometry.getVelX(DistanceUnit.INCH),odometry.getVelY(DistanceUnit.INCH),0,0);
            double perpendicularComponent = Math.sin(coordinateTheta) * marill.getDistance(odometry.getVelX(DistanceUnit.INCH),odometry.getVelY(DistanceUnit.INCH),0,0);

            double vz = flywheelSpeed * Math.sin(hoodAngle);
            double time = x / (flywheelSpeed * Math.cos(hoodAngle));
            double ivr = x / time + parallelComponent;
            double nvr = Math.sqrt(ivr * ivr + perpendicularComponent * perpendicularComponent);
            double ndr = nvr * time;

            hoodAngle = marill.clamp(Math.atan(vz/nvr),0,1);
            flywheelSpeed = Math.sqrt(g * ndr * ndr / (2 * Math.pow(Math.cos(hoodAngle),2) * (ndr * Math.tan(hoodAngle) - y)));

            double turretVelOffset = Math.atan(perpendicularComponent/ivr);
            double turretAngle = Math.toDegrees(pose.getHeading(AngleUnit.DEGREES) - marill.findTheta(pose.getX(DistanceUnit.INCH),pose.getY(DistanceUnit.INCH)));
            turretServo.setPosition(turretAngle > 180 ? turretAngle - 360 : turretAngle);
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
