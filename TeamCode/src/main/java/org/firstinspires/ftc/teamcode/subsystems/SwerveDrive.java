package org.firstinspires.ftc.teamcode.subsystems;


import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.PIDcontroller;

public class SwerveDrive {
    public DcMotorEx p1m1,p1m2,p2m1,p2m2,p3m1,p3m2;
    public AnalogInput pod1encoder,pod2encoder,pod3encoder;
    public IMU imu;
    double heading;
    private final swerveKinematics swavemath = new swerveKinematics();
    double mod1reference = 0;
    double mod2reference = 0;
    double mod3reference = 0;
    double module1Adjust = -10, module2Adjust = -10, module3Adjust = -45;
    boolean eff = true;
     final private Telemetry telemetry;
    GoBildaPinpointDriver pinpoint;
    private final PIDcontroller mod1PID = new PIDcontroller(0.1,0.002,3,1, 0.5);
    private final PIDcontroller mod2PID = new PIDcontroller(0.1,0.002,2,0.5, 0.5);
    private final PIDcontroller mod3PID = new PIDcontroller(0.1,0.002,1,0.5, 0.75);
    public SwerveDrive(Telemetry telemetry, HardwareMap hardwareMap, Telemetry telemetry1){
        p1m1 = (DcMotorEx) hardwareMap.dcMotor.get("p1m1");
        p1m2 = (DcMotorEx) hardwareMap.dcMotor.get("p1m2");
        p2m1 = (DcMotorEx) hardwareMap.dcMotor.get("p2m1");
        p2m2 = (DcMotorEx) hardwareMap.dcMotor.get("p2m2");
        p3m1 = (DcMotorEx) hardwareMap.dcMotor.get("p3m1");
        p3m2 = (DcMotorEx) hardwareMap.dcMotor.get("p3m2");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.resetPosAndIMU();
        pod1encoder = hardwareMap.get(AnalogInput.class, "pod1encoder");
        pod2encoder = hardwareMap.get(AnalogInput.class, "pod2encoder");
        pod3encoder = hardwareMap.get(AnalogInput.class, "pod3encoder");
        this.telemetry = telemetry1;
    }

    public void drive(double x, double y, double rot){

        double P1angle = (pod1encoder.getVoltage() / 3.3) * 360;
        double P2angle = (pod2encoder.getVoltage() / 3.3) * 360;
        double P3angle = (pod3encoder.getVoltage() / 3.3) * 360;

        Pose2D pose = pinpoint.getPosition();
        double heading = pose.getHeading(AngleUnit.DEGREES);

        double[] output = swavemath.calculate(y,-x,-rot,heading,true);
        double mod1power = output[0];
        double mod3power = output[1];
        double mod2power = output[2];

        if (y != 0 || x != 0 || rot != 0){
            mod1reference = output[3];
            mod3reference = output[5];
            mod2reference = output[4];
        }

        P3angle -= module3Adjust;
        P2angle -= module2Adjust;
        P1angle -= module1Adjust;

        P3angle = mathsOperations.angleWrap(P3angle);
        P2angle = mathsOperations.angleWrap(P2angle);
        P1angle = mathsOperations.angleWrap(P1angle);

        mod1reference = mathsOperations.angleWrap(mod1reference);
        mod2reference = mathsOperations.angleWrap(mod2reference);
        mod3reference = mathsOperations.angleWrap(mod3reference);

        double[] mod1efvalues = mathsOperations.efficientTurn(mod1reference,P1angle,mod1power);

        double[] mod2efvalues = mathsOperations.efficientTurn(mod2reference,P2angle,mod2power);

        double[] mod3efvalues = mathsOperations.efficientTurn(mod3reference,P3angle,mod3power);

        if (eff) {
            mod1reference=mod1efvalues[0];
            mod1power=mod1efvalues[1];
            mod2reference=mod2efvalues[0];
            mod2power=mod2efvalues[1];
            mod3reference=mod3efvalues[0];
            mod3power=mod3efvalues[1];
        }

        double[] mod1values = mathsOperations.diffyConvert(mod1PID.pidOut(AngleUnit.normalizeDegrees(mod1reference-P1angle)),-mod1power);
        p1m1.setPower(mod1values[0]);
        p1m2.setPower(mod1values[1]);
        double[] mod2values = mathsOperations.diffyConvert(-mod2PID.pidOut(AngleUnit.normalizeDegrees(mod2reference-P2angle)),mod2power);
        p2m1.setPower(mod2values[0]);
        p2m2.setPower(mod2values[1]);
        double[] mod3values = mathsOperations.diffyConvert(-mod3PID.pidOut(AngleUnit.normalizeDegrees(mod3reference-P3angle)),mod3power);
        p3m1.setPower(mod3values[0]);
        p3m2.setPower(mod3values[1]);

        telemetry.addData("mod1reference",mod1reference);
        telemetry.addData("mod2reference",mod2reference);
        telemetry.addData("mod3reference",mod3reference);

        telemetry.addData("Module 1 heading",P1angle);
        telemetry.addData("Module 2 heading",P2angle);
        telemetry.addData("Module 3 heading",P3angle);
    }


}