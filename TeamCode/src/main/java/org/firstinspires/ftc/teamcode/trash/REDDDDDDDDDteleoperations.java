//package org.firstinspires.ftc.teamcode.opModes.teleop;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import org.firstinspires.ftc.teamcode.subsystems.shooter;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.Gamepad;
//import com.qualcomm.robotcore.hardware.Servo;
//
//import org.firstinspires.ftc.teamcode.subsystems.drivetrain;
//
//@TeleOp(name = "BlueOp")
//
//public class REDDDDDDDDDteleoperations extends LinearOpMode {
//    public Gamepad currentGamepad1 = new Gamepad();
//    public Gamepad previousGamepad1 = new Gamepad();
//    private Servo turretServo;
//    DcMotor intake;
//    drivetrain drive = new drivetrain();
//    shooter shooter = new shooter();
//
//    @Override
//
//    public void runOpMode() throws InterruptedException {
//
//        waitForStart();
//        drive.init(hardwareMap);
//        shooter.init(hardwareMap,true);
//        intake = hardwareMap.dcMotor.get("intake");
//        shooter.setRPM(1400);
//        turretServo = hardwareMap.servo.get("turretServo");
//
//        while (opModeIsActive()) {
//
//            turretServo.setPosition(.31);
//            previousGamepad1.copy(currentGamepad1);
//            currentGamepad1.copy(gamepad1);
//
//            drive.move(gamepad1);
//            intake.setPower(gamepad1.left_bumper ? 1 : gamepad1.square ? -1 : .22);
//
//            if(!previousGamepad1.right_bumper && currentGamepad1.right_bumper){
//                shooter.fire();
//            }
//            telemetry.addData("turret Servo",turretServo.getPosition());
//            telemetry.addData("work",previousGamepad1.right_bumper && currentGamepad1.right_bumper);
//            telemetry.update();
//        }
//    }
//
//
//
//}