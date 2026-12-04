package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.util.Debouncer;

public class SimpleDriveTrain {
    //variables
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private double drive = 0;
    private double strafe = 0;
    private double rotate = 0;
    private IMU imu;
    private  double yawAngle;
    private Debouncer resetDebouncer;


    public SimpleDriveTrain(HardwareMap hardwareMap){
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        ));
        imu.initialize(parameters);
        resetDebouncer = new Debouncer(200);
    }


    public void TeleOp(Gamepad gamepad, Telemetry telemetry){
        if(gamepad.options && resetDebouncer.isReady()){
            imu.resetYaw();
        }

        yawAngle = -(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));

        drive = -gamepad.left_stick_y;
        strafe = -gamepad.left_stick_x;
        rotate = -gamepad.right_stick_x;

        double adjustedDrive = drive * Math.cos(Math.toRadians(yawAngle)) - strafe * Math.sin(Math.toRadians(yawAngle));
        double adjustedStrafe = drive * Math.sin(Math.toRadians(yawAngle)) + strafe * Math.cos(Math.toRadians(yawAngle));

        double frontLeftPower = (adjustedDrive + adjustedStrafe - rotate);
        double frontRightPower = (adjustedDrive - adjustedStrafe + rotate);
        double backLeftPower = (adjustedDrive - adjustedStrafe - rotate);
        double backRightPower = (adjustedDrive + adjustedStrafe + rotate);

        double maxPower = Math.max(1.0, Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
        ));

        frontLeftPower /= maxPower;
        frontRightPower /= maxPower;
        backLeftPower /= maxPower;
        backRightPower /= maxPower;

        //Power
        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);

        telemetry.addData("yaw",yawAngle);
        telemetry.addData("Joystick rotate", gamepad.right_stick_x);
    }

}