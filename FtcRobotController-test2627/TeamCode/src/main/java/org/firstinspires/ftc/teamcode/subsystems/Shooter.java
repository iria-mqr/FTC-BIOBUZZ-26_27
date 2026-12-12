package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.Debouncer;
import org.firstinspires.ftc.teamcode.util.Constants.Alliance;
public class Shooter {
    private DcMotorEx shooter;
    //public Servo rotorL, rotorR;

    private double velocity = 1500;
    private boolean shooting;
    private Debouncer shooterDebouncer;



    public Shooter(HardwareMap hardwareMap){
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        /*rotorL = hardwareMap.get(Servo.class,"rotorL");
        rotorR = hardwareMap.get(Servo.class,"rotorR");
         */

        shooterDebouncer = new Debouncer(200);
    }

    public void pruebaTeleOp(Gamepad gamepad, Telemetry telemetry){


        if(gamepad.right_trigger > 0.9){
            shooter.setVelocity(velocity);
        }else{
            shooter.setVelocity(0);
        }


        if(gamepad.dpad_right){
            velocity += 20;
        }else if(gamepad.dpad_left){
            velocity -= 20;
        }

        telemetry.addData("shooter velocity", velocity);
    }

    public void aim(Pose robotPose, Alliance alliance){
        int x = (alliance == Alliance.RED)? 57 : 84;
        int y = (robotPose.y()<72)? 57 :84;

        double rawAngle = Math.hypot(x - robotPose.x(), y - robotPose.y());
        rawAngle = (90 - rawAngle);
        double targetAngle = rawAngle - robotPose.heading();


        double pos = 0.00405*targetAngle + 0.5;

        if(pos >= 0 && pos <= 1){
            setPosRotor(pos);
        }
    }
    public void setPosRotor(double pos){
        //rotorL.setPosition(pos);
        //rotorR.setPosition(pos);
    }
}
