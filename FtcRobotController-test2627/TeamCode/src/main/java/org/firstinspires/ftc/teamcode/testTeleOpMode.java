package org.firstinspires.ftc.teamcode;



import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.teamcode.autoPark.AStarPlanner;
import org.firstinspires.ftc.teamcode.autoPark.BioBuzzField;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.SimpleDriveTrain;
import org.firstinspires.ftc.teamcode.util.GlobalConstants;

import java.util.List;

@TeleOp
public class testTeleOpMode extends OpMode {
    SimpleDriveTrain driveTrain;
    Intake intake;
    Shooter shooter;

    @Override
    public void init() {
        List<AStarPlanner.Rectangle> obstacles =
                BioBuzzField.getObstacles();

        AStarPlanner planner = new AStarPlanner(obstacles);

        PoseFactory p = PoseFactory.degrees();

        Pose initialPose = p.of(134, 134, 0);

        driveTrain = new SimpleDriveTrain(
                hardwareMap,
                planner,
                GlobalConstants.Alliance.BLUE,
                initialPose
        );
        //intake = new Intake(hardwareMap);
        //shooter = new Shooter(hardwareMap);
    }

    @Override
    public void start(){
        gamepad1.rumble(20);
        gamepad2.rumble(20);
    }


    @Override
    public void loop() {
        driveTrain.TeleOp(gamepad1, telemetry);
        //intake.pruebaTeleOp(gamepad1, telemetry);
        //shooter.pruebaTeleOp(gamepad1,telemetry);

        telemetry.update();
    }

}
