
package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.autoPark.AStarPlanner;
import org.firstinspires.ftc.teamcode.autoPark.BioBuzzField;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.SimpleDriveTrain;
import org.firstinspires.ftc.teamcode.util.GlobalConstants;

import java.util.List;

@TeleOp(name = "Test TeleOp", group = "Test")

public class testTeleOpMode extends OpMode {

    private SimpleDriveTrain driveTrain;
    private Intake intake;
    private Shooter shooter;

    @Override
    public void init() {

        // Obtener obstáculos del campo
        List<AStarPlanner.Rectangle> obstacles =
                BioBuzzField.getObstacles();

        // Crear el planificador A*
        AStarPlanner planner = new AStarPlanner(obstacles);

        // Configurar posición inicial
        PoseFactory p = PoseFactory.degrees();

        Pose initialPose = p.of(134, 134, 0);

        // Crear drivetrain con PedroPathing y navegación A*
        driveTrain = new SimpleDriveTrain(
                hardwareMap,
                planner,
                GlobalConstants.Alliance.BLUE,
                initialPose
        );

        telemetry.addLine("Robot inicializado");
        telemetry.addLine("Pulsa A para ir a Home");
        telemetry.update();
    }

    @Override
    public void start() {
        gamepad1.rumble(20);
        gamepad2.rumble(20);
    }

    @Override
    public void loop() {

        // Control manual y navegación automática
        driveTrain.TeleOp(gamepad1, telemetry);

        // Otros subsistemas
        // intake.pruebaTeleOp(gamepad1, telemetry);
        // shooter.pruebaTeleOp(gamepad1, telemetry);

        telemetry.update();
    }
}
