package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class ParkTest extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose parkRed = poseFactory.of(9, 95, 180);
    private final Pose parkBlue = poseFactory.of(135, 49, 0);
    private final Pose underRed = poseFactory.of(28, 23, 180);
    private final Pose underBlue = poseFactory.of(108, 23, 180);
    private final Pose middleOne = poseFactory.of(72, 72, 180);
    private final Pose middleRed = poseFactory.of(72, 110, 180);
    private final Pose middleBlue = poseFactory.of(72, 34, 0);

    // Autonomous routine

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.update();

        waitForStart();

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        if (follower.pose().x() > 13 && follower.pose().x() < 38) {
            Paths.line(follower.pose(), parkRed).constant(parkRed);
        }
        if (follower.pose().x() <= 13 && follower.pose().y() < 40) {
            Paths.line(follower.pose(), underRed).constant(underRed);
            Paths.line(underRed, parkRed).constant(parkRed);
        }
        if (follower.pose().x() >= 38 && follower.pose().y() > 120){
            Paths.line(follower.pose(), parkRed).constant(parkRed);
        }
        if (follower.pose().x() >= 38){
            // POR COMPLETAR, añadiendo más poses, etc etc
        }
    }
}
