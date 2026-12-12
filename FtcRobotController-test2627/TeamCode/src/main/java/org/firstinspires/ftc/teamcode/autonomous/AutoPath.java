package org.firstinspires.ftc.teamcode.autonomous;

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
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Constants.Alliance;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;
    public Intake intake;
    public Shooter shooter;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(86.571, 133.9961, 270);
    private final Pose startingShoot = poseFactory.of(84.4807, 113.6881, 270);
    private final Pose takeFlowerLeft = poseFactory.of(127, 94.3589, 0);
    private final Pose takeFlowerLeftSegment1Start = poseFactory.of(127, 94.3589, 270);
    private final Pose takeFlowerLeftSegment1End = poseFactory.of(127, 94.3589, -45);
    private final Pose takeFlowerLeftSegment3Start = poseFactory.of(127, 94.3589, -24.1432);
    private final Pose takeFlowerLeftSegment3End = poseFactory.of(127, 94.3589, 0);
    private final Pose takeFlowerLeftSegment4Heading = poseFactory.of(127, 94.3589, 0);
    private final Pose shootBack = poseFactory.of(94.4721, 22.6994, -90);
    private final Pose shootBackSegment1Heading = poseFactory.of(94.4721, 22.6994, 0);
    private final Pose shootBackSegment2Start = poseFactory.of(94.4721, 22.6994, 0);
    private final Pose shootBackSegment2End = poseFactory.of(94.4721, 22.6994, -125);
    private final Pose shootBackSegment4Start = poseFactory.of(94.4721, 22.6994, -114.8139);
    private final Pose shootBackSegment4End = poseFactory.of(94.4721, 22.6994, 270);
    private final Pose takeFlowerBack = poseFactory.of(94.6987, 15.0828, 270);
    private final Pose shootBack2 = poseFactory.of(94.4388, 24.4327, 270);
    private final Pose across = poseFactory.of(121, 90.1498, 0);
    private final Pose acrossSegment1Start = poseFactory.of(121, 90.1498, 270);
    private final Pose acrossSegment1End = poseFactory.of(121, 90.1498, -115);
    private final Pose acrossSegment3Start = poseFactory.of(121, 90.1498, -115.0534);
    private final Pose acrossSegment3End = poseFactory.of(121, 90.1498, 0);
    private final Pose pickFour = poseFactory.of(133, 133, 90);
    private final Pose lastShoot = poseFactory.of(84.2365, 113.9768, 22.4533);
    private final Pose lastShootSegment1Start = poseFactory.of(84.2365, 113.9768, 90);
    private final Pose lastShootSegment1End = poseFactory.of(84.2365, 113.9768, 27);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
            follow(follower, startingShoot()),
            //instant(() -> shooter.aim(follower.pose(), Alliance.BLUE)),
            waitMs(300),

            follow(follower, takeFlowerLeft()),
            instant(() -> intake.intake.setVelocity(1500)),
            waitMs(500),
            instant(() -> intake.intake.setVelocity(0)),

            follow(follower, shootBack()),
            //instant(() -> shooter.aim(follower.pose(), Alliance.BLUE)),
            waitMs(300),

            follow(follower, takeFlowerBack()),
            instant(() -> intake.intake.setVelocity(1500)),
            waitMs(500),
            instant(() -> intake.intake.setVelocity(0)),

            follow(follower, shootBack2()),
            //instant(() -> shooter.aim(follower.pose(), Alliance.BLUE)),
            waitMs(300),

            follow(follower, across()),

            follow(follower, pickFour()),
            instant(() -> intake.intake.setVelocity(1500)),
            waitMs(500),
            instant(() -> intake.intake.setVelocity(0)),

            follow(follower, lastShoot()) //,
            //instant(() -> shooter.aim(follower.pose(), Alliance.BLUE))
        );
    }

    @Override
    public void runOpMode() {
        initialize();

        waitForStart();
        schedule(autoRoutine());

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
    }

    public void initialize(){
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
    }

    public Path startingShoot() {
        return Paths.line(start, startingShoot).linear(start, startingShoot);
    }

    public Path takeFlowerLeft() {
        return Paths.line(startingShoot, takeFlowerLeft).heading(Interpolator.piecewise().until(0.1158, Interpolator.linear(takeFlowerLeftSegment1Start, takeFlowerLeftSegment1End)).until(0.5835, Interpolator.tangent).until(0.902, Interpolator.linear(takeFlowerLeftSegment3Start, takeFlowerLeftSegment3End)).until(1, Interpolator.constant(takeFlowerLeftSegment4Heading)));
    }

    public Path shootBack() {
        return Paths.line(takeFlowerLeft, shootBack).heading(Interpolator.piecewise().until(0.0958, Interpolator.constant(shootBackSegment1Heading)).until(0.2, Interpolator.linear(shootBackSegment2Start, shootBackSegment2End)).until(0.8441, Interpolator.tangent).until(1, Interpolator.linear(shootBackSegment4Start, shootBackSegment4End)));
    }

    public Path takeFlowerBack() {
        return Paths.line(shootBack, takeFlowerBack).constant(takeFlowerBack);
    }

    public Path shootBack2() {
        return Paths.line(takeFlowerBack, shootBack2).constant(shootBack2);
    }

    public Path across() {
        return Paths.line(shootBack2, across).heading(Interpolator.piecewise().until(0.4, Interpolator.linear(acrossSegment1Start, acrossSegment1End)).until(0.6, Interpolator.tangent.reverse()).until(1, Interpolator.linear(acrossSegment3Start, acrossSegment3End)));
    }

    public Path pickFour() {
        return Paths.line(across, pickFour).constant(pickFour);
    }

    public Path lastShoot() {
        return Paths.line(pickFour, lastShoot).heading(Interpolator.piecewise().until(0.2673, Interpolator.linear(lastShootSegment1Start, lastShootSegment1End)).until(1, Interpolator.tangent.reverse()));
    }
}

