
package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.autoPark.BioBuzzField;
import org.firstinspires.ftc.teamcode.util.Debouncer;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.autoPark.AStarPlanner;
import org.firstinspires.ftc.teamcode.autoPark.GoToPoint;
import org.firstinspires.ftc.teamcode.util.GlobalConstants;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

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
        frontLeft = hardwareMap.get(DcMotor.class, "FrontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "FrontRight");
        backLeft = hardwareMap.get(DcMotor.class, "BackLeft");
        backRight = hardwareMap.get(DcMotor.class, "BackRight");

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

    public void TeleOp(Gamepad gamepad, Telemetry telemetry) {

        // Reset del heading.
        if (gamepad.options && resetDebouncer.isReady()) {
            follower.setPose(initialPose);
        }

        // Detectar pulsación nueva del botón A.
        boolean homeButton = gamepad.a;

        if (homeButton && !previousHomeButton) {

            Pose target = BioBuzzField.getHome(alliance);

            goToPoint.goTo(target);
        }

        previousHomeButton = homeButton;

        // Detectar movimiento manual.
        double threshold = 0.15;

        boolean driverInput =
                Math.abs(gamepad.left_stick_x) > threshold ||
                        Math.abs(gamepad.left_stick_y) > threshold ||
                        Math.abs(gamepad.right_stick_x) > threshold;

        // Cancelar navegación si el conductor interviene.
        if (driverInput && goToPoint.isNavigating()) {
            goToPoint.cancel();
        }

        // Control manual si no estamos siguiendo una ruta.
        // Control manual si no estamos siguiendo una ruta.
        if (!goToPoint.isNavigating()) {

            DrivePowers powers = ManualDrive.fieldCentric(
                    gamepad.left_stick_y,
                    gamepad.left_stick_x,
                    -gamepad.right_stick_x,
                    follower.pose().heading()
            );

            follower.manual(powers);
        }

        // IMPORTANTE: actualizar solo una vez por ciclo.
        follower.update();

        // Telemetría.
        Pose current = follower.pose();

        telemetry.addData("X", current.x());
        telemetry.addData("Y", current.y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(current.heading())
        );

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Follower mode", follower.mode());
        telemetry.addData("Navigating", goToPoint.isNavigating());
        telemetry.addData("Distance to endpoint",
                follower.distanceToEndpoint());
    }

    public void cancelNavigation() {
        goToPoint.cancel();
    }

    public Follower getFollower() {
        return follower;
    }

    public boolean isNavigating() {
        return goToPoint.isNavigating();
    }
}
