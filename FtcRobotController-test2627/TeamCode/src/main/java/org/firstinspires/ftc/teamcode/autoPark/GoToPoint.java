
package org.firstinspires.ftc.teamcode.autoPark;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.ArrayList;
import java.util.List;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

public class GoToPoint {

    private final Follower follower;
    private final AStarPlanner planner;

    private final PoseFactory poseFactory = PoseFactory.radians();

    public GoToPoint(Follower follower, AStarPlanner planner) {
        this.follower = follower;
        this.planner = planner;
    }

    public boolean goTo(Pose target) {

        Pose current = follower.pose();

        // Calcular ruta desde la posición actual.
        List<Pose> points = planner.findPath(current, target);

        if (points == null || points.size() < 2) {
            return false;
        }

        // Reconstruir los Poses con sus headings.
        List<Pose> correctedPoints = new ArrayList<>();

        for (int i = 0; i < points.size(); i++) {

            Pose point = points.get(i);

            double heading;

            if (i == points.size() - 1) {

                // Heading final del destino.
                heading = target.heading();

            } else if (i == 0) {

                // Mantener la orientación actual al comenzar.
                heading = current.heading();

            } else {

                // Orientación hacia el siguiente punto.
                Pose next = points.get(i + 1);

                double dx = next.x() - point.x();
                double dy = next.y() - point.y();

                heading = Math.atan2(dy, dx);
            }

            correctedPoints.add(
                    poseFactory.of(point.x(), point.y(), heading)
            );
        }

        // Crear los segmentos de PedroPathing.
        List<Path> segments = new ArrayList<>();

        for (int i = 0; i < correctedPoints.size() - 1; i++) {

            Pose start = correctedPoints.get(i);
            Pose end = correctedPoints.get(i + 1);

            Path segment = line(start, end).linear(start, end);

            segments.add(segment);
        }

        if (segments.isEmpty()) {
            return false;
        }

        // Unir todos los segmentos.
        Path completePath = path(
                segments.toArray(new Path[0])
        );

        // Ejecutar la ruta.
        follower.follow(completePath);

        return true;
    }

    public void cancel() {
        follower.stop();
    }

    public boolean isNavigating() {
        return follower.following();
    }
}
