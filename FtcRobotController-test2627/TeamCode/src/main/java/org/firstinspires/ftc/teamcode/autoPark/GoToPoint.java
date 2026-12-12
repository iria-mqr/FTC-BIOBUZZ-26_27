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

    /*
     * Calcula una ruta A* y comienza a seguirla.
     *
     * Si el robot está demasiado cerca de un obstáculo:
     * 1. Busca un punto de escape.
     * 2. Se desplaza hasta él manteniendo el heading actual.
     * 3. Calcula la ruta A* desde el punto de escape.
     */
    public boolean goTo(Pose target) {

        if (target == null) {
            return false;
        }

        Pose current = follower.pose();

        List<Path> segments = new ArrayList<>();

        Pose routeStart = current;

        // -----------------------------------------
        // FASE 1: APARTARSE DEL OBSTÁCULO
        // -----------------------------------------

        if (planner.needsEscape(current)) {

            Pose escapePoint = planner.findEscapePoint(current);

            if (escapePoint == null) {
                return false;
            }

            // Mantener la orientación actual durante el escape.
            Pose escapeStart = poseFactory.of(
                    current.x(),
                    current.y(),
                    current.heading()
            );

            Pose escapeEnd = poseFactory.of(
                    escapePoint.x(),
                    escapePoint.y(),
                    current.heading()
            );

            Path escapePath = line(
                    escapeStart,
                    escapeEnd
            ).linear(
                    escapeStart,
                    escapeEnd
            );

            segments.add(escapePath);

            // A partir de aquí, A* comienza en el punto seguro.
            routeStart = escapeEnd;
        }

        // -----------------------------------------
        // FASE 2: CALCULAR LA RUTA A*
        // -----------------------------------------

        List<Pose> points = planner.findPath(
                routeStart,
                target
        );

        if (points == null || points.size() < 2) {
            return false;
        }

        double currentHeading = routeStart.heading();

        // -----------------------------------------
        // FASE 3: CONSTRUIR LOS TRAMOS
        // -----------------------------------------

        for (int i = 0; i < points.size() - 1; i++) {

            Pose point = points.get(i);
            Pose next = points.get(i + 1);

            double dx = next.x() - point.x();
            double dy = next.y() - point.y();

            // Dirección geométrica del tramo.
            double desiredHeading = Math.atan2(dy, dx);

            // Opción de avanzar.
            double forwardHeading = desiredHeading;

            // Opción de retroceder.
            double backwardHeading = desiredHeading + Math.PI;

            // Diferencias angulares normalizadas.
            double forwardDifference = normalizeAngle(
                    forwardHeading - currentHeading
            );

            double backwardDifference = normalizeAngle(
                    backwardHeading - currentHeading
            );

            // Elegir el giro más pequeño.
            double selectedHeading;

            if (Math.abs(forwardDifference)
                    <= Math.abs(backwardDifference)) {

                selectedHeading =
                        currentHeading + forwardDifference;

            } else {

                selectedHeading =
                        currentHeading + backwardDifference;
            }

            Pose start = poseFactory.of(
                    point.x(),
                    point.y(),
                    selectedHeading
            );

            Pose end = poseFactory.of(
                    next.x(),
                    next.y(),
                    selectedHeading
            );

            Path segment = line(
                    start,
                    end
            ).linear(
                    start,
                    end
            );

            segments.add(segment);

            currentHeading = selectedHeading;
        }

        if (segments.isEmpty()) {
            return false;
        }

        // Unir todos los tramos en una sola ruta.
        Path completePath = path(
                segments.toArray(new Path[0])
        );

        follower.follow(completePath);

        return true;
    }

    private double normalizeAngle(double angle) {

        return Math.atan2(
                Math.sin(angle),
                Math.cos(angle)
        );
    }

    public void update() {
        follower.update();
    }

    public void cancel() {
        follower.stop();
    }

    public boolean isNavigating() {
        return follower.following();
    }
}