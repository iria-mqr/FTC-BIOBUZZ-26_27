package org.firstinspires.ftc.teamcode.autoPark;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.GlobalConstants;

import java.util.ArrayList;
import java.util.List;

public class BioBuzzField {

    public static final double FIELD_SIZE = 144.0;

    // Destinos de PARK
    // BLUE: Loading Zone inferior derecha
    // RED: Loading Zone superior izquierda

    public static final Pose HOME_BLUE =
            new Pose(130, 36, Math.toRadians(180));

    public static final Pose HOME_RED =
            new Pose(15, 108, Math.toRadians(0));

    // Obstáculos fijos del campo.
    // Las coordenadas son aproximadas y deben comprobarse
    // con el CAD y las dimensiones del campo de competición.

    public static List<AStarPlanner.Rectangle> getObstacles() {

        List<AStarPlanner.Rectangle> obstacles = new ArrayList<>();

        // Estructura central HIVE: soportes laterales
        obstacles.add(new AStarPlanner.Rectangle(
                46, 50, 48.6, 91.4
        ));

        obstacles.add(new AStarPlanner.Rectangle(
                93.9, 50, 96.5, 91.4
        ));

        // FLOWER izquierda
        obstacles.add(new AStarPlanner.Rectangle(
                0, 43.65, 3.8, 50.35
        ));

        // FLOWER superior
        obstacles.add(new AStarPlanner.Rectangle(
                43.4, 137.7, 50.1, 141.5
        ));

        // FLOWER derecha
        obstacles.add(new AStarPlanner.Rectangle(
                137.7, 91.4, 141.5, 98.1
        ));

        // FLOWER inferior
        obstacles.add(new AStarPlanner.Rectangle(
                91.15, 0, 97.8, 3.8
        ));

        return obstacles;
    }

    public static Pose getHome(GlobalConstants.Alliance alliance) {

        if (alliance == GlobalConstants.Alliance.BLUE) {
            return HOME_BLUE;
        }

        return HOME_RED;
    }
}