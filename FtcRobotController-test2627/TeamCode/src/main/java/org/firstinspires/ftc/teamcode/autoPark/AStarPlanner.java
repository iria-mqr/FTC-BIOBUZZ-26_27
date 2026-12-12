package org.firstinspires.ftc.teamcode.autoPark;

import com.pedropathing.math.Pose;

import java.util.*;

public class AStarPlanner {

    private static final double FIELD_SIZE = 144.0;
    private static final double GRID_SIZE = 2.0;

    private static final int GRID_COUNT =
            (int) (FIELD_SIZE / GRID_SIZE);

    // Ajusta estos valores al tamaño real de tu robot.
    private static final double ROBOT_RADIUS = 7.5;
    private static final double SAFETY_MARGIN = 1.5;

    private final double obstacleMargin =
            ROBOT_RADIUS + SAFETY_MARGIN;

    private final List<Rectangle> obstacles;

    public AStarPlanner(List<Rectangle> obstacles) {
        this.obstacles = obstacles;
    }

    public static class Rectangle {

        public double minX;
        public double minY;
        public double maxX;
        public double maxY;

        public Rectangle(
                double minX,
                double minY,
                double maxX,
                double maxY
        ) {
            this.minX = minX;
            this.minY = minY;
            this.maxX = maxX;
            this.maxY = maxY;
        }
    }

    private static class Node {

        int x;
        int y;

        double g;
        double f;

        Node parent;

        Node(int x, int y) {
            this.x = x;
            this.y = y;
        }
    }

    private static final int[][] DIRECTIONS = {
            {1, 0},
            {-1, 0},
            {0, 1},
            {0, -1},
            {1, 1},
            {1, -1},
            {-1, 1},
            {-1, -1}
    };

    private int worldToGrid(double coordinate) {

        int result = (int) Math.floor(coordinate / GRID_SIZE);

        return Math.max(0, Math.min(GRID_COUNT - 1, result));
    }

    private double gridToWorld(int coordinate) {
        return coordinate * GRID_SIZE + GRID_SIZE / 2.0;
    }

    private double heuristic(int x1, int y1, int x2, int y2) {

        double dx = Math.abs(x1 - x2);
        double dy = Math.abs(y1 - y2);

        return Math.max(dx, dy)
                + (Math.sqrt(2) - 1) * Math.min(dx, dy);
    }

    private boolean isInsideField(double x, double y) {

        return x >= obstacleMargin
                && x <= FIELD_SIZE - obstacleMargin
                && y >= obstacleMargin
                && y <= FIELD_SIZE - obstacleMargin;
    }

    private double distanceToRectangle(
            double x,
            double y,
            Rectangle rectangle
    ) {

        double dx = Math.max(
                Math.max(rectangle.minX - x, 0),
                x - rectangle.maxX
        );

        double dy = Math.max(
                Math.max(rectangle.minY - y, 0),
                y - rectangle.maxY
        );

        return Math.hypot(dx, dy);
    }

    private boolean isBlocked(double x, double y) {

        if (!isInsideField(x, y)) {
            return true;
        }

        for (Rectangle rectangle : obstacles) {

            if (distanceToRectangle(x, y, rectangle)
                    <= obstacleMargin) {
                return true;
            }
        }

        return false;
    }

    private boolean isBlockedCell(int x, int y) {

        return isBlocked(
                gridToWorld(x),
                gridToWorld(y)
        );
    }

    private boolean isSegmentClear(
            double x1,
            double y1,
            double x2,
            double y2
    ) {

        double distance = Math.hypot(x2 - x1, y2 - y1);

        int steps = Math.max(
                1,
                (int) Math.ceil(distance / (GRID_SIZE / 2.0))
        );

        for (int i = 0; i <= steps; i++) {

            double t = (double) i / steps;

            double x = x1 + (x2 - x1) * t;
            double y = y1 + (y2 - y1) * t;

            if (isBlocked(x, y)) {
                return false;
            }
        }

        return true;
    }

    private boolean canMoveDiagonally(
            int x,
            int y,
            int nextX,
            int nextY
    ) {

        if (nextX != x && nextY != y) {

            if (isBlockedCell(nextX, y)
                    || isBlockedCell(x, nextY)) {
                return false;
            }
        }

        return true;
    }

    public List<Pose> findPath(Pose start, Pose goal) {

        if (isBlocked(start.x(), start.y())
                || isBlocked(goal.x(), goal.y())) {
            return null;
        }

        int startX = worldToGrid(start.x());
        int startY = worldToGrid(start.y());

        int goalX = worldToGrid(goal.x());
        int goalY = worldToGrid(goal.y());

        if (isBlockedCell(startX, startY)
                || isBlockedCell(goalX, goalY)) {
            return null;
        }

        PriorityQueue<Node> open = new PriorityQueue<>(
                Comparator.comparingDouble(node -> node.f)
        );

        boolean[][] closed = new boolean[GRID_COUNT][GRID_COUNT];

        Node[][] nodes = new Node[GRID_COUNT][GRID_COUNT];

        Node startNode = new Node(startX, startY);

        startNode.g = 0;
        startNode.f = heuristic(
                startX, startY, goalX, goalY
        );

        nodes[startX][startY] = startNode;

        open.add(startNode);

        Node finalNode = null;

        while (!open.isEmpty()) {

            Node current = open.poll();

            if (closed[current.x][current.y]) {
                continue;
            }

            closed[current.x][current.y] = true;

            if (current.x == goalX && current.y == goalY) {
                finalNode = current;
                break;
            }

            for (int[] direction : DIRECTIONS) {

                int nextX = current.x + direction[0];
                int nextY = current.y + direction[1];

                if (nextX < 0 || nextY < 0
                        || nextX >= GRID_COUNT
                        || nextY >= GRID_COUNT) {
                    continue;
                }

                if (closed[nextX][nextY]) {
                    continue;
                }

                if (isBlockedCell(nextX, nextY)) {
                    continue;
                }

                if (!canMoveDiagonally(
                        current.x,
                        current.y,
                        nextX,
                        nextY
                )) {
                    continue;
                }

                double movementCost =
                        direction[0] != 0 && direction[1] != 0
                                ? Math.sqrt(2)
                                : 1.0;

                double tentativeG =
                        current.g + movementCost;

                Node next = nodes[nextX][nextY];

                if (next == null) {

                    next = new Node(nextX, nextY);

                    nodes[nextX][nextY] = next;

                } else if (tentativeG >= next.g) {
                    continue;
                }

                next.g = tentativeG;

                next.f = tentativeG + heuristic(
                        nextX, nextY, goalX, goalY
                );

                next.parent = current;

                open.add(next);
            }
        }

        if (finalNode == null) {
            return null;
        }

        List<Pose> path = new ArrayList<>();

        Node current = finalNode;

        while (current != null) {

            path.add(new Pose(
                    gridToWorld(current.x),
                    gridToWorld(current.y)
            ));

            current = current.parent;
        }

        Collections.reverse(path);

        return simplifyPath(start, goal, path);
    }

    private List<Pose> simplifyPath(
            Pose start,
            Pose goal,
            List<Pose> gridPath
    ) {

        List<Pose> result = new ArrayList<>();

        result.add(start);

        int index = 0;

        while (index < gridPath.size() - 1) {

            int farthest = index + 1;

            for (int j = index + 1; j < gridPath.size(); j++) {

                Pose a = gridPath.get(index);
                Pose b = gridPath.get(j);

                if (isSegmentClear(
                        a.x(), a.y(),
                        b.x(), b.y()
                )) {
                    farthest = j;
                } else {
                    break;
                }
            }

            result.add(gridPath.get(farthest));

            index = farthest;
        }

        Pose last = result.get(result.size() - 1);

        if (isSegmentClear(
                last.x(), last.y(),
                goal.x(), goal.y()
        )) {
            result.add(goal);
        } else {
            return null;
        }

        return result;
    }
}