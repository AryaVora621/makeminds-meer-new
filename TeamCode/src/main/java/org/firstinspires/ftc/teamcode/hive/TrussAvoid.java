package org.firstinspires.ftc.teamcode.hive;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;

/**
 * Keep-out for the hive truss. The truss is four corner posts joined by a low floor rail down each side (field model
 * colliders.json: posts x 47.36..53.54 and 90.47..96.65, y 52.52..61.76 and 82.24..91.48; rails along y at
 * x 47.27..49.25 and 94.75..96.73, 2.15 in tall). The outside rectangle is blocked, but the lane between the two rails
 * is open from the audience side to the far side, under the hive (lowest point 30.6 in, robot about 15.4 in tall).
 * Owner 2026-12-19: drive through that lane instead of always going around.
 */
public final class TrussAvoid {
    public static double MARGIN_IN = 1.0;
    public static boolean CENTER_LANE_ENABLED = true;
    private static final double CORNER_CLEARANCE_IN = 0.5;
    private static final double CHECK_STEP_IN = 1.0;
    // How close the robot centre may come to a wall. The autos already park the centre at y 8 (shot pose, robot
    // against the wall) and x 9 (end pose), so 7.5 is a position the robot is known to reach. The half-diagonal
    // radius is kept for the truss only: using it for walls made the proven shot pose unreachable.
    public static double WALL_MIN_CENTER_IN = 7.5;
    private static final double TRUSS_MIN_X = 47.27, TRUSS_MAX_X = 96.73, TRUSS_MIN_Y = 52.52, TRUSS_MAX_Y = 91.48;
    private static final double POST_INNER_MIN_X = 53.54, POST_INNER_MAX_X = 90.47;
    public final double minX, minY, maxX, maxY, wallMin, wallMax;
    /** Lane under the hive for the robot centre; empty (min > max) when the robot is too wide for it. */
    public final double laneMinX, laneMaxX;
    private final double inflation;

    public TrussAvoid(double radius) {
        if (!Double.isFinite(radius) || radius < 0) throw new IllegalArgumentException("Invalid radius");
        inflation = radius;
        minX = TRUSS_MIN_X - radius; maxX = TRUSS_MAX_X + radius;
        minY = TRUSS_MIN_Y - radius; maxY = TRUSS_MAX_Y + radius;
        laneMinX = POST_INNER_MIN_X + radius; laneMaxX = POST_INNER_MAX_X - radius;
        wallMin = WALL_MIN_CENTER_IN; wallMax = FieldConstants.FIELD_SIZE_IN - WALL_MIN_CENTER_IN;
    }

    public static TrussAvoid forRobot() {
        return new TrussAvoid(Math.hypot(RobotGeometry.WIDTH_IN, RobotGeometry.LENGTH_IN) / 2
                + RobotGeometry.TRACKING_TO_BODY_CENTER_IN + MARGIN_IN);
    }

    public boolean laneOpen() { return CENTER_LANE_ENABLED && laneMaxX > laneMinX; }
    private boolean inLane(Point p) { return laneOpen() && p.x >= laneMinX && p.x <= laneMaxX; }
    private boolean inBox(Point p) { return p.x >= minX && p.x <= maxX && p.y >= minY && p.y <= maxY; }

    /**
     * Nearest legal point for a robot that is just inside the safety margin or past the wall limit, so the planner can
     * lead it out instead of refusing to move (robot run 2026-12-19: follow stalled in place). Null when the pose is
     * inside a post or rail itself, which means the pose is wrong and nothing should drive on it.
     */
    public Point escape(Point p) {
        if (p == null || !p.finite()) return null;
        double e = 1.0;
        double x = Math.max(wallMin + e, Math.min(wallMax - e, p.x));
        double y = Math.max(wallMin + e, Math.min(wallMax - e, p.y));
        Point q = new Point(x, y);
        if (inBox(q) && !inLane(q)) {
            double left = x - minX, right = maxX - x, down = y - minY, up = maxY - y;
            double nearest = Math.min(Math.min(left, right), Math.min(down, up));
            // Sideways into the lane can be closer than any outside edge.
            double toLane = laneOpen() ? Math.min(Math.abs(x - laneMinX), Math.abs(x - laneMaxX)) : Double.POSITIVE_INFINITY;
            if (Math.min(nearest, toLane) > inflation) return null;
            if (toLane < nearest) x = Math.abs(x - laneMinX) < Math.abs(x - laneMaxX) ? laneMinX + e : laneMaxX - e;
            else if (nearest == left) x = minX - e; else if (nearest == right) x = maxX + e;
            else if (nearest == down) y = minY - e; else y = maxY + e;
        }
        return new Point(x, y);
    }

    public boolean free(Point p) {
        return p.finite() && p.x > wallMin && p.x < wallMax && p.y > wallMin && p.y < wallMax
                && (!inBox(p) || inLane(p));
    }

    /** Sampled every inch: with a lane through the box a single slab test no longer describes the keep-out. */
    public boolean clear(Point a, Point b) {
        if (!free(a) || !free(b)) return false;
        double length = a.distance(b);
        int steps = (int) Math.ceil(length / CHECK_STEP_IN);
        for (int i = 1; i < steps; i++) {
            double t = (double) i / steps;
            if (!free(new Point(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t))) return false;
        }
        return true;
    }

    /** Result includes start and goal; an empty list means no proven-clear route. */
    public List<Point> plan(Point start, Point goal) {
        if (!free(start) || !free(goal)) return Collections.emptyList();
        if (clear(start, goal)) return Arrays.asList(start, goal);
        double e = CORNER_CLEARANCE_IN;
        List<List<Point>> candidates = new ArrayList<>();
        Point[] corners = {new Point(minX-e, minY-e), new Point(minX-e, maxY+e),
                new Point(maxX+e, minY-e), new Point(maxX+e, maxY+e)};
        for (Point a : corners) {
            candidates.add(Arrays.asList(start, a, goal));
            for (Point b : corners) if (a != b) candidates.add(Arrays.asList(start, a, b, goal));
        }
        if (laneOpen()) {
            double[] xs = {clampLane(start.x), clampLane(goal.x), clampLane((start.x + goal.x) / 2)};
            for (double x : xs) {
                Point low = new Point(x, minY - e), high = new Point(x, maxY + e);
                candidates.add(start.y <= goal.y ? Arrays.asList(start, low, high, goal) : Arrays.asList(start, high, low, goal));
            }
        }
        List<Point> best = Collections.emptyList();
        double length = Double.POSITIVE_INFINITY;
        for (List<Point> path : candidates) {
            boolean valid = true;
            double distance = 0;
            for (int i = 1; i < path.size() && valid; i++) {
                valid = clear(path.get(i-1), path.get(i));
                distance += path.get(i-1).distance(path.get(i));
            }
            if (valid && distance < length) { best = path; length = distance; }
        }
        return best;
    }
    private double clampLane(double x) {
        double e = CORNER_CLEARANCE_IN;
        return Math.max(laneMinX + e, Math.min(laneMaxX - e, x));
    }
}
