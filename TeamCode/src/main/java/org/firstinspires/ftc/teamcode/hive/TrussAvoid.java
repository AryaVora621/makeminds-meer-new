package org.firstinspires.ftc.teamcode.hive;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;

/** Conservative whole-structure envelope includes the low rails, not just the four posts. */
public final class TrussAvoid {
    public static double MARGIN_IN = 1.0;
    private static final double CORNER_CLEARANCE_IN = 0.5;
    // How close the robot centre may come to a wall. The autos already park the centre at y 8 (shot pose, robot
    // against the wall) and x 9 (end pose), so 7.5 is a position the robot is known to reach. The half-diagonal
    // radius is kept for the truss only: using it for walls made the proven shot pose unreachable.
    public static double WALL_MIN_CENTER_IN = 7.5;
    public final double minX, minY, maxX, maxY, wallMin, wallMax;
    private final double inflation;

    public TrussAvoid(double radius) {
        if (!Double.isFinite(radius) || radius < 0) throw new IllegalArgumentException("Invalid radius");
        inflation = radius;
        minX = 47.27 - radius; maxX = 96.73 + radius;
        minY = 52.52 - radius; maxY = 91.48 + radius;
        wallMin = WALL_MIN_CENTER_IN; wallMax = FieldConstants.FIELD_SIZE_IN - WALL_MIN_CENTER_IN;
    }

    public static TrussAvoid forRobot() {
        return new TrussAvoid(Math.hypot(RobotGeometry.WIDTH_IN, RobotGeometry.LENGTH_IN) / 2
                + RobotGeometry.TRACKING_TO_BODY_CENTER_IN + MARGIN_IN);
    }

    /**
     * Nearest legal point for a robot that is just inside the safety margin or past the wall limit, so the planner can
     * lead it out instead of refusing to move (robot run 2026-12-19: follow stalled in place). Null when the pose is
     * inside the truss itself, which means the pose is wrong and nothing should drive on it.
     */
    public Point escape(Point p) {
        if (p == null || !p.finite()) return null;
        double e = 1.0;
        double x = Math.max(wallMin + e, Math.min(wallMax - e, p.x));
        double y = Math.max(wallMin + e, Math.min(wallMax - e, p.y));
        if (x >= minX && x <= maxX && y >= minY && y <= maxY) {
            double left = x - minX, right = maxX - x, down = y - minY, up = maxY - y;
            double nearest = Math.min(Math.min(left, right), Math.min(down, up));
            if (nearest > inflation) return null;
            if (nearest == left) x = minX - e; else if (nearest == right) x = maxX + e;
            else if (nearest == down) y = minY - e; else y = maxY + e;
        }
        return new Point(x, y);
    }

    public boolean free(Point p) {
        return p.finite() && p.x > wallMin && p.x < wallMax && p.y > wallMin && p.y < wallMax
                && !(p.x >= minX && p.x <= maxX && p.y >= minY && p.y <= maxY);
    }

    /** Slab intersection treats touching an inflated obstacle as blocked. */
    public boolean clear(Point a, Point b) {
        if (!free(a) || !free(b)) return false;
        double lo = 0, hi = 1;
        double[] start = {a.x, a.y}, delta = {b.x - a.x, b.y - a.y};
        double[] low = {minX, minY}, high = {maxX, maxY};
        for (int axis = 0; axis < 2; axis++) {
            if (Math.abs(delta[axis]) < 1e-12) {
                if (start[axis] < low[axis] || start[axis] > high[axis]) return true;
            } else {
                double t1 = (low[axis] - start[axis]) / delta[axis];
                double t2 = (high[axis] - start[axis]) / delta[axis];
                lo = Math.max(lo, Math.min(t1, t2));
                hi = Math.min(hi, Math.max(t1, t2));
                if (lo > hi) return true;
            }
        }
        return false;
    }

    /** Result includes start and goal; an empty list means no proven-clear route. */
    public List<Point> plan(Point start, Point goal) {
        if (!free(start) || !free(goal)) return Collections.emptyList();
        if (clear(start, goal)) return Arrays.asList(start, goal);
        double e = CORNER_CLEARANCE_IN;
        Point[] corners = {new Point(minX-e, minY-e), new Point(minX-e, maxY+e),
                new Point(maxX+e, minY-e), new Point(maxX+e, maxY+e)};
        List<Point> best = Collections.emptyList();
        double length = Double.POSITIVE_INFINITY;
        for (Point a : corners) {
            if (!clear(start, a)) continue;
            List<List<Point>> candidates = new ArrayList<>();
            candidates.add(Arrays.asList(start, a, goal));
            for (Point b : corners) if (a != b) candidates.add(Arrays.asList(start, a, b, goal));
            for (List<Point> path : candidates) {
                boolean valid = true;
                double distance = 0;
                for (int i = 1; i < path.size(); i++) {
                    valid &= clear(path.get(i-1), path.get(i));
                    distance += path.get(i-1).distance(path.get(i));
                }
                if (valid && distance < length) { best = path; length = distance; }
            }
        }
        return best;
    }
}
