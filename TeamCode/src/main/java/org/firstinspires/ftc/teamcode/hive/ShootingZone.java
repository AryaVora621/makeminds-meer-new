package org.firstinspires.ftc.teamcode.hive;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;

public final class ShootingZone {
    private ShootingZone() {}
    // AutoShootPark is 47.63 in from the audience opening in XY, but its calibrated shot origin is unknown.
    public static double SHOT_DISTANCE_IN = 40; // PLACEHOLDER, not a calibrated ballistic distance.
    public static double TOLERANCE_IN = 2;
    public static final double[] CANDIDATE_ANGLES_DEG = {-15, 0, 15};

    public static final class Target {
        public final Point point;
        public final double heading;
        public final List<Point> route;
        public Target(Point point, double heading, List<Point> route) {
            this.point = point; this.heading = heading; this.route = route;
        }
    }

    public static Point opening(Alliance alliance, Cell cell) {
        return FieldConstants.sigmazToPedro(FieldConstants.hiveX(alliance), FieldConstants.cellY(cell));
    }

    /** The target must lie on the left-offset forward shot ray, not the robot centre ray. */
    public static double heading(Point robot, Point opening, double shooterLeft) {
        double range = robot.distance(opening);
        if (!Double.isFinite(shooterLeft) || range <= Math.abs(shooterLeft)) return Double.NaN;
        return Math.atan2(opening.y - robot.y, opening.x - robot.x) - Math.asin(shooterLeft / range);
    }

    public static List<Target> candidates(Alliance alliance, Cell cell, double distance, double shooterLeft) {
        if (cell == Cell.UNKNOWN || !Double.isFinite(distance) || distance <= Math.abs(shooterLeft))
            return Collections.emptyList();
        Point opening = opening(alliance, cell);
        double side = cell == Cell.FAR ? 1 : -1;
        List<Target> out = new ArrayList<>();
        for (double degrees : CANDIDATE_ANGLES_DEG) {
            double angle = Math.toRadians(degrees);
            Point robot = new Point(opening.x + distance * Math.sin(angle),
                    opening.y + side * distance * Math.cos(angle));
            out.add(new Target(robot, heading(robot, opening, shooterLeft), Collections.emptyList()));
        }
        return out;
    }

    public static Target nearest(Alliance alliance, Cell cell, Point robot, double distance,
                                 double shooterLeft, TrussAvoid avoid) {
        Target best = null;
        double nearest = Double.POSITIVE_INFINITY;
        for (Target candidate : candidates(alliance, cell, distance, shooterLeft)) {
            List<Point> path = avoid.plan(robot, candidate.point);
            double d = robot.distance(candidate.point);
            if (!path.isEmpty() && Double.isFinite(candidate.heading) && d < nearest) {
                nearest = d;
                best = new Target(candidate.point, candidate.heading, path);
            }
        }
        return best;
    }
}
