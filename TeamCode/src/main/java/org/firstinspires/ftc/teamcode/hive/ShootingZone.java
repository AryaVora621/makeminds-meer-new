package org.firstinspires.ftc.teamcode.hive;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;

public final class ShootingZone {
    private ShootingZone() {}
    // Owner 2026-12-19: shoot from the autonomous shot pose because it is the one shot proven on the robot
    // (AutoShootPark and AutoSimpleRed: (56, 8) facing 90 deg at 2300 RPM, robot against the audience wall, red side).
    public static double AUTO_SHOT_X = 56, AUTO_SHOT_Y = 8, AUTO_SHOT_HEADING_DEG = 90;
    public static double SHOT_DISTANCE_IN = 40; // Only used by the generic candidates() below, not by follow.
    public static double TOLERANCE_IN = 2;
    public static final double[] CANDIDATE_ANGLES_DEG = {-15, 0, 15};

    /**
     * The proven shot, mirrored for the other three cases. The hives are mirror images across the field centre
     * line (x 72) and each hive's two cells are mirror images across y 72, so the same shot geometry applies:
     * blue uses x 144 - 56, the FAR cell is shot from the far wall (y 144 - 8) facing the other way.
     */
    public static Target known(Alliance alliance, Cell cell) {
        if (cell == Cell.UNKNOWN) return null;
        double x = alliance == Alliance.RED ? AUTO_SHOT_X : FieldConstants.FIELD_SIZE_IN - AUTO_SHOT_X;
        boolean far = cell == Cell.FAR;
        double y = far ? FieldConstants.FIELD_SIZE_IN - AUTO_SHOT_Y : AUTO_SHOT_Y;
        double heading = Math.toRadians(far ? -AUTO_SHOT_HEADING_DEG : AUTO_SHOT_HEADING_DEG);
        return new Target(new Point(x, y), heading, Collections.emptyList());
    }

    /**
     * Point to face while driving around. It sits on the proven shot line (same x as the shot pose) at the cell,
     * so from the shot pose the lock heading is exactly the heading the proven shot used.
     */
    public static Point aimPoint(Alliance alliance, Cell cell) {
        Target shot = known(alliance, cell);
        return shot == null ? null : new Point(shot.point.x, FieldConstants.cellY(cell));
    }

    /** Route from the robot to the proven shot pose for this cell, or null when no clear route exists. */
    public static Target plan(Alliance alliance, Cell cell, Point robot, TrussAvoid avoid) {
        Target shot = known(alliance, cell);
        if (shot == null) return null;
        List<Point> path = avoid.plan(robot, shot.point);
        return path.isEmpty() ? null : new Target(shot.point, shot.heading, path);
    }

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
