package org.firstinspires.ftc.teamcode.hive;

import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;

/** Ideal projectile model calibrated to the proven stationary shot, not a scoring guarantee. */
public final class ShotPhysics {
    private ShotPhysics() {}
    public static final double GRAVITY_IN_S2 = 386.09;
    public static final double CALIBRATION_DISTANCE_IN = 47.517;
    public static final double CALIBRATION_RPM = 2300;
    // CAD hood ends at 30 degrees; its forward tangent is 60 degrees above horizontal.
    public static double LAUNCH_ANGLE_DEG = 60;
    // Compressed ball centre lies between wheel and hood at H=0; verify the actual release height.
    public static double LAUNCH_HEIGHT_IN = (250.6 + 6 + ((48 + 101.81) / 2) * 0.5) / 25.4;
    public static double TARGET_HEIGHT_IN = (53.47 + 65.59) / 2;
    public static double MIN_RPM_RATIO = 0.8, MAX_RPM_RATIO = 1.3;

    private static double speed(double distance) {
        double angle = Math.toRadians(LAUNCH_ANGLE_DEG);
        double drop = distance * Math.tan(angle) - (TARGET_HEIGHT_IN - LAUNCH_HEIGHT_IN);
        if (!Double.isFinite(distance) || distance <= 0 || !Double.isFinite(drop) || drop <= 0
                || angle <= 0 || angle >= Math.PI / 2) return Double.NaN;
        return Math.sqrt(GRAVITY_IN_S2 * distance * distance / (2 * Math.cos(angle) * Math.cos(angle) * drop));
    }
    public static double unclampedRpm(double distance) {
        return CALIBRATION_RPM * speed(distance) / speed(CALIBRATION_DISTANCE_IN);
    }
    public static double rpmFor(double distance) {
        double rpm = unclampedRpm(distance);
        if (!Double.isFinite(rpm)) return CALIBRATION_RPM;
        if (Math.abs(distance - CALIBRATION_DISTANCE_IN) < 1e-9) return CALIBRATION_RPM;
        return Math.max(CALIBRATION_RPM * MIN_RPM_RATIO, Math.min(CALIBRATION_RPM * MAX_RPM_RATIO, rpm));
    }
    public static double flightTime(double distance) {
        double v = speed(CALIBRATION_DISTANCE_IN) * rpmFor(distance) / CALIBRATION_RPM;
        double t = distance / (v * Math.cos(Math.toRadians(LAUNCH_ANGLE_DEG)));
        return Double.isFinite(t) && t > 0 ? t : 0;
    }
    public static String readiness(double distance) {
        double rpm = unclampedRpm(distance);
        if (!Double.isFinite(rpm)) return "TOO CLOSE";
        if (rpm >= CALIBRATION_RPM * MIN_RPM_RATIO && rpm <= CALIBRATION_RPM * MAX_RPM_RATIO) return "READY";
        return distance < CALIBRATION_DISTANCE_IN ? "TOO CLOSE" : "TOO FAR";
    }
    public static final class Lead {
        public final double heading, distance, flightTime, leadRadians;
        private Lead(double heading, double distance, double time, double lead) {
            this.heading = heading; this.distance = distance; flightTime = time; leadRadians = lead;
        }
    }
    public static Lead lead(Point velocity, Point aim, Point robot) {
        double distance = robot.distance(aim);
        double x = aim.x, y = aim.y;
        if (velocity == null || !velocity.finite()) velocity = new Point(0, 0);
        for (int i = 0; i < 2; i++) {
            double t = flightTime(distance);
            x = aim.x - velocity.x * t; y = aim.y - velocity.y * t;
            distance = Math.hypot(x - robot.x, y - robot.y);
        }
        double heading = Math.atan2(y - robot.y, x - robot.x);
        double direct = Math.atan2(aim.y - robot.y, aim.x - robot.x);
        return new Lead(heading, distance, flightTime(distance),
                Math.atan2(Math.sin(heading - direct), Math.cos(heading - direct)));
    }
}
