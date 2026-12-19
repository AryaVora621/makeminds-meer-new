package org.firstinspires.ftc.teamcode.hive;

public final class RobotGeometry {
    private RobotGeometry() {}
    public static final double WIDTH_IN = 333.0 / 25.4;
    public static final double LENGTH_IN = 448.0 / 25.4;
    public static final double CAMERA_CAD_X_MM = -137.9;
    public static final double CAMERA_CAD_Y_MM = -175.5;
    public static final double SHOOTER_CAD_X_MM = -134.0;

    // Owner 2026-12-19: every offset is taken from the actual centre of the robot. In CAD that is the centre line
    // halfway between the inner panels (x -134.0, pinpoint_mount/REPORT.md) and the midpoint of the front and rear
    // wheel axles (y -238.411 and -61.589, ASSEMBLY_GUIDE.md step 1.6). The Pedro pod offsets were found with the
    // rotation tuner, so the pose Pedro reports is the centre of rotation, which is this same point on a mecanum base.
    public static double TRACKING_CAD_X_MM = -134.0;
    public static double TRACKING_CAD_Y_MM = -150.0;
    public static double SHOT_YAW_RAD = 0; // v4.4 GEOMETRY frames, line 35; confirm fixed forward mount.
    // Body envelope centre is within 5 mm of the wheel centre in CAD (y -145 to -153 depending on the rear part counted).
    public static double TRACKING_TO_BODY_CENTER_IN = 0.25;

    // CAD +X is robot right when forward is -Y. The aiming equations use robot left-positive.
    public static double shooterLeftIn() { return (TRACKING_CAD_X_MM - SHOOTER_CAD_X_MM) / 25.4; }
    public static double cameraLeftIn() { return (TRACKING_CAD_X_MM - CAMERA_CAD_X_MM) / 25.4; }
    public static double cameraForwardIn() { return (TRACKING_CAD_Y_MM - CAMERA_CAD_Y_MM) / 25.4; }
    public static boolean ready() {
        return Double.isFinite(TRACKING_CAD_X_MM) && Double.isFinite(TRACKING_CAD_Y_MM)
                && Double.isFinite(SHOT_YAW_RAD) && SHOT_YAW_RAD == 0
                && Double.isFinite(TRACKING_TO_BODY_CENTER_IN) && TRACKING_TO_BODY_CENTER_IN >= 0;
    }
}
