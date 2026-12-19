package org.firstinspires.ftc.teamcode.hive;

public final class RobotGeometry {
    private RobotGeometry() {}
    public static final double WIDTH_IN = 333.0 / 25.4;
    public static final double LENGTH_IN = 448.0 / 25.4;
    public static final double CAMERA_CAD_X_MM = -137.9;
    public static final double CAMERA_CAD_Y_MM = -175.5;
    public static final double SHOOTER_CAD_X_MM = -134.0;

    // The physical Pinpoint enclosure is not the configured odometry tracking point.
    public static double TRACKING_CAD_X_MM = Double.NaN; // PLACEHOLDER: measure the configured tracking point.
    public static double TRACKING_CAD_Y_MM = Double.NaN; // PLACEHOLDER: measure the configured tracking point.
    public static double SHOT_YAW_RAD = 0; // v4.4 GEOMETRY frames, line 35; confirm fixed forward mount.
    public static double TRACKING_TO_BODY_CENTER_IN = Double.NaN; // PLACEHOLDER: conservative radial offset.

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
