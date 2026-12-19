package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * Hands the robot's last odometry pose from the auto to the TeleOp. Static fields survive between OpModes while the
 * robot app keeps running, so the TeleOp can start from where the auto really stopped instead of a nominal end point.
 */
public final class PoseStorage {
    private PoseStorage() {}
    private static volatile double x, y, heading;
    private static volatile long savedAtNanos;
    private static volatile boolean saved;

    public static void save(Pose pose) {
        if (pose == null) return;
        double px = pose.x(), py = pose.y(), ph = pose.heading();
        if (!Double.isFinite(px) || !Double.isFinite(py) || !Double.isFinite(ph)) return;
        x = px; y = py; heading = ph;
        savedAtNanos = System.nanoTime();
        saved = true;
    }
    /** Seconds since the last save, or infinity when nothing was saved since the app started. */
    public static double ageSeconds() {
        return saved ? (System.nanoTime() - savedAtNanos) / 1e9 : Double.POSITIVE_INFINITY;
    }
    public static double x() { return x; }
    public static double y() { return y; }
    public static double heading() { return heading; }
}
