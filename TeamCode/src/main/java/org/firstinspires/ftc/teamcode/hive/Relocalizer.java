package org.firstinspires.ftc.teamcode.hive;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;

/** Preserve trusted Pinpoint heading; recover lost odometry only from a strong tag pose. */
public final class Relocalizer {
    public static int MIN_TAGS = 2;
    public static double MAX_SPREAD_IN = 3;
    public static double HEIGHT_TOLERANCE_IN = 3;
    public static double MAX_JUMP_IN = 24;
    public static int STABLE_FRAMES = 3;
    public static double HEADING_TRUST_DEG = 10, FULL_RESET_RMS_IN = 2.5;
    public static double FULL_RESET_BASELINE_IN = 8;
    public static int FULL_RESET_FRAMES = 6;
    public static double STABLE_DISTANCE_IN = 2;
    public static double MAX_SPEED_IN_S = 1;
    public static double MAX_TURN_RAD_S = Math.toRadians(5);

    public static final class Observation {
        public final int id;
        public final double x, y, z;
        public Observation(int id, double x, double y, double z) {
            this.id = id; this.x = x; this.y = y; this.z = z;
        }
    }
    public static final class Fix {
        public final boolean valid;
        public final double x, y, jump, heading, tagHeading, headingJump;
        public final boolean fullReset;
        public final int tags;
        public final String reason;
        private Fix(boolean valid, double x, double y, double jump, int tags, String reason) {
            this.valid = valid; this.x = x; this.y = y; this.jump = jump;
            this.tags = tags; this.reason = reason;
            this.heading = this.tagHeading = this.headingJump = Double.NaN; this.fullReset = false;
        }
        private Fix(TagAngles.Hypothesis pose, double jump, double headingJump, double odomHeading, boolean full) {
            valid = true; x = pose.x; y = pose.y; tags = pose.tags; this.jump = jump;
            tagHeading = pose.heading; heading = full ? pose.heading : odomHeading;
            this.headingJump = headingJump; fullReset = full;
            reason = full ? "FULL RESET from tags" : "XY correction (Pinpoint heading)";
        }
    }
    private static Fix refuse(String reason, int tags) {
        return new Fix(false, Double.NaN, Double.NaN, 0, tags, reason);
    }
    public static Fix solve(TagAngles.Hypothesis pose, double currentX, double currentY, double heading) {
        if (pose == null || !pose.possible) return refuse(pose == null ? "No tag pose" : pose.reason, 0);
        if (!finite(currentX,currentY,heading,pose.x,pose.y,pose.heading)) return refuse("Invalid pose/mount",pose.tags);
        if (pose.tags < MIN_TAGS) return refuse("Too few tags",pose.tags);
        if (pose.x < 0 || pose.y < 0 || pose.x > FieldConstants.FIELD_SIZE_IN || pose.y > FieldConstants.FIELD_SIZE_IN)
            return refuse("Outside field",pose.tags);
        double jump = Math.hypot(pose.x-currentX,pose.y-currentY);
        double headingJump = Math.abs(angleDifference(pose.heading,heading));
        boolean full = jump > MAX_JUMP_IN || headingJump > Math.toRadians(HEADING_TRUST_DEG);
        if (full) {
            if (pose.tags < 3) return refuse("Full reset needs >= 3 tags",pose.tags);
            if (pose.baseline < FULL_RESET_BASELINE_IN) return refuse("Full reset baseline too short",pose.tags);
            if (pose.rms > FULL_RESET_RMS_IN) return refuse("Full reset RMS too high",pose.tags);
        } else if (pose.rms > MAX_SPREAD_IN) return refuse("Tag RMS too high",pose.tags);
        return new Fix(pose,jump,headingJump,heading,full);
    }
    private static double angleDifference(double a, double b) {
        return Math.atan2(Math.sin(a-b),Math.cos(a-b));
    }
    public static Fix solve(List<Observation> observations, Alliance alliance, Cell up,
                            double currentX, double currentY, double heading) {
        if (up == null || up == Cell.UNKNOWN) return refuse("UNKNOWN UP cell", 0);
        if (alliance == null || !finite(currentX, currentY, heading,
                HiveCellDetector.CAMERA_HEIGHT_IN, HiveCellDetector.CAMERA_PITCH_DEG,
                RobotGeometry.cameraForwardIn(), RobotGeometry.cameraLeftIn()))
            return refuse("Invalid pose/mount", 0);
        List<Double> xs = new ArrayList<>(), ys = new ArrayList<>();
        Set<Integer> seen = new HashSet<>();
        double p = Math.toRadians(HiveCellDetector.CAMERA_PITCH_DEG);
        if (observations != null) for (Observation o : observations) {
            if (o == null) continue;
            TagMap.Entry map = null;
            for (TagMap.Entry e : TagMap.TAGS) if (e.id == o.id && e.alliance == alliance) map = e;
            // The other hive can tip independently, so our UP latch cannot select its map.
            if (map == null) continue;
            if (!finite(o.x, o.y, o.z) || o.z <= 0) return refuse("Invalid tag 3D", xs.size());
            if (!seen.add(o.id)) return refuse("Duplicate tag", xs.size());
            double forward = o.z * Math.cos(p) + o.y * Math.sin(p);
            double height = HiveCellDetector.CAMERA_HEIGHT_IN + o.z * Math.sin(p) - o.y * Math.cos(p);
            boolean audience = up == Cell.AUDIENCE;
            double mz = audience ? map.audienceZ : map.farZ;
            if (Math.abs(height - mz) > HEIGHT_TOLERANCE_IN) return refuse("Tag height / tip state", xs.size());
            forward += RobotGeometry.cameraForwardIn();
            double left = -o.x + RobotGeometry.cameraLeftIn();
            // CCW from +x: robot left becomes field +y at heading zero.
            xs.add((audience ? map.audienceX : map.farX) - forward * Math.cos(heading) + left * Math.sin(heading));
            ys.add((audience ? map.audienceY : map.farY) - forward * Math.sin(heading) - left * Math.cos(heading));
        }
        int n = xs.size();
        if (n < MIN_TAGS) return refuse("Too few tags", n);
        double x = median(xs), y = median(ys);
        for (int i = 0; i < n; i++)
            if (Math.hypot(xs.get(i)-x, ys.get(i)-y) > MAX_SPREAD_IN) return refuse("Tag spread", n);
        if (!finite(x, y) || x < 0 || y < 0 || x > FieldConstants.FIELD_SIZE_IN || y > FieldConstants.FIELD_SIZE_IN)
            return refuse("Outside field", n);
        double jump = Math.hypot(x-currentX, y-currentY);
        if (jump > MAX_JUMP_IN) return refuse("Jump too large", n);
        return new Fix(true, x, y, jump, n, "Good fix");
    }
    private static boolean finite(double... values) {
        for (double v : values) if (!Double.isFinite(v)) return false;
        return true;
    }
    private static double median(List<Double> values) {
        List<Double> sorted = new ArrayList<>(values);
        Collections.sort(sorted);
        int n = sorted.size();
        return (sorted.get((n-1)/2) + sorted.get(n/2))/2;
    }

    private final List<Fix> stable = new ArrayList<>();
    private long lastFrame;
    private boolean hasFrame;
    private Cell lastCell = Cell.UNKNOWN;
    public String status = "Waiting for tags";
    public void reset(String reason) { stable.clear(); status = reason; }
    /** Repeated polls cannot turn one camera exposure into three independent fixes. */
    public boolean ready(Fix fix, long frame, Cell cell, double speed, double turn, boolean allowed) {
        if (!allowed || !Double.isFinite(speed) || !Double.isFinite(turn)
                || speed > MAX_SPEED_IN_S || Math.abs(turn) > MAX_TURN_RAD_S) {
            reset(allowed ? "Robot moving" : "Path active / disabled"); return false;
        }
        if (!fix.valid) { reset(fix.reason); return false; }
        if (cell != lastCell) { stable.clear(); lastCell = cell; }
        if (hasFrame && lastFrame == frame) return false;
        lastFrame = frame; hasFrame = true;
        for (Fix previous : stable) if (previous.fullReset != fix.fullReset
                || Math.hypot(previous.x-fix.x, previous.y-fix.y) > STABLE_DISTANCE_IN
                || (Double.isFinite(fix.tagHeading) && Math.abs(angleDifference(previous.tagHeading,fix.tagHeading)) > Math.toRadians(HEADING_TRUST_DEG))) {
            stable.clear(); break;
        }
        stable.add(fix);
        int required = fix.fullReset ? FULL_RESET_FRAMES : STABLE_FRAMES;
        status = fix.reason + ": Stable " + stable.size() + "/" + required + " (" + fix.tags + " tags)";
        if (stable.size() < required) return false;
        status = String.format(java.util.Locale.US, "%s jump %.2f in / %.2f deg",
                fix.reason, fix.jump, Math.toDegrees(fix.headingJump));
        stable.clear();
        return true;
    }
}
