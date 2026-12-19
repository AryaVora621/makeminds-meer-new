package org.firstinspires.ftc.teamcode.hive;

import java.util.*;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;

/** State-dependent ray intersection, without requiring Limelight 3D poses. */
public final class TagAngles {
    public static double SCORE_MARGIN_IN = 2, FACING_MARGIN_IN = 0.1;
    public static int DEBOUNCE_FRAMES = 3;
    public static boolean TIP_INFERENCE_ENABLED = true;
    public static double TIP_INFER_S = 0.6;
    public static double FOV_MARGIN_DEG = 3, MAX_VIEW_RANGE_IN = 90;
    public static final double HORIZONTAL_FOV_DEG = 54.5, VERTICAL_FOV_DEG = 42;
    public static final class Observation {
        public final int id;
        public final double tx, ty;
        public Observation(int id, double tx, double ty) { this.id = id; this.tx = tx; this.ty = ty; }
    }
    public static final class Hypothesis {
        public final Cell cell;
        public final boolean possible;
        public final double x, y, score;
        public final String reason;
        public final List<Relocalizer.Observation> positions;
        private Hypothesis(Cell c, boolean ok, double x, double y, double score, String reason,
                           List<Relocalizer.Observation> positions) {
            cell = c; possible = ok; this.x = x; this.y = y; this.score = score;
            this.reason = reason; this.positions = positions;
        }
    }
    private static Hypothesis no(Cell c, String why) {
        return new Hypothesis(c, false, 0, 0, Double.POSITIVE_INFINITY, why, Collections.emptyList());
    }
    public static TagMap.Entry entry(int id, Alliance alliance) {
        for (TagMap.Entry e : TagMap.TAGS) if (e.id == id && e.alliance == alliance) return e;
        return null;
    }
    public static boolean facing(TagMap.Entry e, Cell c, double cameraY) {
        double y = c == Cell.AUDIENCE ? e.audienceY : e.farY;
        double z = c == Cell.AUDIENCE ? e.audienceZ : e.farZ;
        return e.normalY(c) * (cameraY - y) + TagMap.NORMAL_Z * (HiveCellDetector.CAMERA_HEIGHT_IN - z) > FACING_MARGIN_IN;
    }
    private static double median(List<Double> values) {
        List<Double> a = new ArrayList<>(values); Collections.sort(a);
        return (a.get((a.size()-1)/2) + a.get(a.size()/2)) / 2;
    }
    public static Hypothesis solve(List<Observation> obs, Alliance alliance, Cell c, Point odometry, double h) {
        if (c == Cell.UNKNOWN || odometry == null || !odometry.finite() || !Double.isFinite(h)
                || !RobotGeometry.ready()) return no(c, "Invalid pose/state");
        List<Double> xs = new ArrayList<>(), ys = new ArrayList<>();
        List<Relocalizer.Observation> positions = new ArrayList<>();
        Set<Integer> ids = new HashSet<>();
        double pitch = Math.toRadians(HiveCellDetector.CAMERA_PITCH_DEG);
        if (obs != null) for (Observation o : obs) {
            TagMap.Entry e = entry(o.id, alliance);
            if (e == null) continue;
            if (!ids.add(o.id)) return no(c, "Duplicate ID");
            if (!Double.isFinite(o.tx) || !Double.isFinite(o.ty) || Math.abs(o.tx) >= 89 || Math.abs(o.ty) >= 89)
                return no(c, "Invalid angles");
            double right = Math.tan(Math.toRadians(o.tx)), up = Math.tan(Math.toRadians(o.ty));
            double dz = Math.sin(pitch) + up * Math.cos(pitch);
            double height = (c == Cell.AUDIENCE ? e.audienceZ : e.farZ) - HiveCellDetector.CAMERA_HEIGHT_IN;
            double scale = height / dz;
            if (!Double.isFinite(scale) || scale <= 0) return no(c, "Ray behind camera");
            double forward = scale * (Math.cos(pitch) - up * Math.sin(pitch)) + RobotGeometry.cameraForwardIn();
            double left = -right * scale + RobotGeometry.cameraLeftIn();
            double x = (c == Cell.AUDIENCE ? e.audienceX : e.farX) - forward * Math.cos(h) + left * Math.sin(h);
            double y = (c == Cell.AUDIENCE ? e.audienceY : e.farY) - forward * Math.sin(h) - left * Math.cos(h);
            double cameraY = y + RobotGeometry.cameraForwardIn() * Math.sin(h) + RobotGeometry.cameraLeftIn() * Math.cos(h);
            if (!Double.isFinite(x) || !Double.isFinite(y) || !facing(e, c, cameraY)) return no(c, "Back of tag");
            xs.add(x); ys.add(y);
            positions.add(new Relocalizer.Observation(o.id, right * scale, -up * scale, scale));
        }
        if (xs.isEmpty()) return no(c, "No alliance tags");
        double x = median(xs), y = median(ys), spread = 0;
        for (int i = 0; i < xs.size(); i++) spread = Math.max(spread, Math.hypot(xs.get(i)-x, ys.get(i)-y));
        for (Observation o : obs) {
            TagMap.Entry e = entry(o.id, alliance);
            if (e != null && !facing(e, c, y + RobotGeometry.cameraForwardIn()*Math.sin(h) + RobotGeometry.cameraLeftIn()*Math.cos(h)))
                return no(c, "Median sees back of tag");
        }
        return new Hypothesis(c, true, x, y, spread + Math.hypot(x-odometry.x, y-odometry.y),
                String.format(java.util.Locale.US, "spread %.1f, odom %.1f", spread, Math.hypot(x-odometry.x, y-odometry.y)), positions);
    }
    public static int expectedVisible(Alliance alliance, Cell c, Point robot, double h) {
        if (c == Cell.UNKNOWN || robot == null || !robot.finite() || !Double.isFinite(h)) return 0;
        int n = 0;
        double p = Math.toRadians(HiveCellDetector.CAMERA_PITCH_DEG);
        double cameraY = robot.y + RobotGeometry.cameraForwardIn()*Math.sin(h) + RobotGeometry.cameraLeftIn()*Math.cos(h);
        for (TagMap.Entry e : TagMap.TAGS) if (e.alliance == alliance && facing(e,c,cameraY)) {
            double dx = (c == Cell.AUDIENCE ? e.audienceX : e.farX)-robot.x;
            double dy = (c == Cell.AUDIENCE ? e.audienceY : e.farY)-robot.y;
            double f = dx*Math.cos(h)+dy*Math.sin(h)-RobotGeometry.cameraForwardIn();
            double left = -dx*Math.sin(h)+dy*Math.cos(h)-RobotGeometry.cameraLeftIn();
            double z = (c == Cell.AUDIENCE ? e.audienceZ : e.farZ)-HiveCellDetector.CAMERA_HEIGHT_IN;
            double depth = f*Math.cos(p)+z*Math.sin(p), up = z*Math.cos(p)-f*Math.sin(p);
            if (depth > 0 && Math.sqrt(f*f+left*left+z*z) < MAX_VIEW_RANGE_IN
                    && Math.abs(Math.toDegrees(Math.atan2(-left,depth))) < HORIZONTAL_FOV_DEG/2-FOV_MARGIN_DEG
                    && Math.abs(Math.toDegrees(Math.atan2(up,depth))) < VERTICAL_FOV_DEG/2-FOV_MARGIN_DEG) n++;
        }
        return n;
    }
    private Cell latched = Cell.UNKNOWN, candidate = Cell.UNKNOWN;
    private int streak;
    private long lastFrame;
    private boolean hasFrame, armed;
    private double missingSince = Double.NaN;
    public String source = "DEFAULT", status = "Waiting for angle tags";
    public Hypothesis winner;
    public Cell latched() { return latched; }
    public void reset() { latched = candidate = Cell.UNKNOWN; streak = 0; hasFrame = armed = false; missingSince = Double.NaN; winner = null; source = "DEFAULT"; }
    public void stale() { missingSince = Double.NaN; streak = 0; armed = false; winner = null; status = "Camera stale/missing"; }
    public void update(List<Observation> obs, Alliance alliance, Point robot, double h, long frame, double now) {
        if (hasFrame && frame == lastFrame) return;
        hasFrame = true; lastFrame = frame;
        Hypothesis a = solve(obs,alliance,Cell.AUDIENCE,robot,h), f = solve(obs,alliance,Cell.FAR,robot,h);
        winner = a.possible && (!f.possible || a.score + SCORE_MARGIN_IN < f.score) ? a
                : f.possible && (!a.possible || f.score + SCORE_MARGIN_IN < a.score) ? f : null;
        status = "AUD " + a.reason + "; FAR " + f.reason + "; winner " + (winner == null ? "ambiguous/none" : winner.cell);
        int seen = 0;
        if (obs != null) for (Observation o : obs) if (entry(o.id, alliance) != null) seen++;
        if (winner != null) {
            streak = candidate == winner.cell ? streak+1 : 1; candidate = winner.cell;
            if (streak >= DEBOUNCE_FRAMES) { latched = candidate; source = "TAGS"; }
        } else { candidate = Cell.UNKNOWN; streak = 0; }
        if (seen > 0) {
            missingSince = Double.NaN;
            armed = winner != null && winner.cell == latched;
        } else if (TIP_INFERENCE_ENABLED && armed && expectedVisible(alliance,latched,robot,h) >= 2) {
            if (Double.isNaN(missingSince)) missingSince = now;
            if (now - missingSince >= TIP_INFER_S) {
                latched = latched == Cell.AUDIENCE ? Cell.FAR : Cell.AUDIENCE;
                source = "TIP INFERRED"; armed = false; missingSince = Double.NaN;
            }
        } else { missingSince = Double.NaN; armed = false; }
    }
}
