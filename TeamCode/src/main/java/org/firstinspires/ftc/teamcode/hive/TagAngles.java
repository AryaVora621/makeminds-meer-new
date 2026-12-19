package org.firstinspires.ftc.teamcode.hive;

import java.util.*;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;

/** State-dependent ray intersection, without requiring Limelight 3D poses. */
public final class TagAngles {
    public static double SCORE_MARGIN_IN = 2, FACING_MARGIN_IN = 0.1;
    // Robot run 2026-12-19: the UP cell sometimes flipped wrongly. More agreeing frames before a latch change, and
    // no tip inference while the robot moves (at exposure 1476 the tags blur out when driving, which looked like a tip).
    public static int DEBOUNCE_FRAMES = 6;
    /** Set every loop by the OpMode: false while the robot is moving. */
    public boolean inferenceAllowed = true;
    public static boolean TIP_INFERENCE_ENABLED = true;
    public static boolean PITCH_TRIM_ENABLED = true;
    public static double TIP_INFER_S = 1.5;
    // Robot run 2026-12-19: right under the lowered cell the robot shuttled back and forth, because steep close-up
    // views were solved as the wrong cell. Two guards: no solving from tags seen steeper than this (too close), and
    // the tag spacing must agree with the assumed height (a wrong height stretches or shrinks the pattern by 1.6x).
    public static double SIDE_DEADBAND_IN = 10, STRONG_RMS_IN = 2.5;
    public static double MAX_ELEVATION_DEG = 40, SCALE_TOLERANCE = 0.18, SCALE_MIN_BASELINE_IN = 5;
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
        public final double x, y, heading, score, rms, baseline, pitchTrim;
        public final int tags;
        public final String reason;
        public final List<Relocalizer.Observation> positions;
        private Hypothesis(Cell c, boolean ok, double x, double y, double score, String reason,
                           List<Relocalizer.Observation> positions, double heading, double baseline, double trim) {
            cell = c; possible = ok; this.x = x; this.y = y; this.score = score;
            this.reason = reason; this.positions = positions;
            this.heading = heading; this.rms = score; this.baseline = baseline;
            this.pitchTrim = trim; this.tags = positions.size();
        }
    }
    private static Hypothesis no(Cell c, String why) {
        return new Hypothesis(c, false, 0, 0, Double.POSITIVE_INFINITY, why, Collections.emptyList(), Double.NaN, 0, 0);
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
    public static Hypothesis solve(List<Observation> obs, Alliance alliance, Cell c, Point odometry, double h) {
        if (c == null || c == Cell.UNKNOWN || alliance == null || !RobotGeometry.ready())
            return no(c, "Invalid pose/state");
        Set<Double> heights = new HashSet<>();
        if (obs != null) for (Observation o : obs) {
            if (o == null) return no(c, "Invalid angles");
            TagMap.Entry e = entry(o.id, alliance);
            if (e != null) heights.add(c == Cell.AUDIENCE ? e.audienceZ : e.farZ);
        }
        if (obs != null) for (Observation o : obs)
            if (o != null && entry(o.id, alliance) != null
                    && HiveCellDetector.CAMERA_PITCH_DEG + o.ty > MAX_ELEVATION_DEG) return no(c, "Tags too close (steep view)");
        Hypothesis best = fit(obs, alliance, c, 0);
        if (PITCH_TRIM_ENABLED && heights.size() > 1) for (int i = -12; i <= 12; i++) {
            Hypothesis trial = fit(obs, alliance, c, i * 0.25);
            if ((trial.possible && !best.possible)
                    || (trial.possible == best.possible && trial.rms < best.rms - 1e-12)) best = trial;
        }
        return best;
    }
    private static Hypothesis fit(List<Observation> obs, Alliance alliance, Cell c, double trim) {
        List<double[]> pairs = new ArrayList<>();
        List<Relocalizer.Observation> positions = new ArrayList<>();
        Set<Integer> ids = new HashSet<>();
        double pitch = Math.toRadians(HiveCellDetector.CAMERA_PITCH_DEG + trim);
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
            pairs.add(new double[]{forward, left, c == Cell.AUDIENCE ? e.audienceX : e.farX,
                    c == Cell.AUDIENCE ? e.audienceY : e.farY});
            positions.add(new Relocalizer.Observation(o.id, right * scale, -up * scale, scale));
        }
        int n = pairs.size();
        if (n < 2) return no(c, "Too few tags");
        double vf = 0, vl = 0, fx = 0, fy = 0;
        for (double[] v : pairs) { vf += v[0]/n; vl += v[1]/n; fx += v[2]/n; fy += v[3]/n; }
        double dot = 0, cross = 0, baseline = 0;
        for (double[] v : pairs) {
            dot += (v[0]-vf)*(v[2]-fx) + (v[1]-vl)*(v[3]-fy);
            cross += (v[0]-vf)*(v[3]-fy) - (v[1]-vl)*(v[2]-fx);
            for (double[] w : pairs) baseline = Math.max(baseline, Math.hypot(v[2]-w[2],v[3]-w[3]));
        }
        if (Math.hypot(dot,cross) < 1e-9) return no(c, "Degenerate baseline");
        double spread = 0;
        for (double[] v : pairs) spread += Math.pow(v[0]-vf,2) + Math.pow(v[1]-vl,2);
        // Best-fit size of the seen pattern against the real one: 1.0 when the assumed tag height is right.
        double patternScale = spread < 1e-9 ? 1 : Math.hypot(dot,cross) / spread;
        if (baseline >= SCALE_MIN_BASELINE_IN && Math.abs(patternScale - 1) > SCALE_TOLERANCE)
            return no(c, String.format(java.util.Locale.US, "Tag spacing does not fit this height (scale %.2f)", patternScale));
        // CCW heading maps robot forward/left into field x/y, without scale or odometry.
        double h = Math.atan2(cross,dot), co = Math.cos(h), si = Math.sin(h);
        double x = fx-co*vf+si*vl, y = fy-si*vf-co*vl, squared = 0;
        double cameraY = y + RobotGeometry.cameraForwardIn()*si + RobotGeometry.cameraLeftIn()*co;
        boolean frontFacing = true;
        for (int i = 0; i < n; i++) {
            double[] v = pairs.get(i);
            squared += Math.pow(x+co*v[0]-si*v[1]-v[2],2) + Math.pow(y+si*v[0]+co*v[1]-v[3],2);
            if (!facing(entry(positions.get(i).id,alliance),c,cameraY)) frontFacing = false;
        }
        double rms = Math.sqrt(squared/n);
        if (!Double.isFinite(rms)) return no(c, "Invalid fit");
        return new Hypothesis(c, frontFacing, x, y, rms,
                (frontFacing ? "" : "Back of tag; ") + String.format(java.util.Locale.US, "RMS %.2f pose (%.2f, %.2f, %.2f deg) trim %+.2f deg",
                        rms,x,y,Math.toDegrees(h),trim), positions, h, baseline, trim);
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
        // Our tags only face the side whose cell is up, so a sighting from the audience half means AUDIENCE and from
        // the far half means FAR. Odometry would have to be off by feet to get the half wrong, so a solve that
        // disagrees is dropped, unless it is strong enough to mean odometry itself is lost (3+ tags at two heights).
        String sideNote = "";
        if (winner != null && robot != null && robot.finite() && Math.abs(robot.y - 72) > SIDE_DEADBAND_IN) {
            Cell side = robot.y < 72 ? Cell.AUDIENCE : Cell.FAR;
            Set<Double> seenHeights = new HashSet<>();
            if (obs != null) for (Observation o : obs) {
                TagMap.Entry e = o == null ? null : entry(o.id, alliance);
                if (e != null) seenHeights.add(winner.cell == Cell.AUDIENCE ? e.audienceZ : e.farZ);
            }
            boolean strong = winner.tags >= 3 && seenHeights.size() > 1 && winner.rms <= STRONG_RMS_IN;
            if (winner.cell != side && !strong) { sideNote = " (dropped: robot is on the " + side + " side)"; winner = null; }
        }
        status = "AUD " + a.reason + "; FAR " + f.reason + "; winner " + (winner == null ? "ambiguous/none" : winner.cell) + sideNote;
        int seen = 0;
        if (obs != null) for (Observation o : obs) if (entry(o.id, alliance) != null) seen++;
        if (winner != null) {
            streak = candidate == winner.cell ? streak+1 : 1; candidate = winner.cell;
            if (streak >= DEBOUNCE_FRAMES) { latched = candidate; source = "TAGS"; }
        } else { candidate = Cell.UNKNOWN; streak = 0; }
        if (seen > 0) {
            missingSince = Double.NaN;
            armed = winner != null && winner.cell == latched;
        } else if (!inferenceAllowed) {
            // Moving: keep the arming from the last good sighting, but do not count blurred-out frames as a tip.
            missingSince = Double.NaN;
        } else if (TIP_INFERENCE_ENABLED && armed && expectedVisible(alliance,latched,robot,h) >= 2) {
            if (Double.isNaN(missingSince)) missingSince = now;
            if (now - missingSince >= TIP_INFER_S) {
                latched = latched == Cell.AUDIENCE ? Cell.FAR : Cell.AUDIENCE;
                // Stay armed: nothing is expected in view from this side for the new cell, so no counting happens here.
                // If the robot then reaches the other side and still sees no tags, the guess was wrong and flips back.
                source = "TIP INFERRED"; missingSince = Double.NaN;
            }
        } else if (!"TIP INFERRED".equals(source)) { missingSince = Double.NaN; armed = false; }
        else missingSince = Double.NaN;
    }
}
