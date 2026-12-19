package org.firstinspires.ftc.teamcode.hive;

import org.firstinspires.ftc.teamcode.hive.Alliance;
import org.firstinspires.ftc.teamcode.hive.FieldConstants;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Decides which cell of OUR hive is raised (FAR or AUDIENCE) from the AprilTags under the cells. No hardware
 * types, so it is unit-testable. Call {@link #update(List, Alliance, long)} once per loop.
 *
 * Tag height math. A tag centre sits TAG_ARM_OFFSET_IN along the arm from the pivot and TAG_DROP_IN below the
 * arm centre line (both fitted to field_sim/data/field_model/field_constants.json, section apriltags):
 *   z = HIVE_PIVOT_HEIGHT_IN +- TAG_ARM_OFFSET_IN * sin(TIP_ANGLE_DEG) - TAG_DROP_IN * cos(TIP_ANGLE_DEG)
 *   raised  = 43.95 + 7.135 - 1.299 = 49.79 in
 *   lowered = 43.95 - 7.135 - 1.299 = 35.52 in
 * so the clusters differ by 14.27 in and the midpoint (single-cluster threshold) is 42.65 in.
 *
 * Camera-space point (Limelight: x right, y DOWN, z forward; so up = -y) to height above the tiles, with the
 * camera pitched up by p (camera roll assumed zero):
 *   height = CAMERA_HEIGHT_IN + up * cos(p) + forward * sin(p)
 */
public class HiveCellDetector {

    // ---- camera mount (measure on the robot) ----
    /** Lens height above the tiles, inches. */
    public static double CAMERA_HEIGHT_IN = 13.07; // Dec 12 v4.4 lens height, rounded from 332 mm.
    /** Camera pitch above horizontal, degrees. */
    public static double CAMERA_PITCH_DEG = 24.0; // Dec 12 v4.4 front bracket pitch.

    // ---- tag geometry (from the field CAD) ----
    public static double TAG_ARM_OFFSET_IN = 14.27;
    public static double TAG_DROP_IN = 1.50;

    // ---- decision margins ----
    /** Both clusters, 3D: minimum height difference, inches (true value about 14.3). */
    public static double MIN_SEPARATION_IN = 7.0; // PLACEHOLDER
    /**
     * Both clusters, no 3D: allow deciding from ty alone. Off (12/08): ty is an angle, not a height, so from the far side
     * the lowered near cell can look higher than the raised far cell. Turn on only after checking it on a real field.
     */
    public static boolean ALLOW_TY_ONLY = false;
    /** Both clusters, no 3D: minimum ty difference, degrees. */
    public static double MIN_SEPARATION_TY_DEG = 5.0; // PLACEHOLDER
    /** One cluster: it must be at least this far above or below the midpoint height, inches. */
    public static double SINGLE_CLUSTER_BAND_IN = 4.0; // PLACEHOLDER
    /** New camera frames in a row that must agree before the latched answer changes. */
    public static int DEBOUNCE_FRAMES = 5; // PLACEHOLDER

    /** Raised cell of our hive. */
    public enum Cell { FAR, AUDIENCE, UNKNOWN }

    /** One observed tag. */
    public static final class Tag {
        public final int id;
        /** Vertical angle from the crosshair, degrees, + up. */
        public final double tyDeg;
        public final boolean has3d;
        /** Camera-space offsets, inches: up is along the image vertical, forward along the optical axis. */
        public final double upIn, forwardIn;

        private Tag(int id, double tyDeg, boolean has3d, double upIn, double forwardIn) {
            this.id = id;
            this.tyDeg = tyDeg;
            this.has3d = has3d;
            this.upIn = upIn;
            this.forwardIn = forwardIn;
        }

        /** A tag with only its image angle. */
        public static Tag angleOnly(int id, double tyDeg) {
            return new Tag(id, tyDeg, false, 0, 0);
        }

        /** A tag with a camera-space position. */
        public static Tag with3d(int id, double tyDeg, double upIn, double forwardIn) {
            return new Tag(id, tyDeg, true, upIn, forwardIn);
        }
    }

    private Cell latched = Cell.UNKNOWN;
    private Cell candidate = Cell.UNKNOWN;
    private Cell lastFrame = Cell.UNKNOWN;
    private int streak;
    private long lastFrameId;
    private boolean hasFrame;
    private Alliance alliance;

    /** Height of a raised tag centre above the tiles, inches. */
    public static double raisedTagHeightIn() {
        return tagHeightIn(1);
    }

    /** Height of a lowered tag centre above the tiles, inches. */
    public static double loweredTagHeightIn() {
        return tagHeightIn(-1);
    }

    private static double tagHeightIn(int sign) {
        double a = Math.toRadians(FieldConstants.TIP_ANGLE_DEG);
        return FieldConstants.HIVE_PIVOT_HEIGHT_IN + sign * TAG_ARM_OFFSET_IN * Math.sin(a) - TAG_DROP_IN * Math.cos(a);
    }

    /** Height above the tiles of a tag that has 3D data, inches. */
    static double floorHeightIn(Tag t) {
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        return CAMERA_HEIGHT_IN + t.upIn * Math.cos(p) + t.forwardIn * Math.sin(p);
    }

    /** What this one frame says, with no memory. Tags of the other alliance are ignored. */
    public static Cell decide(List<Tag> tags, Alliance alliance) {
        if (tags == null || alliance == null) {
            return Cell.UNKNOWN;
        }
        boolean red = alliance == Alliance.RED;
        List<Tag> far = cluster(tags, red ? FieldConstants.RED_FAR_TAG_IDS : FieldConstants.BLUE_FAR_TAG_IDS);
        List<Tag> aud = cluster(tags, red ? FieldConstants.RED_AUDIENCE_TAG_IDS : FieldConstants.BLUE_AUDIENCE_TAG_IDS);

        if (!far.isEmpty() && !aud.isEmpty()) {
            Double farH = height(far);
            Double audH = height(aud);
            if (farH != null && audH != null) {
                return compare(farH - audH, MIN_SEPARATION_IN);
            }
            return ALLOW_TY_ONLY ? compare(meanTy(far) - meanTy(aud), MIN_SEPARATION_TY_DEG) : Cell.UNKNOWN;
        }
        if (far.isEmpty() && aud.isEmpty()) {
            return Cell.UNKNOWN;
        }
        // One cluster. Without a range, ty cannot tell a near low tag from a far high one.
        boolean seeingFar = !far.isEmpty();
        Double h = height(seeingFar ? far : aud);
        if (h == null) {
            return Cell.UNKNOWN;
        }
        double aboveMid = h - (raisedTagHeightIn() + loweredTagHeightIn()) / 2.0;
        if (Math.abs(aboveMid) < SINGLE_CLUSTER_BAND_IN) {
            return Cell.UNKNOWN;
        }
        // Exactly one cell is raised, so a lowered cluster means the other one is up.
        return (aboveMid > 0) == seeingFar ? Cell.FAR : Cell.AUDIENCE;
    }

    private static Cell compare(double farMinusAudience, double margin) {
        if (Math.abs(farMinusAudience) < margin) {
            return Cell.UNKNOWN;
        }
        return farMinusAudience > 0 ? Cell.FAR : Cell.AUDIENCE;
    }

    private static List<Tag> cluster(List<Tag> tags, int[] ids) {
        List<Tag> out = new ArrayList<>();
        for (Tag t : tags) {
            for (int id : ids) {
                if (t != null && t.id == id) {
                    out.add(t);
                }
            }
        }
        return out;
    }

    /** Median floor height of the tags that have 3D data, or null if none do. */
    private static Double height(List<Tag> tags) {
        List<Double> h = new ArrayList<>();
        for (Tag t : tags) {
            if (t.has3d) {
                h.add(floorHeightIn(t));
            }
        }
        if (h.isEmpty()) {
            return null;
        }
        Collections.sort(h);
        int n = h.size();
        return (h.get((n - 1) / 2) + h.get(n / 2)) / 2.0;
    }

    private static double meanTy(List<Tag> tags) {
        double sum = 0;
        for (Tag t : tags) {
            sum += t.tyDeg;
        }
        return sum / tags.size();
    }

    /**
     * Feed one loop's observations.
     *
     * @param tags    tags in the current camera frame; empty if the frame has none; null if there is no frame
     *                (no camera, stale or failed read), which changes nothing
     * @param frameId identifies the camera frame; a repeat of the previous id is not counted again
     */
    public void update(List<Tag> tags, Alliance alliance, long frameId) {
        if (alliance != this.alliance) {
            reset(); // the latched answer belongs to the other hive
            this.alliance = alliance;
        }
        if (tags == null || (hasFrame && frameId == lastFrameId)) {
            return;
        }
        hasFrame = true;
        lastFrameId = frameId;
        lastFrame = decide(tags, alliance);
        if (lastFrame == Cell.UNKNOWN) {
            candidate = Cell.UNKNOWN;
            streak = 0;
            return;
        }
        streak = lastFrame == candidate ? streak + 1 : 1;
        candidate = lastFrame;
        if (streak >= DEBOUNCE_FRAMES) {
            latched = candidate;
        }
    }

    /** The debounced answer; kept when the tags disappear. UNKNOWN only until the first latch after a reset. */
    public Cell latched() {
        return latched;
    }

    /** TRUE = far cell up, FALSE = audience cell up, null = not known yet (leave the current setting alone). */
    public Boolean farCellUp() {
        return latched == Cell.UNKNOWN ? null : latched == Cell.FAR;
    }

    /** Forget everything. */
    public void reset() {
        latched = Cell.UNKNOWN;
        candidate = Cell.UNKNOWN;
        lastFrame = Cell.UNKNOWN;
        streak = 0;
        hasFrame = false;
    }

    /** Short telemetry line. */
    public String status() {
        return "up=" + latched + " frame=" + lastFrame + " streak=" + Math.min(streak, DEBOUNCE_FRAMES) + "/" + DEBOUNCE_FRAMES;
    }
}
