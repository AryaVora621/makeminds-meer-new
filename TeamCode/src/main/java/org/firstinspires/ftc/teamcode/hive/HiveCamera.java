package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.HardwareNames;
import java.util.ArrayList;
import java.util.List;

/** Adapter ported from Sigmaz; moving hive tags are deliberately never used as fixed field localization. */
public final class HiveCamera {
    // Found on the robot 2026-12-19 with Limelight Pipeline Inspect: 0, 1 and 8 are AprilTag pipelines and only 8
    // (exposure 622, no ID filter, 92 fps) actually reported the hive tags in the practice space lighting.
    public static int PIPELINE = 8;
    public static double MAX_STALENESS_MS = 250;
    private final Limelight3A camera;
    public String tagsSeen = "none";
    public boolean fresh;
    public long frameId;
    public final List<Relocalizer.Observation> observations = new ArrayList<>();
    public final List<TagAngles.Observation> angles = new ArrayList<>();
    private HiveCamera(Limelight3A camera) { this.camera = camera; }
    public static HiveCamera tryCreate(HardwareMap map) {
        Limelight3A camera = null;
        try {
            camera = map.get(Limelight3A.class, HardwareNames.LIMELIGHT);
            camera.pipelineSwitch(PIPELINE);
            camera.start();
            return new HiveCamera(camera);
        } catch (Exception e) {
            if (camera != null) try { camera.stop(); } catch (Exception ignored) {}
            return null;
        }
    }
    public void update(HiveCellDetector detector, Alliance alliance) {
        fresh = false;
        observations.clear();
        angles.clear();
        tagsSeen = "stale/no frame";
        try {
            LLResult r = camera.getLatestResult();
            if (r == null || r.getStaleness() > MAX_STALENESS_MS) return;
            List<HiveCellDetector.Tag> tags = new ArrayList<>();
            StringBuilder ids = new StringBuilder();
            if (r.isValid()) for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                angles.add(new TagAngles.Observation(f.getFiducialId(), f.getTargetXDegrees(), f.getTargetYDegrees()));
                ids.append(String.format(java.util.Locale.US, "%d tx=%.1f ty=%.1f; ",
                        f.getFiducialId(), f.getTargetXDegrees(), f.getTargetYDegrees()));
                Pose3D pose = null;
                // Optional 3D must not prevent angle-only pipelines from producing a usable frame.
                try { pose = f.getTargetPoseCameraSpace(); } catch (Exception ignored) {}
                Position p = pose == null ? null : pose.getPosition();
                if (p != null && p.z > 0 && Double.isFinite(p.z) && Double.isFinite(p.y)) {
                    Position in = p.toUnit(DistanceUnit.INCH);
                    observations.add(new Relocalizer.Observation(f.getFiducialId(), in.x, in.y, in.z));
                    tags.add(HiveCellDetector.Tag.with3d(f.getFiducialId(), f.getTargetYDegrees(), -in.y, in.z));
                } else tags.add(HiveCellDetector.Tag.angleOnly(f.getFiducialId(), f.getTargetYDegrees()));
            }
            frameId = Double.doubleToLongBits(r.getTimestamp());
            detector.update(tags, alliance, frameId);
            String running = "";
            try {
                com.qualcomm.hardware.limelightvision.LLStatus status = camera.getStatus();
                running = " [pipeline " + status.getPipelineIndex() + " " + status.getPipelineType()
                        + (r.isValid() ? "" : ", result not valid") + "]";
            } catch (Exception ignored) {}
            tagsSeen = (ids.length() == 0 ? "none" : ids.toString()) + running;
            fresh = true;
        } catch (Exception ignored) {
            // A failed camera read must not interrupt driver controls.
        }
    }
    public void stop() { try { camera.stop(); } catch (Exception ignored) {} }
}
