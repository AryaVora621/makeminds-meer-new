package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Finds which Limelight pipeline sees AprilTags without needing the Limelight web page: it steps through
 * pipelines 0 to 9, waits for each to settle and lists its type and the tag IDs it reports. Point the camera at the
 * hive tags from about 4 ft away. Nothing on the robot moves.
 */
@TeleOp(name = "Limelight Pipeline Scan", group = "Test")
public class LimelightPipelineScan extends LinearOpMode {
    static final int PIPELINES = 10;
    static final double SETTLE_S = 1.5; // a pipeline switch takes a moment before results belong to the new one

    @Override
    public void runOpMode() {
        Limelight3A limelight;
        try {
            limelight = hardwareMap.get(Limelight3A.class, HardwareNames.LIMELIGHT);
        } catch (Exception e) {
            telemetry.addLine("No device named '" + HardwareNames.LIMELIGHT + "' in the active robot config.");
            telemetry.update();
            waitForStart();
            return;
        }
        limelight.setPollRateHz(50);
        limelight.start();
        String[] rows = new String[PIPELINES];
        for (int i = 0; i < PIPELINES; i++) rows[i] = "not scanned yet";
        telemetry.addLine("Point the Limelight at the hive tags (about 4 ft away), then press PLAY.");
        telemetry.update();
        waitForStart();

        int pipeline = 0;
        limelight.pipelineSwitch(pipeline);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()) {
            if (timer.seconds() >= SETTLE_S) {
                rows[pipeline] = describe(limelight);
                pipeline = (pipeline + 1) % PIPELINES;
                limelight.pipelineSwitch(pipeline);
                timer.reset();
            }
            telemetry.addData("Scanning pipeline", pipeline);
            for (int i = 0; i < PIPELINES; i++) telemetry.addData("P" + i, rows[i]);
            telemetry.addLine("Use the pipeline whose row lists tag IDs (30 to 45 for the hive).");
            telemetry.update();
        }
        limelight.stop();
    }

    private String describe(Limelight3A limelight) {
        try {
            LLStatus status = limelight.getStatus();
            LLResult result = limelight.getLatestResult();
            StringBuilder out = new StringBuilder();
            out.append("type=").append(status.getPipelineType()).append(" fps=").append((int) status.getFps());
            if (result == null) return out.append(" no result").toString();
            out.append(result.isValid() ? " valid" : " not valid");
            StringBuilder ids = new StringBuilder();
            for (LLResultTypes.FiducialResult f : result.getFiducialResults()) ids.append(f.getFiducialId()).append(' ');
            out.append(ids.length() == 0 ? " tags: none" : " tags: " + ids.toString().trim());
            return out.toString();
        } catch (Exception e) {
            return "error: " + e.getClass().getSimpleName();
        }
    }
}
