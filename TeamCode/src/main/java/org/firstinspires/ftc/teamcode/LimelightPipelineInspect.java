package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.lang.reflect.Field;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Iterator;
import java.util.List;

/**
 * Live view of one Limelight pipeline plus its stored settings, read through the Control Hub because the Limelight
 * web page cannot be reached over robot Wi-Fi. Reading changes nothing. The bumpers and Y/A DO change the active
 * pipeline's exposure and gain on the Limelight and save them, for when the tags are too dark to be found.
 *
 *   dpad left / right   previous / next pipeline (0 to 9)
 *   B                   read that pipeline's settings from the Limelight
 *   dpad up / down      scroll the settings
 *   right / left bumper exposure x1.5 / divided by 1.5 (press B first so the current value is known)
 *   Y / A               sensor gain +3 / -3
 */
@TeleOp(name = "Limelight Pipeline Inspect", group = "Test")
public class LimelightPipelineInspect extends LinearOpMode {
    // Only settings that decide whether an AprilTag is found; the full file is several screens long.
    static final String[] INTERESTING = {"fiducial", "pipeline_type", "pipeline_res", "exposure", "gain", "crop",
            "flip", "orient", "black_level", "image_source", "desc"};
    static final int ROWS = 12;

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
        int pipeline = 0, scroll = 0;
        limelight.pipelineSwitch(pipeline);
        List<String> settings = new ArrayList<>();
        settings.add("press B to read this pipeline's settings");
        boolean leftWas = false, rightWas = false, bWas = false, upWas = false, downWas = false;
        boolean rbWas = false, lbWas = false, yWas = false, aWas = false;
        String lastWrite = "none";
        telemetry.addLine("Hold a hive tag 2 to 3 ft straight in front of the camera, then press PLAY.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right, b = gamepad1.b;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            if ((left && !leftWas) || (right && !rightWas)) {
                pipeline = (pipeline + (right ? 1 : 9)) % 10;
                limelight.pipelineSwitch(pipeline);
                settings.clear(); settings.add("press B to read this pipeline's settings"); scroll = 0;
            }
            if (b && !bWas) { settings = readSettings(limelight, pipeline); scroll = 0; }
            boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper, y = gamepad1.y, a = gamepad1.a;
            String change = null;
            if (Double.isFinite(exposure) && rb && !rbWas) change = "{\"exposure\": " + clamp(exposure * 1.5, 10, 3300) + "}";
            if (Double.isFinite(exposure) && lb && !lbWas) change = "{\"exposure\": " + clamp(exposure / 1.5, 10, 3300) + "}";
            if (Double.isFinite(gain) && y && !yWas) change = "{\"sensor_gain\": " + clamp(gain + 3, 0, 40) + "}";
            if (Double.isFinite(gain) && a && !aWas) change = "{\"sensor_gain\": " + clamp(gain - 3, 0, 40) + "}";
            if ((rb && !rbWas || lb && !lbWas || y && !yWas || a && !aWas) && change == null) lastWrite = "press B first";
            if (change != null) {
                lastWrite = change + " -> " + write(limelight, change);
                // Read back so the screen shows what the Limelight really stored, not what was asked for.
                settings = readSettings(limelight, pipeline);
            }
            rbWas = rb; lbWas = lb; yWas = y; aWas = a;
            if (down && !downWas) scroll = Math.min(Math.max(0, settings.size() - ROWS), scroll + ROWS / 2);
            if (up && !upWas) scroll = Math.max(0, scroll - ROWS / 2);
            leftWas = left; rightWas = right; bWas = b; upWas = up; downWas = down;

            telemetry.addData("Pipeline", "%d (dpad left/right)", pipeline);
            try {
                LLStatus status = limelight.getStatus();
                telemetry.addData("Running", "index %d type %s fps %d", status.getPipelineIndex(),
                        status.getPipelineType(), (int) status.getFps());
                LLResult r = limelight.getLatestResult();
                if (r == null) telemetry.addData("Result", "none yet");
                else {
                    StringBuilder tags = new StringBuilder();
                    for (LLResultTypes.FiducialResult f : r.getFiducialResults())
                        tags.append(String.format(java.util.Locale.US, "%d(tx %.0f ty %.0f) ", f.getFiducialId(),
                                f.getTargetXDegrees(), f.getTargetYDegrees()));
                    telemetry.addData("Result", "%s, %.0f ms old", r.isValid() ? "valid" : "not valid", (double) r.getStaleness());
                    telemetry.addData("Tags", tags.length() == 0 ? "none" : tags.toString());
                }
            } catch (Exception e) {
                telemetry.addData("Live read error", e.getClass().getSimpleName());
            }
            telemetry.addData("Exposure / gain", "%s / %s  (bumpers, Y/A; last write: %s)",
                    Double.isFinite(exposure) ? String.valueOf(exposure) : "?", Double.isFinite(gain) ? String.valueOf(gain) : "?", lastWrite);
            telemetry.addLine("--- settings (B to read, dpad up/down to scroll) ---");
            for (int i = scroll; i < Math.min(settings.size(), scroll + ROWS); i++) telemetry.addLine(settings.get(i));
            telemetry.update();
        }
        limelight.stop();
    }

    private double exposure = Double.NaN, gain = Double.NaN;
    private static double clamp(double v, double lo, double hi) { return Math.round(Math.max(lo, Math.min(hi, v))); }

    /** The SDK keeps the Limelight's address private, so it is read by reflection rather than guessed. */
    private static String base(Limelight3A limelight) throws Exception {
        Field field = Limelight3A.class.getDeclaredField("baseUrl");
        field.setAccessible(true);
        return (String) field.get(limelight);
    }

    /** Partial update of the ACTIVE pipeline; flush=1 saves it on the Limelight. */
    private String write(Limelight3A limelight, String json) {
        try {
            HttpURLConnection c = (HttpURLConnection) new URL(base(limelight) + "/update-pipeline?flush=1").openConnection();
            c.setConnectTimeout(1500); c.setReadTimeout(2500);
            c.setRequestMethod("POST"); c.setDoOutput(true);
            c.setRequestProperty("Content-Type", "application/json");
            c.getOutputStream().write(json.getBytes("UTF-8"));
            int code = c.getResponseCode();
            c.disconnect();
            return "HTTP " + code;
        } catch (Exception e) {
            return "failed: " + e.getClass().getSimpleName();
        }
    }

    private List<String> readSettings(Limelight3A limelight, int index) {
        List<String> out = new ArrayList<>();
        exposure = Double.NaN; gain = Double.NaN;
        try {
            String base = base(limelight);
            HttpURLConnection c = (HttpURLConnection) new URL(base + "/pipeline-atindex?index=" + index).openConnection();
            c.setConnectTimeout(1500); c.setReadTimeout(2500);
            StringBuilder body = new StringBuilder();
            try (BufferedReader reader = new BufferedReader(new InputStreamReader(c.getInputStream()))) {
                String line;
                while ((line = reader.readLine()) != null) body.append(line);
            } finally { c.disconnect(); }
            JSONObject json = new JSONObject(body.toString());
            exposure = json.optDouble("exposure", Double.NaN);
            gain = json.optDouble("sensor_gain", Double.NaN);
            List<String> keys = new ArrayList<>();
            for (Iterator<String> it = json.keys(); it.hasNext(); ) keys.add(it.next());
            Collections.sort(keys);
            for (String key : keys) for (String want : INTERESTING) if (key.contains(want)) {
                String value = String.valueOf(json.opt(key));
                out.add(key + " = " + (value.length() > 40 ? value.substring(0, 40) + "..." : value));
                break;
            }
            if (out.isEmpty()) out.add("read " + keys.size() + " settings but none matched: " + body.substring(0, Math.min(120, body.length())));
        } catch (Exception e) {
            out.add("could not read settings: " + e.getClass().getSimpleName() + " " + e.getMessage());
        }
        return out;
    }
}
