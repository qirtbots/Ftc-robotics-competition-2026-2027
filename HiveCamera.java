package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Webcam and SDK 12 HIVE AprilTag-cluster interface. */
public class HiveCamera {
    private VisionPortal portal;
    private AprilTagProcessor processor;

    public HiveCamera(HardwareMap hardwareMap) {
        WebcamName webcam = hardwareMap.get(WebcamName.class, AutonomousConfig.CAMERA);
        processor = AprilTagProcessor.easyCreateWithDefaults();
        portal = new VisionPortal.Builder().setCamera(webcam).addProcessor(processor).build();
    }

    public List<AprilTagDetection> getHiveDetections() {
        List<AprilTagDetection> result = new ArrayList<>();
        if (processor == null) return result;
        for (AprilTagDetection d : processor.getDetections()) {
            if (d instanceof AprilTagClusterDetection && d.ftcPose != null) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) d;
                if (cluster.metadata != null && d.ftcPose.range > 0.0) result.add(d);
            }
        }
        return result;
    }

    public AprilTagDetection getBestDetection() {
        AprilTagDetection best = null;
        int bestVisiblePercent = -1;
        double bestRange = Double.POSITIVE_INFINITY;
        for (AprilTagDetection d : getHiveDetections()) {
            String name = getClusterName(d).toUpperCase(Locale.US);
            boolean allianceNameMatches = "RED".equals(AutonomousConfig.ALLIANCE)
                    ? name.startsWith("R") : name.startsWith("B");
            if (!allianceNameMatches) continue;

            // The robot observes the HIVE while its front faces the target, then
            // turns 180 degrees so the rear shooter points along that same field
            // direction. Thus the camera's observed direction is the eventual
            // launch direction, and FTC's standard upright-roll test applies.
            if (Math.abs(d.ftcPose.roll) >= 90.0) continue;

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) d;
            int visiblePercent = cluster.percentClusterFound;
            // Visibility is a confidence preference, not a hard rejection by itself.
            if (visiblePercent > bestVisiblePercent
                    || (visiblePercent == bestVisiblePercent && d.ftcPose.range < bestRange)) {
                best = d;
                bestVisiblePercent = visiblePercent;
                bestRange = d.ftcPose.range;
            }
        }
        return best;
    }


    public String getClusterName(AprilTagDetection d) {
        if (!(d instanceof AprilTagClusterDetection)) return "Unknown cluster";
        AprilTagClusterDetection c = (AprilTagClusterDetection) d;
        return c.metadata == null || c.metadata.name == null ? "Unnamed cluster" : c.metadata.name;
    }

    public String describeDetections() {
        List<AprilTagDetection> ds = getHiveDetections();
        if (ds.isEmpty()) return "No HIVE clusters detected";
        StringBuilder b = new StringBuilder();
        for (AprilTagDetection d : ds) {
            if (b.length() > 0) b.append(", ");
            b.append(getClusterName(d)).append(String.format(Locale.US, " (%.1f in)", d.ftcPose.range));
        }
        return b.toString();
    }
    public boolean isInitialized() { return portal != null && processor != null; }
    public void close() {
        if (portal != null) { portal.close(); portal = null; }
        processor = null;
    }
}
