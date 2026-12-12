
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * HiveCamera
 *
 * Handles webcam initialization and BIOBUZZ HIVE AprilTag cluster detection.
 *
 * Compatible with the FTC SDK 12.0+ AprilTag detection structure.
 *
 * BIOBUZZ HIVE targets use AprilTag clusters, not individual AprilTags.
 */
public class HiveCamera {

    private VisionPortal portal;
    private AprilTagProcessor aprilTag;

    /**
     * Initializes the webcam and AprilTag processor.
     */
    public HiveCamera(HardwareMap hardwareMap) {

        // Retrieve the configured webcam.
        WebcamName webcam = hardwareMap.get(
                WebcamName.class,
                AutonomousConfig.CAMERA
        );

        // Create the AprilTag processor.
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();

        // Create and start the camera portal.
        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .addProcessor(aprilTag)
                .build();
    }

    /**
     * Returns all currently detected BIOBUZZ HIVE clusters.
     *
     * SDK 12+ returns both single-tag and cluster detections.
     * HIVE targets are cluster detections, so single tags are ignored.
     */



    public String describeDetections() {

        List<AprilTagDetection> detections = getHiveDetections();

        if (detections.isEmpty()) {
            return "No HIVE clusters detected";
        }

        StringBuilder result = new StringBuilder();

        for (AprilTagDetection detection : detections) {

            String name = getClusterName(detection);

            if (result.length() > 0) {
                result.append(", ");
            }

            result.append(
                    name != null ? name : "Unnamed HIVE cluster"
            );

            if (detection.ftcPose != null) {
                result.append(
                        String.format(
                                java.util.Locale.US,
                                " (%.1f in)",
                                detection.ftcPose.range
                        )
                );
            }
        }

        return result.toString();
    }

    public List<AprilTagDetection> getHiveDetections() {

        List<AprilTagDetection> hiveDetections = new ArrayList<>();

        if (aprilTag == null) {
            return hiveDetections;
        }

        List<AprilTagDetection> detections = aprilTag.getDetections();

        for (AprilTagDetection detection : detections) {

            // Only process HIVE cluster detections.
            if (detection instanceof AprilTagClusterDetection) {

                AprilTagClusterDetection cluster =
                        (AprilTagClusterDetection) detection;

                // A valid cluster must have metadata and a calculated pose.
                if (cluster.metadata != null && cluster.ftcPose != null) {

                    hiveDetections.add(cluster);
                }
            }
        }

        return hiveDetections;
    }

    /**
     * Returns the closest visible HIVE cluster.
     *
     * The closest cluster is selected using FTC's estimated range.
     * Returns null if no valid HIVE cluster is visible.
     */
    public AprilTagDetection getBestDetection() {

        List<AprilTagDetection> detections = getHiveDetections();

        AprilTagDetection bestDetection = null;
        double shortestRange = Double.MAX_VALUE;

        for (AprilTagDetection detection : detections) {

            double range = detection.ftcPose.range;

            if (range > 0 && range < shortestRange) {

                shortestRange = range;
                bestDetection = detection;
            }
        }

        return bestDetection;
    }

    /**
     * Returns the name of a detected HIVE cluster.
     *
     * Returns null if the detection is not a valid cluster.
     */
    public String getClusterName(AprilTagDetection detection) {

        if (detection == null) {
            return null;
        }

        if (!(detection instanceof AprilTagClusterDetection)) {
            return null;
        }

        AprilTagClusterDetection cluster =
                (AprilTagClusterDetection) detection;

        if (cluster.metadata == null) {
            return null;
        }

        return cluster.metadata.name;
    }

    /**
     * Checks whether the camera portal has been initialized.
     */
    public boolean isInitialized() {
        return portal != null && aprilTag != null;
    }

    /**
     * Closes the camera portal.
     */
    public void close() {

        if (portal != null) {
            portal.close();
            portal = null;
            aprilTag = null;


        }
    }
}
