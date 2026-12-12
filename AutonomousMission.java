
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

public class AutonomousMission {

    private final LinearOpMode opMode;
    private final RobotHardware robot;
    private final HiveCamera camera;

    private FieldRegion startRegion;
    private FieldRegion parkingRegion;
    private FieldRegion hiveRegion;

    public AutonomousMission(
            LinearOpMode opMode,
            RobotHardware robot,
            HiveCamera camera
    ) {
        this.opMode = opMode;
        this.robot = robot;
        this.camera = camera;
    }

    public void run() {

        try {

            // Load and validate the selected field regions.
            startRegion = FieldGrid.getStartingRegion();
            parkingRegion = FieldGrid.getParkingRegion();
            hiveRegion = FieldGrid.getHiveRegion();

            showRegion("START", startRegion);
            showRegion("PARKING", parkingRegion);
            showRegion("HIVE", hiveRegion);

            opMode.telemetry.addLine(
                    "All field regions validated."
            );

            opMode.telemetry.addData(
                    "Starting heading",
                    AutonomousConfig.START_HEADING_DEG
            );

            opMode.telemetry.addData(
                    "Motion enabled",
                    AutonomousConfig.ENABLE_MOTION
            );

            List<AprilTagDetection> detections =
                    camera.getHiveDetections();

            opMode.telemetry.addData(
                    "HIVE camera detections",
                    detections.size()
            );

            opMode.telemetry.addData(
                    "Camera status",
                    camera.describeDetections()
            );

            if (!AutonomousConfig.ENABLE_MOTION) {

                opMode.telemetry.addLine(
                        "SAFETY LOCK: movement disabled."
                );

                opMode.telemetry.addLine(
                        "Field configuration validation complete."
                );

                opMode.telemetry.update();
                return;
            }

            // Motion remains intentionally unimplemented until:
            // 1. Field origin and alliance orientation are confirmed.
            // 2. Camera-to-robot geometry is calibrated.
            // 3. HIVE tag-to-field geometry is calibrated.
            // 4. Drive and shooter measurements are supplied.
            // 5. Launch and parking paths are tested.

            opMode.telemetry.addLine(
                    "Motion controller is not yet calibrated."
            );

            opMode.telemetry.update();

        } catch (IllegalArgumentException e) {

            opMode.telemetry.addData(
                    "FIELD CONFIGURATION ERROR",
                    e.getMessage()
            );

            opMode.telemetry.update();

        } finally {

            robot.stopAll();
        }
    }

    private void showRegion(
            String label,
            FieldRegion region
    ) {

        opMode.telemetry.addData(
                label + " center X",
                "%.1f in",
                region.centerX
        );

        opMode.telemetry.addData(
                label + " center Y",
                "%.1f in",
                region.centerY
        );

        opMode.telemetry.addData(
                label + " width",
                "%.1f in",
                region.width
        );

        opMode.telemetry.addData(
                label + " height",
                "%.1f in",
                region.height
        );

        opMode.telemetry.addData(
                label + " grid bounds",
                "C%d-%d R%d-%d",
                region.minCol,
                region.maxCol,
                region.minRow,
                region.maxRow
        );
    }
}
