
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

public class Localization {

    private final RobotHardware robot;
    private final LinearOpMode opMode;

    private RobotPose pose;

    private int previousLeft;
    private int previousRight;

    private double previousHeading;

    public Localization(
            RobotHardware robot,
            LinearOpMode opMode) {

        this.robot = robot;
        this.opMode = opMode;
    }

    public void initialize() {

        pose = new RobotPose(
                AutonomousConfig.START_X_IN,
                AutonomousConfig.START_Y_IN,
                AutonomousConfig.START_HEADING_DEG);

        previousLeft =
                robot.leftMotor.getCurrentPosition();

        previousRight =
                robot.rightMotor.getCurrentPosition();

        previousHeading = robot.getHeading();
    }

    public void update() {

        if (AutonomousConfig.DRIVE_TICKS_PER_INCH <= 0) {
            return;
        }

        int currentLeft =
                robot.leftMotor.getCurrentPosition();

        int currentRight =
                robot.rightMotor.getCurrentPosition();

        double leftDistance =
                (currentLeft - previousLeft)
                        / AutonomousConfig.DRIVE_TICKS_PER_INCH;

        double rightDistance =
                (currentRight - previousRight)
                        / AutonomousConfig.DRIVE_TICKS_PER_INCH;

        double distance =
                (leftDistance + rightDistance) / 2.0;

        double currentHeading =
                robot.getHeading();

        double headingDelta =
                normalizeAngle(currentHeading - previousHeading);

        pose.heading += headingDelta;

        double midHeading =
                Math.toRadians(
                        pose.heading - headingDelta / 2.0);

        pose.x += distance * Math.cos(midHeading);
        pose.y += distance * Math.sin(midHeading);

        previousLeft = currentLeft;
        previousRight = currentRight;
        previousHeading = currentHeading;
    }

    public void correctWithCamera(
            List<AprilTagDetection> detections) {

        if (detections == null || detections.isEmpty()) {
            return;
        }

        AprilTagDetection detection = null;

        for (AprilTagDetection d : detections) {
            if (d.ftcPose != null) {
                detection = d;
                break;
            }
        }

        if (detection == null) return;

        double range = detection.ftcPose.range;

        double bearing = Math.toRadians(
                detection.ftcPose.bearing
                        * AutonomousConfig.CAMERA_BEARING_SIGN);

        double cameraYaw = Math.toRadians(
                AutonomousConfig.CAMERA_YAW_OFFSET_DEG);

        double heading = Math.toRadians(pose.heading);

        double relativeAngle = bearing + cameraYaw;

        // Camera-relative target vector:
        // +Y is camera forward, +X is camera right.
        double targetRight = range * Math.sin(relativeAngle);
        double targetForward = range * Math.cos(relativeAngle);

        // Convert camera offset into field coordinates.
        double cameraFieldX =
                AutonomousConfig.CAMERA_OFFSET_X_IN
                        * Math.sin(heading)
                        + AutonomousConfig.CAMERA_OFFSET_Y_IN
                        * Math.cos(heading);

        double cameraFieldY =
                -AutonomousConfig.CAMERA_OFFSET_X_IN
                        * Math.cos(heading)
                        + AutonomousConfig.CAMERA_OFFSET_Y_IN
                        * Math.sin(heading);

        double measuredTargetX =
                pose.x + cameraFieldX
                        + targetRight * Math.sin(heading)
                        + targetForward * Math.cos(heading);

        double measuredTargetY =
                pose.y + cameraFieldY
                        - targetRight * Math.cos(heading)
                        + targetForward * Math.sin(heading);

        // The expected reference comes from the grid.
        double expectedTargetX =
                AutonomousConfig.HIVE_X_IN
                        + AutonomousConfig.HIVE_TAG_OFFSET_X_IN;

        double expectedTargetY =
                AutonomousConfig.HIVE_Y_IN
                        + AutonomousConfig.HIVE_TAG_OFFSET_Y_IN;

        // Infer robot position from the known target location.
        double correctedX =
                expectedTargetX
                        - cameraFieldX
                        - targetRight * Math.sin(heading)
                        - targetForward * Math.cos(heading);

        double correctedY =
                expectedTargetY
                        - cameraFieldY
                        + targetRight * Math.cos(heading)
                        - targetForward * Math.sin(heading);

        // Reject implausibly large jumps.
        double correctionDistance = Math.hypot(
                correctedX - pose.x,
                correctedY - pose.y);

        if (correctionDistance < 36.0) {

            double blend = 0.35;

            pose.x += (correctedX - pose.x) * blend;
            pose.y += (correctedY - pose.y) * blend;
        }
    }

    public RobotPose getPose() {
        return pose;
    }

    public double getDistanceTo(FieldPoint target) {
        return pose.getPosition().distanceTo(target);
    }

    private double normalizeAngle(double angle) {

        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;

        return angle;
    }
}
