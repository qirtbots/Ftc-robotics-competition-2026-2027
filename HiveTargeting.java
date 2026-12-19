package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/** Geometry for the rear-facing shooter. Does not pretend a camera pose is field localization. */
public class HiveTargeting {
    public static class TargetSolution {
        public final RobotPose robotPose;
        public final FieldPoint shooterPosition;
        public final double shooterDistance;
        public final double requiredHeading;
        public TargetSolution(RobotPose pose, FieldPoint shooter, double distance, double heading) {
            robotPose = pose; shooterPosition = shooter; shooterDistance = distance; requiredHeading = heading;
        }
    }

    /**
     * Converts an SDK cluster observation into a field point using the robot pose
     * and the measured camera mounting position/pitch. FTC ftcPose values are inches.
     * Camera points forward; this function does not use the camera pose as a global
     * landmark and does not assume the HIVE region midpoint is a scoring target.
     */
    public FieldPoint fieldPointFromDetection(AprilTagDetection detection, RobotPose robotPose) {
        if (detection == null || robotPose == null || detection.ftcPose == null
                || !(detection instanceof AprilTagClusterDetection)) return null;
        double right = detection.ftcPose.x;
        double forward = detection.ftcPose.y;
        double up = detection.ftcPose.z;
        if (!finite(right) || !finite(forward) || !finite(up)) return null;
        double range = Math.sqrt(right * right + forward * forward + up * up);
        if (range < 1.0 || range > 120.0) return null;

        double pitch = Math.toRadians(AutonomousConfig.CAMERA_PITCH_DEG);
        double localRight = right + AutonomousConfig.CAMERA_OFFSET_X_IN;
        double localForward = forward * Math.cos(pitch) - up * Math.sin(pitch)
                + AutonomousConfig.CAMERA_OFFSET_Y_IN;
        double heading = Math.toRadians(robotPose.heading);
        double fieldX = robotPose.x + localRight * Math.sin(heading)
                + localForward * Math.cos(heading);
        double fieldY = robotPose.y - localRight * Math.cos(heading)
                + localForward * Math.sin(heading);
        return new FieldPoint(fieldX, fieldY);
    }

    /** Plans a launch pose at a measured outlet-to-HIVE distance. */
    public TargetSolution planFromStart(RobotPose start, FieldPoint hiveCenter, double launchDistance) {
        if (start == null || hiveCenter == null || !finite(launchDistance) || launchDistance <= 0.0) return null;
        double dx = hiveCenter.x - start.x;
        double dy = hiveCenter.y - start.y;
        double norm = Math.hypot(dx, dy);
        if (norm < 1.0) return null;
        double ux = dx / norm;
        double uy = dy / norm;

        // Shooter outlet is placed launchDistance behind the target along the approach line.
        FieldPoint outlet = new FieldPoint(hiveCenter.x - ux * launchDistance,
                hiveCenter.y - uy * launchDistance);
        double heading = normalizeHeading(Math.toDegrees(Math.atan2(-uy, -ux)));
        double h = Math.toRadians(heading);

        // Robot-local shooter offset: right is +X, forward is +Y.
        // Local right maps to (-sin(h), cos(h)); local forward maps to (cos(h), sin(h)).
        double offsetX = AutonomousConfig.SHOOTER_OFFSET_X_IN;
        double offsetY = AutonomousConfig.SHOOTER_OFFSET_Y_IN;
        double shooterDx = offsetX * Math.sin(h) + offsetY * Math.cos(h);
        double shooterDy = -offsetX * Math.cos(h) + offsetY * Math.sin(h);
        RobotPose robotPose = new RobotPose(outlet.x - shooterDx, outlet.y - shooterDy, heading);
        return new TargetSolution(robotPose, outlet, launchDistance, heading);
    }

    public FieldPoint calculateShooterPosition(RobotPose p) {
        if (p == null) return null;
        double h = Math.toRadians(p.heading);
        double dx = AutonomousConfig.SHOOTER_OFFSET_X_IN * Math.sin(h)
                + AutonomousConfig.SHOOTER_OFFSET_Y_IN * Math.cos(h);
        double dy = -AutonomousConfig.SHOOTER_OFFSET_X_IN * Math.cos(h)
                + AutonomousConfig.SHOOTER_OFFSET_Y_IN * Math.sin(h);
        return new FieldPoint(p.x + dx, p.y + dy);
    }

    public double normalizeHeading(double a) {
        a %= 360.0;
        return a < 0.0 ? a + 360.0 : a;
    }
    private boolean finite(double v) { return !Double.isNaN(v) && !Double.isInfinite(v); }
}
