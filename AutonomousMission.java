package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import java.util.List;

/** Complete 30-second mission coordinator. */
public class AutonomousMission {
    private final LinearOpMode opMode;
    private final RobotHardware robot;
    private final HiveCamera camera;
    private long startMs;
    private Localization localization;
    private Navigation navigation;
    private Scoring scoring;
    private Parking parking;

    public AutonomousMission(LinearOpMode opMode, RobotHardware robot, HiveCamera camera) {
        this.opMode = opMode; this.robot = robot; this.camera = camera;
    }

    public void run() {
        startMs = System.currentTimeMillis();
        try {
            FieldRegion start = FieldGrid.getStartingRegion();
            FieldRegion hive = FieldGrid.getHiveRegion();
            FieldRegion park = FieldGrid.getParkingRegion();
            validateRegions(start, hive, park);

            localization = new Localization(robot, opMode);
            localization.initialize();
            navigation = new Navigation(opMode, robot, localization);
            navigation.setDeadlineMillis(startMs + (long) (AutonomousConfig.AUTO_SECONDS * 1000.0));
            scoring = new Scoring(robot, opMode);
            parking = new Parking(opMode, navigation);

            List<AprilTagDetection> clusters = camera.getHiveDetections();
            long cameraWaitUntil = System.currentTimeMillis() + 1500;
            while (clusters.isEmpty() && opMode.opModeIsActive()
                    && System.currentTimeMillis() < cameraWaitUntil) {
                opMode.idle();
                clusters = camera.getHiveDetections();
            }
            AprilTagDetection best = camera.getBestDetection();
            report("INITIALIZED", "Alliance " + AutonomousConfig.ALLIANCE
                    + " | visible HIVE clusters: " + clusters.size());
            if (best != null) {
                opMode.telemetry.addData("Closest cluster", camera.getClusterName(best));
                opMode.telemetry.addData("Cluster range", "%.1f in", best.ftcPose.range);
                opMode.telemetry.update();
            }

            if (!AutonomousConfig.ENABLE_MOTION) {
                report("SAFETY LOCK", "Set ENABLE_MOTION only after drivetrain calibration and field tests.");
                return;
            }
            if (AutonomousConfig.LAUNCH_DISTANCE_IN <= 0.0) {
                report("CALIBRATION REQUIRED", "Set measured LAUNCH_DISTANCE_IN before scoring.");
                if (remainingSeconds() > 0.5) attemptParking();
                return;
            }
            if (best == null) {
                report("NO SCORABLE HIVE CLUSTER", "No alliance-matched, correctly oriented HIVE cluster is visible.");
                if (remainingSeconds() > 0.5) attemptParking();
                return;
            }

            HiveTargeting targeting = new HiveTargeting();
            FieldPoint observedHiveTarget = targeting.fieldPointFromDetection(best, localization.getPose());
            if (observedHiveTarget == null) {
                report("TARGET LOCALIZATION FAILED", "Could not convert the camera cluster pose into a field target.");
                if (remainingSeconds() > 0.5) attemptParking();
                return;
            }
            // A camera detection must agree with the HIVE region selected in INIT.
            // A 6-inch margin accommodates tag-center offsets and measurement noise.
            if (observedHiveTarget.x < hive.minX - 6.0 || observedHiveTarget.x > hive.maxX + 6.0
                    || observedHiveTarget.y < hive.minY - 6.0 || observedHiveTarget.y > hive.maxY + 6.0) {
                report("HIVE REGION MISMATCH", "Detected cluster is outside the selected HIVE area.");
                if (remainingSeconds() > 0.5) attemptParking();
                return;
            }
            HiveTargeting.TargetSolution plan = targeting.planFromStart(
                    localization.getPose(), observedHiveTarget, AutonomousConfig.LAUNCH_DISTANCE_IN);
            if (plan == null) {
                report("TARGET PLAN FAILED", "Could not calculate a valid launch pose.");
                if (remainingSeconds() > 0.5) attemptParking();
                return;
            }

            if (remainingSeconds() <= AutonomousConfig.PARKING_RESERVE_SECONDS + 2.0) {
                report("TIME RESERVE", "Not enough time to score; proceeding to parking.");
                attemptParking();
                return;
            }

            report("APPROACHING HIVE", "Moving to calculated rear-shooter launch pose.");
            if (!navigation.driveToPoint(plan.robotPose.getPosition())) {
                report("APPROACH FAILED", "Navigation did not reach the launch position.");
                if (remainingSeconds() > 0.5) attemptParking();
                return;
            }
            if (!navigation.turnToHeading(plan.requiredHeading)) {
                report("ALIGNMENT FAILED", "Could not align rear shooter with HIVE.");
                if (remainingSeconds() > 0.5) attemptParking();
                return;
            }

            double scoringTime = Math.min(AutonomousConfig.MAX_SHOOTING_SECONDS,
                    remainingSeconds() - AutonomousConfig.PARKING_RESERVE_SECONDS);
            if (scoringTime > 0.5) {
                report("SCORING", "Running intake and shooter together.");
                scoring.scorePreloads(scoringTime);
            }
            if (opMode.opModeIsActive() && remainingSeconds() > 0.5) attemptParking();
        } catch (Exception e) {
            report("AUTONOMOUS ERROR", e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage());
        } finally {
            if (scoring != null) scoring.stop();
            if (navigation != null) navigation.stop();
            robot.stopAll();
        }
    }

    private void validateRegions(FieldRegion start, FieldRegion hive, FieldRegion park) {
        if (!"RED".equals(AutonomousConfig.ALLIANCE) && !"BLUE".equals(AutonomousConfig.ALLIANCE))
            throw new IllegalArgumentException("Alliance must be RED or BLUE.");
        if (start.width < AutonomousConfig.ROBOT_WIDTH_IN || start.height < AutonomousConfig.ROBOT_LENGTH_IN)
            throw new IllegalArgumentException("Starting region is too small for robot footprint.");
        if (park.width < AutonomousConfig.ROBOT_WIDTH_IN || park.height < AutonomousConfig.ROBOT_LENGTH_IN)
            throw new IllegalArgumentException("Parking region is too small for robot footprint.");
        if (hive.width <= 0 || hive.height <= 0) throw new IllegalArgumentException("HIVE region is invalid.");
        if (AutonomousConfig.EXPECTED_PRELOADS != 4) throw new IllegalArgumentException("Expected preload count must be four.");
    }

    private void attemptParking() {
        if (!opMode.opModeIsActive() || remainingSeconds() <= 0.0) return;
        report("PARKING", "Driving to selected parking-region center.");
        boolean ok = parking.park();
        report(ok ? "PARKING COMPLETE" : "PARKING NOT CONFIRMED",
                ok ? "Navigation reached the target tolerance." : "Parking route did not complete.");
    }
    private double remainingSeconds() {
        return Math.max(0.0, AutonomousConfig.AUTO_SECONDS - (System.currentTimeMillis() - startMs) / 1000.0);
    }
    private void report(String status, String detail) {
        opMode.telemetry.addData("BIOBUZZ", status);
        opMode.telemetry.addData("Details", detail);
        opMode.telemetry.addData("Time remaining", "%.1f s", remainingSeconds());
        opMode.telemetry.update();
    }
}
