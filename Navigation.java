package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.Range;

/** Closed-loop point navigation using encoder distance and IMU heading. */
public class Navigation {
    private final LinearOpMode opMode;
    private final RobotHardware robot;
    private final Localization localization;
    private long deadlineMs = Long.MAX_VALUE;

    public Navigation(LinearOpMode opMode, RobotHardware robot, Localization localization) {
        this.opMode = opMode;
        this.robot = robot;
        this.localization = localization;
    }

    public void setDeadlineMillis(long absoluteDeadlineMs) { deadlineMs = absoluteDeadlineMs; }

    public boolean driveToPoint(FieldPoint target) {
        if (target == null || !canMove()) { stop(); return false; }
        long start = System.currentTimeMillis();
        long timeout = 10000;
        while (active() && System.currentTimeMillis() - start < timeout) {
            localization.update();
            RobotPose p = localization.getPose();
            if (p == null) break;
            double dx = target.x - p.x;
            double dy = target.y - p.y;
            double distance = Math.hypot(dx, dy);
            if (distance <= AutonomousConfig.POSITION_TOLERANCE_IN) {
                stop(); return true;
            }

            double targetHeading = Math.toDegrees(Math.atan2(dy, dx));
            double error = signedAngle(targetHeading - p.heading);
            double turn = Range.clip(error * AutonomousConfig.DRIVE_TURN_KP,
                    -AutonomousConfig.TURN_POWER, AutonomousConfig.TURN_POWER);
            double drive = 0.0;
            if (Math.abs(error) <= 12.0) {
                drive = Range.clip(distance * 0.035,
                        AutonomousConfig.MIN_DRIVE_POWER,
                        AutonomousConfig.DRIVE_POWER);
            } else if (Math.abs(turn) < AutonomousConfig.MIN_TURN_POWER) {
                turn = Math.signum(error) * AutonomousConfig.MIN_TURN_POWER;
            }
            setDrivePower(drive - turn, drive + turn);
            opMode.telemetry.addData("Navigation", "Driving to point");
            opMode.telemetry.addData("Position", "(%.1f, %.1f)", p.x, p.y);
            opMode.telemetry.addData("Target", "(%.1f, %.1f)", target.x, target.y);
            opMode.telemetry.addData("Distance", "%.1f in", distance);
            opMode.telemetry.addData("Heading error", "%.1f deg", error);
            opMode.telemetry.update();
            opMode.idle();
        }
        stop();
        return false;
    }

    public boolean turnToHeading(double targetHeading) {
        if (!canMove()) { stop(); return false; }
        long start = System.currentTimeMillis();
        while (active() && System.currentTimeMillis() - start < 6000) {
            localization.update();
            RobotPose p = localization.getPose();
            if (p == null) break;
            double error = signedAngle(targetHeading - p.heading);
            if (Math.abs(error) <= AutonomousConfig.HEADING_TOLERANCE_DEG) {
                stop(); return true;
            }
            double turn = Range.clip(error * AutonomousConfig.TURN_KP,
                    -AutonomousConfig.TURN_POWER, AutonomousConfig.TURN_POWER);
            if (Math.abs(turn) < AutonomousConfig.MIN_TURN_POWER)
                turn = Math.signum(error) * AutonomousConfig.MIN_TURN_POWER;
            setDrivePower(-turn, turn);
            opMode.telemetry.addData("Turning", "Target %.1f / current %.1f", targetHeading, p.heading);
            opMode.telemetry.update();
            opMode.idle();
        }
        stop();
        return false;
    }

    public void setDrivePower(double left, double right) {
        if (!active()) { stop(); return; }
        robot.leftMotor.setPower(Range.clip(left, -1.0, 1.0));
        robot.rightMotor.setPower(Range.clip(right, -1.0, 1.0));
    }
    public void stop() {
        if (robot.leftMotor != null) robot.leftMotor.setPower(0.0);
        if (robot.rightMotor != null) robot.rightMotor.setPower(0.0);
    }
    private boolean canMove() {
        return AutonomousConfig.ENABLE_MOTION
                && AutonomousConfig.DRIVE_TICKS_PER_INCH > 0.0
                && localization.isInitialized() && active();
    }
    private boolean active() { return opMode.opModeIsActive() && !opMode.isStopRequested() && System.currentTimeMillis() < deadlineMs; }
    private double signedAngle(double a) {
        while (a > 180.0) a -= 360.0;
        while (a < -180.0) a += 360.0;
        return a;
    }
}
