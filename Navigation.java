
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.Range;

public class Navigation {

    private final LinearOpMode opMode;
    private final RobotHardware robot;
    private final Localization localization;

    public Navigation(
            LinearOpMode opMode,
            RobotHardware robot,
            Localization localization) {

        this.opMode = opMode;
        this.robot = robot;
        this.localization = localization;
    }

    public boolean driveToPoint(FieldPoint target) {

        if (!canMove()) return false;

        long timeout = System.currentTimeMillis() + 8000;

        while (opMode.opModeIsActive()
                && System.currentTimeMillis() < timeout) {

            localization.update();

            RobotPose pose = localization.getPose();

            double dx = target.x - pose.x;
            double dy = target.y - pose.y;

            double distance = Math.hypot(dx, dy);

            if (distance <=
                    AutonomousConfig.POSITION_TOLERANCE_IN) {

                stop();
                return true;
            }

            double targetHeading =
                    Math.toDegrees(Math.atan2(dy, dx));

            double error =
                    normalizeAngle(targetHeading - pose.heading);

            double turn = Range.clip(
                    error * AutonomousConfig.DRIVE_TURN_KP,
                    -0.35,
                    0.35);

            double drive = Range.clip(
                    distance * 0.04,
                    0.10,
                    AutonomousConfig.DRIVE_POWER);

            // Do not drive forward when facing substantially away
            // from the target. Turn first.
            if (Math.abs(error) > 60) {
                drive = 0;
            }

            double left = drive - turn;
            double right = drive + turn;

            setDrivePower(left, right);

            opMode.telemetry.addData("Target X", target.x);
            opMode.telemetry.addData("Target Y", target.y);
            opMode.telemetry.addData("Robot X", pose.x);
            opMode.telemetry.addData("Robot Y", pose.y);
            opMode.telemetry.addData("Distance", distance);
            opMode.telemetry.addData("Heading error", error);
            opMode.telemetry.update();

            opMode.idle();
        }

        stop();
        return false;
    }

    public boolean turnToHeading(double targetHeading) {

        if (!canMove()) return false;

        long timeout = System.currentTimeMillis() + 5000;

        while (opMode.opModeIsActive()
                && System.currentTimeMillis() < timeout) {

            localization.update();

            double error = normalizeAngle(
                    targetHeading
                            - localization.getPose().heading);

            if (Math.abs(error) <=
                    AutonomousConfig.HEADING_TOLERANCE_DEG) {

                stop();
                return true;
            }

            double power = Range.clip(
                    error * AutonomousConfig.TURN_KP,
                    -AutonomousConfig.TURN_POWER,
                    AutonomousConfig.TURN_POWER);

            setDrivePower(-power, power);

            opMode.idle();
        }

        stop();
        return false;
    }

    public void setDrivePower(double left, double right) {

        left = Range.clip(left, -1, 1);
        right = Range.clip(right, -1, 1);

        robot.leftMotor.setPower(left);
        robot.rightMotor.setPower(right);
    }

    public void stop() {
        robot.leftMotor.setPower(0);
        robot.rightMotor.setPower(0);
    }

    private boolean canMove() {

        return AutonomousConfig.ENABLE_MOTION
                && AutonomousConfig.DRIVE_TICKS_PER_INCH > 0
                && opMode.opModeIsActive();
    }

    private double normalizeAngle(double angle) {

        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;

        return angle;
    }
}
