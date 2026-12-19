package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/** Encoder/IMU dead-reckoning in the same coordinate frame as FieldGrid. */
public class Localization {
    private final RobotHardware robot;
    private final LinearOpMode opMode;
    private RobotPose pose;
    private int previousLeft;
    private int previousRight;
    private double previousImuYaw;
    private boolean initialized;

    public Localization(RobotHardware robot, LinearOpMode opMode) {
        this.robot = robot;
        this.opMode = opMode;
    }

    public void initialize() {
        if (AutonomousConfig.DRIVE_TICKS_PER_INCH <= 0.0) {
            throw new IllegalStateException("Drive ticks per inch is invalid.");
        }
        pose = new RobotPose(AutonomousConfig.START_X_IN,
                AutonomousConfig.START_Y_IN,
                normalizeHeading(AutonomousConfig.START_HEADING_DEG));
        previousLeft = robot.leftMotor.getCurrentPosition();
        previousRight = robot.rightMotor.getCurrentPosition();
        previousImuYaw = robot.getHeading();
        initialized = true;
    }

    public void update() {
        if (!initialized || pose == null || opMode.isStopRequested()) return;
        int leftNow = robot.leftMotor.getCurrentPosition();
        int rightNow = robot.rightMotor.getCurrentPosition();
        double leftIn = (leftNow - previousLeft) / AutonomousConfig.DRIVE_TICKS_PER_INCH;
        double rightIn = (rightNow - previousRight) / AutonomousConfig.DRIVE_TICKS_PER_INCH;
        double travel = (leftIn + rightIn) * 0.5;

        double imuNow = robot.getHeading();
        double delta = normalizeSigned(imuNow - previousImuYaw);
        pose.heading = normalizeHeading(pose.heading + delta);
        double mid = Math.toRadians(pose.heading - delta * 0.5);
        pose.x += travel * Math.cos(mid);
        pose.y += travel * Math.sin(mid);

        previousLeft = leftNow;
        previousRight = rightNow;
        previousImuYaw = imuNow;
    }

    public RobotPose getPose() { return pose; }
    public FieldPoint getPosition() { return pose == null ? null : pose.getPosition(); }
    public double getHeading() { return pose == null ? Double.NaN : pose.heading; }
    public boolean isInitialized() { return initialized; }

    private double normalizeSigned(double a) {
        while (a > 180.0) a -= 360.0;
        while (a < -180.0) a += 360.0;
        return a;
    }
    private double normalizeHeading(double a) {
        a %= 360.0;
        return a < 0.0 ? a + 360.0 : a;
    }
}
