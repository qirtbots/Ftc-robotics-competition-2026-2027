package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/** Runs intake and shooter as the single Flywheel mechanism. */
public class Scoring {
    private final RobotHardware robot;
    private final LinearOpMode opMode;
    private long startTime;
    private boolean running;

    public Scoring(RobotHardware robot, LinearOpMode opMode) {
        this.robot = robot; this.opMode = opMode;
    }

    public boolean scorePreloads(double allowedSeconds) {
        if (!AutonomousConfig.ENABLE_MOTION || !opMode.opModeIsActive()
                || allowedSeconds <= 0.0) { stop(); return false; }
        startTime = System.currentTimeMillis();
        running = true;
        robot.intakeMotor.setPower(AutonomousConfig.INTAKE_POWER);
        robot.shooterMotor.setPower(AutonomousConfig.SHOOTER_POWER);
        while (opMode.opModeIsActive() && running
                && elapsedSeconds() < Math.min(allowedSeconds, AutonomousConfig.MAX_SHOOTING_SECONDS)) {
            opMode.telemetry.addData("Scoring", "Flywheel running");
            opMode.telemetry.addData("Preloads", "Up to %d; no ball sensor installed", AutonomousConfig.EXPECTED_PRELOADS);
            opMode.telemetry.addData("Elapsed", "%.1f s", elapsedSeconds());
            opMode.telemetry.update();
            opMode.idle();
        }
        boolean completed = opMode.opModeIsActive() && elapsedSeconds() >= Math.min(allowedSeconds, AutonomousConfig.MAX_SHOOTING_SECONDS);
        stop();
        return completed;
    }

    public void stop() {
        if (robot.intakeMotor != null) robot.intakeMotor.setPower(0.0);
        if (robot.shooterMotor != null) robot.shooterMotor.setPower(0.0);
        running = false;
    }
    public boolean isRunning() { return running; }
    public double elapsedSeconds() { return startTime == 0 ? 0.0 : (System.currentTimeMillis() - startTime) / 1000.0; }
}
