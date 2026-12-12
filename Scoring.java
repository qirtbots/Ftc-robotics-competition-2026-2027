
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class Scoring {

    private final RobotHardware robot;
    private final LinearOpMode opMode;

    private long scoringStart;

    private boolean running;

    public Scoring(
            RobotHardware robot,
            LinearOpMode opMode) {

        this.robot = robot;
        this.opMode = opMode;
    }

    public void start() {

        if (!AutonomousConfig.ENABLE_MOTION) return;

        scoringStart = System.currentTimeMillis();

        running = true;

        // Both mechanisms start together.
        robot.intakeMotor.setPower(
                AutonomousConfig.INTAKE_POWER);

        robot.shooterMotor.setPower(
                AutonomousConfig.SHOOTER_POWER);
    }

    public void update() {

        if (!running) return;

        double elapsed =
                (System.currentTimeMillis() - scoringStart)
                        / 1000.0;

        opMode.telemetry.addData(
                "Scoring elapsed",
                "%.1f seconds",
                elapsed);

        if (elapsed >=
                AutonomousConfig.MAX_SHOOTING_SECONDS) {

            stop();
        }
    }

    public void stop() {

        robot.intakeMotor.setPower(0);
        robot.shooterMotor.setPower(0);

        running = false;
    }

    public boolean isRunning() {
        return running;
    }
}
