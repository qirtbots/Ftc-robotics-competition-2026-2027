
package org.firstinspires.ftc.teamcode.Opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.AutonomousConfig;
import org.firstinspires.ftc.teamcode.AutonomousMission;
import org.firstinspires.ftc.teamcode.HiveCamera;
import org.firstinspires.ftc.teamcode.RobotHardware;

@Autonomous(
        name = "BIOBUZZ Auto V1",
        group = "BIOBUZZ"
)
public class Design2AutonomousV1 extends LinearOpMode {

    @Override
    public void runOpMode() {

        RobotHardware robot = new RobotHardware();
        HiveCamera camera = null;

        try {

            robot.initialize(hardwareMap);

            camera = new HiveCamera(hardwareMap);

            AutonomousMission mission =
                    new AutonomousMission(
                            this,
                            robot,
                            camera
                    );

            telemetry.addLine("BIOBUZZ AUTONOMOUS");
            telemetry.addLine("--------------------");
            telemetry.addLine("Robot hardware initialized.");
            telemetry.addData(
                    "Camera initialized",
                    camera.isInitialized()
            );
            telemetry.addData(
                    "Motion enabled",
                    AutonomousConfig.ENABLE_MOTION
            );
            telemetry.addLine(
                    "Field coordinates must be configured before running."
            );

            telemetry.update();

            waitForStart();

            if (opModeIsActive()) {
                mission.run();
            }

        } catch (Exception e) {

            telemetry.addData(
                    "AUTONOMOUS ERROR",
                    e.getMessage()
            );

            telemetry.update();

        } finally {

            robot.stopAll();

            if (camera != null) {
                camera.close();
            }
        }
    }
}
