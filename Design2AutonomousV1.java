package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.AutonomousConfig;
import org.firstinspires.ftc.teamcode.AutonomousMission;
import org.firstinspires.ftc.teamcode.AutonomousSetup;
import org.firstinspires.ftc.teamcode.HiveCamera;
import org.firstinspires.ftc.teamcode.RobotHardware;

@Autonomous(name = "BIOBUZZ Auto V1", group = "BIOBUZZ")
public class Design2AutonomousV1 extends LinearOpMode {
    @Override
    public void runOpMode() {
        RobotHardware robot = new RobotHardware();
        HiveCamera camera = null;
        try {
            robot.initialize(hardwareMap);
            camera = new HiveCamera(hardwareMap);
            telemetry.addLine("BIOBUZZ AUTONOMOUS INITIALIZED");
            telemetry.addData("Camera", camera.isInitialized() ? "Ready" : "Unavailable");
            telemetry.addData("Motion enabled", AutonomousConfig.ENABLE_MOTION);
            telemetry.addLine("Configure START / HIVE / PARK using Gamepad 1 before START.");
            telemetry.update();

            AutonomousSetup setup = new AutonomousSetup(this);
            if (!setup.run() || isStopRequested()) return;
            if (opModeIsActive()) new AutonomousMission(this, robot, camera).run();
        } catch (Exception e) {
            telemetry.addData("Initialization error", e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage());
            telemetry.update();
        } finally {
            robot.stopAll();
            if (camera != null) camera.close();
        }
    }
}
