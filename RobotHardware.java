
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class RobotHardware {

    public DcMotorEx leftMotor;
    public DcMotorEx rightMotor;
    public DcMotorEx shooterMotor;

    public DcMotor intakeMotor;

    public Servo elbowServo;
    public Servo clawServo;

    public IMU imu;

    public void initialize(HardwareMap hardwareMap) {

        leftMotor = hardwareMap.get(
                DcMotorEx.class,
                AutonomousConfig.LEFT_DRIVE);

        rightMotor = hardwareMap.get(
                DcMotorEx.class,
                AutonomousConfig.RIGHT_DRIVE);

        intakeMotor = hardwareMap.get(
                DcMotor.class,
                AutonomousConfig.INTAKE);

        shooterMotor = hardwareMap.get(
                DcMotorEx.class,
                AutonomousConfig.SHOOTER);

        elbowServo = hardwareMap.get(
                Servo.class,
                AutonomousConfig.ELBOW);

        clawServo = hardwareMap.get(
                Servo.class,
                AutonomousConfig.CLAW);

        imu = hardwareMap.get(
                IMU.class,
                AutonomousConfig.IMU);

        leftMotor.setDirection(DcMotor.Direction.REVERSE);
        rightMotor.setDirection(DcMotor.Direction.FORWARD);

        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        shooterMotor.setDirection(DcMotor.Direction.FORWARD);

        setBrakeMode(leftMotor);
        setBrakeMode(rightMotor);
        setBrakeMode(intakeMotor);
        setBrakeMode(shooterMotor);

        leftMotor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        rightMotor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        rightMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        intakeMotor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        RevHubOrientationOnRobot.LogoFacingDirection logo =
                AutonomousConfig.HUB_LOGO_UP
                        ? RevHubOrientationOnRobot.LogoFacingDirection.UP
                        : RevHubOrientationOnRobot.LogoFacingDirection.DOWN;

        RevHubOrientationOnRobot.UsbFacingDirection usb =
                AutonomousConfig.HUB_USB_FORWARD
                        ? RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                        : RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD;

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(logo, usb)));

        imu.resetYaw();
    }

    private void setBrakeMode(DcMotor motor) {
        motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public double getHeading() {

        return imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.DEGREES);
    }

    public void stopAll() {

        if (leftMotor != null) leftMotor.setPower(0);
        if (rightMotor != null) rightMotor.setPower(0);
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (shooterMotor != null) shooterMotor.setPower(0);
    }
}
