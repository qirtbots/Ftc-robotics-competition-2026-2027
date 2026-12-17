package org.firstinspires.ftc.teamcode.Opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Design2TeleOpV3", group = "Design 2")
public class Design2TeleOpV3 extends LinearOpMode {
    // Drivetrain
    private DcMotor leftMotor;
    private DcMotor rightMotor;

    // Arm and claw
    private Servo elbowServo;
    private Servo clawServo;

    // Flywheel
    private DcMotor intakeMotor;
    private DcMotorEx shooterMotor;

    private static final double TICKS_PER_REV = 560.0;

    private static final double DEADZONE = 0.05;

    private static final double NORMAL_SPEED = 0.75;
    private static final double PRECISION_SPEED = 0.35;
    private static final double TURBO_SPEED = 1.0;

    // Flywheel speed adjustment step
    private static final double SHOOTER_NORMAL_SPEED = 1.00;
    private static final double DECREASE_SPEED = -0.025;
    private static final double INCREASE_SPEED = 0.025;
    private static final double ACCELERATION_RATE = 3.0;

    private static final double MIN_LOOP_TIME = 0.001;
    private static final double MAX_LOOP_TIME = 0.100;

    private double leftPower = 0.0;
    private double rightPower = 0.0;

    private String drivingMode = "TANK";

    // ARM SETTINGS====================

    // Initial elbow position
    private double elbowPosition = 0.50;

    // Approximate limits (note: needs calibration)
    private static final double ELBOW_MIN = 0.333;
    private static final double ELBOW_MAX = 0.667;

    private static final double ELBOW_STEP = 0.01;

    // Claw positions (note: needs calibration)
    private static final double CLAW_OPEN = 0.20;
    private static final double CLAW_CLOSED = 0.80;

    private boolean clawClosed = false;

    // FLYWHEEL SETTINGS============

    // HexCore intake
    private static final double INTAKE_POWER = 0.35;

    // UltraPlanetary 3:1 shooter (28 motor CPR * ~2.89 actual 3:1 ratio).
    private static final double SHOOTER_TICKS_PER_REV = 28.0 * 2.89;

    // Higher target RPM for flywheel launch speed (tune as needed).
    private static final double SHOOTER_TARGET_RPM = 1850.0;

    // Maximum power setting (1.0 = 100% duty cycle).
    private static final double SHOOTER_START_POWER = 1.0;

    // Adjustable shooter speed/scale (0.0 to 1.0)
    private double shooterPower = SHOOTER_START_POWER;

    // Set to true to use direct motor power (full 1.0 output) instead of PID velocity control.
    private static final boolean USE_DIRECT_SHOOTER_POWER = true;

    private boolean intakeOn = false;
    private boolean shooterOn = false;

    // BUTTON TRACKING========

    private boolean previousA = false;
    private boolean previousB = false;
    private boolean previousX = false;
    private boolean previousLB = false;
    private boolean previousRB = false;
    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;
    private boolean previousDpadLeft = false;
    private boolean previousDpadRight = false;

    // MAIN PROGRAM==========

    @Override
    public void runOpMode() {

        // HARDWARE MAPPING========

        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");

        elbowServo = hardwareMap.get(Servo.class, "elbowServo");
        clawServo = hardwareMap.get(Servo.class, "clawServo");

        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");

        // --------------------------------------
        // MOTOR DIRECTIONS
        // --------------------------------------

        // Carried over from Design1TeleOpV2.
        // Verify these against actual wheel movement.
        leftMotor.setDirection(DcMotor.Direction.REVERSE);
        rightMotor.setDirection(DcMotor.Direction.FORWARD);

        // Adjust these if the flywheel mechanisms
        // rotate in the wrong direction.
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        shooterMotor.setDirection(DcMotor.Direction.REVERSE);

        // --------------------------------------
        // ENCODER CONFIGURATION
        // --------------------------------------

        // Reset drivetrain encoders.
        leftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Reset shooter encoder.
        shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Drivetrain uses encoder-enabled operation.
        leftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Shooter mode: direct power gives full 1.0 output without PID cap;
        // encoder velocity mode uses closed-loop PID if tuned.
        if (USE_DIRECT_SHOOTER_POWER) {
            shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } else {
            shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        // HexCore has no encoder.
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // ZERO POWER BEHAVIOR=======

        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // INITIAL SERVO POSITIONS=====

        elbowServo.setPosition(elbowPosition);
        clawServo.setPosition(CLAW_OPEN);

        // INITIAL MOTOR STATES====

        stopFlywheel();

        telemetry.addLine("DESIGN 2 TELEOP");
        telemetry.addLine("Hardware Initialized");
        telemetry.addLine("Waiting for Start...");
        telemetry.update();

        waitForStart();

        // MAIN CONTROL LOOP======

        ElapsedTime runtime = new ElapsedTime();
        double previousTime = runtime.seconds();

        while (opModeIsActive()) {

            double currentTime = runtime.seconds();
            double deltaTime = Range.clip(
                    currentTime - previousTime,
                    MIN_LOOP_TIME,
                    MAX_LOOP_TIME
            );
            previousTime = currentTime;

            // 1. TANK DRIVE (GAMEPAD 2)=======

            double leftStick = applyDeadzone(-gamepad2.left_stick_y);
            double rightStick = applyDeadzone(-gamepad2.right_stick_y);

            // Speed selection
            double speedMultiplier = NORMAL_SPEED;
            if (gamepad2.left_trigger > 0.5) {
                speedMultiplier = PRECISION_SPEED;
            } else if (gamepad2.right_trigger > 0.5) {
                speedMultiplier = TURBO_SPEED;
            }

            double targetLeft = leftStick * speedMultiplier;
            double targetRight = rightStick * speedMultiplier;

            // Acceleration ramping
            leftPower = rampPower(leftPower, targetLeft, deltaTime);
            rightPower = rampPower(rightPower, targetRight, deltaTime);

            leftMotor.setPower(leftPower);
            rightMotor.setPower(rightPower);

            // 2. ARM ELBOW (GAMEPAD 1)=====

            // D-pad UP raises the arm.
            // D-pad DOWN lowers the arm.
            if (gamepad1.dpad_up) {
                elbowPosition += 0.50 * deltaTime;
            }

            if (gamepad1.dpad_down) {
                elbowPosition -= 0.50 * deltaTime;
            }

            // Limits
            elbowPosition = Range.clip(elbowPosition, ELBOW_MIN, ELBOW_MAX);
            elbowServo.setPosition(elbowPosition);

            // 3. CLAW (GAMEPAD 1)===============

            // A toggles between open and closed.
            if (gamepad1.a && !previousA) {
                clawClosed = !clawClosed;

                if (clawClosed) {
                    clawServo.setPosition(CLAW_CLOSED);
                } else {
                    clawServo.setPosition(CLAW_OPEN);
                }
            }

            // ==================================
            // 4. SEPARATE INTAKE & SHOOTER (GAMEPAD 1)
            // ==================================

            // D-pad LEFT decreases shooter speed by 0.025 per click.
            if (gamepad1.dpad_left && !previousDpadLeft) {
                shooterPower = Range.clip(shooterPower + DECREASE_SPEED, 0.0, 1.0);
            }

            // D-pad RIGHT increases shooter speed by 0.025 per click.
            if (gamepad1.dpad_right && !previousDpadRight) {
                shooterPower = Range.clip(shooterPower + INCREASE_SPEED, 0.0, 1.0);
            }

            // X resets shooter speed back to SHOOTER_START_POWER.
            if (gamepad1.x && !previousX) {
                shooterPower = Range.clip(SHOOTER_START_POWER, 0.0, 1.0);
            }

            // RIGHT BUMPER toggles intake.
            if (gamepad1.right_bumper && !previousRB) {
                intakeOn = !intakeOn;
                if (!intakeOn) {
                    stopIntake();
                }
            }

            // LEFT BUMPER toggles shooter.
            if (gamepad1.left_bumper && !previousLB) {
                shooterOn = !shooterOn;
                if (!shooterOn) {
                    stopShooter();
                }
            }

            // B immediately disables both motors.
            if (gamepad1.b && !previousB) {
                intakeOn = false;
                shooterOn = false;
                stopFlywheel();
            }

            if (intakeOn) {
                // HexCore intake: open-loop power.
                intakeMotor.setPower(INTAKE_POWER);
            } else {
                stopIntake();
            }

            if (shooterOn) {
                if (!USE_DIRECT_SHOOTER_POWER
                        && SHOOTER_TICKS_PER_REV > 0
                        && SHOOTER_TARGET_RPM > 0) {
                    double adjustedRpm = SHOOTER_TARGET_RPM * shooterPower;
                    double targetTicksPerSecond =
                            (adjustedRpm * SHOOTER_TICKS_PER_REV) / 60.0;
                    shooterMotor.setVelocity(targetTicksPerSecond);
                } else {
                    shooterMotor.setPower(Range.clip(shooterPower, -1.0, 1.0));
                }
            } else {
                stopShooter();
            }

            // ==================================
            // 5. UPDATE BUTTON STATES
            // ==================================

            previousA = gamepad1.a;
            previousB = gamepad1.b;
            previousX = gamepad1.x;
            previousLB = gamepad1.left_bumper;
            previousRB = gamepad1.right_bumper;

            previousDpadUp = gamepad1.dpad_up;
            previousDpadDown = gamepad1.dpad_down;
            previousDpadLeft = gamepad1.dpad_left;
            previousDpadRight = gamepad1.dpad_right;

            // ==================================
            // 6. ENCODER READINGS
            // ==================================

            double leftRevs = leftMotor.getCurrentPosition() / TICKS_PER_REV;
            double rightRevs = rightMotor.getCurrentPosition() / TICKS_PER_REV;

            // ==================================
            // 7. TELEMETRY
            // ==================================

            telemetry.addLine("=== DESIGN 2 TELEOP ===");

            telemetry.addLine("--- DRIVETRAIN (GAMEPAD 2) ---");
            telemetry.addData("Drive Mode", drivingMode);
            telemetry.addData("Left Power", "%.2f", leftPower);
            telemetry.addData("Right Power", "%.2f", rightPower);
            telemetry.addData("Left Encoder", "%d (%.2f revs)",
                    leftMotor.getCurrentPosition(), leftRevs);
            telemetry.addData("Right Encoder", "%d (%.2f revs)",
                    rightMotor.getCurrentPosition(), rightRevs);

            telemetry.addLine("--- ARM (GAMEPAD 1) ---");
            telemetry.addData("Elbow Position", "%.3f", elbowPosition);
            telemetry.addData("Claw", clawClosed ? "CLOSED" : "OPEN");

            telemetry.addLine("--- FLYWHEEL (GAMEPAD 1) ---");
            telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
            telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
            telemetry.addData("Intake Power", intakeOn ? INTAKE_POWER : 0.0);
            telemetry.addData("Shooter Power Setting", "%.3f", shooterPower);
            telemetry.addData("Shooter Encoder", shooterMotor.getCurrentPosition());
            telemetry.addData("Shooter Velocity (ticks/s)", "%.1f", shooterMotor.getVelocity());
            telemetry.addData("Shooter Mode",
                    (!USE_DIRECT_SHOOTER_POWER
                            && SHOOTER_TICKS_PER_REV > 0
                            && SHOOTER_TARGET_RPM > 0)
                            ? "VELOCITY CONTROL"
                            : "DIRECT POWER (MAX)");
            telemetry.addData("Intake Encoder", "NOT AVAILABLE");

            telemetry.update();

        }

        // ======================================
        // PROGRAM SHUTDOWN
        // ======================================

        leftMotor.setPower(0);
        rightMotor.setPower(0);

        stopFlywheel();

    }

    // ==========================================
    // HELPER METHODS
    // ==========================================

    // Deadzone filtering
    private double applyDeadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0.0 : value;
    }

    // Acceleration ramping
    private double rampPower(double current, double target, double deltaTime) {
        double maxChange = ACCELERATION_RATE * deltaTime;
        double difference = Range.clip(target - current, -maxChange, maxChange);
        return current + difference;
    }

    // Stop intake motor
    private void stopIntake() {
        intakeMotor.setPower(0.0);
    }

    // Stop shooter motor (both power and velocity)
    private void stopShooter() {
        shooterMotor.setPower(0.0);
        shooterMotor.setVelocity(0.0);
    }

    // Stop both flywheel motors
    private void stopFlywheel() {
        stopIntake();
        stopShooter();
    }

}