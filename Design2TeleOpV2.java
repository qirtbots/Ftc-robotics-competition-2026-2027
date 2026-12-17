
package org.firstinspires.ftc.teamcode.Opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.hardware.DcMotorEx;
@TeleOp(name="Design2TeleOpV2", group = "Design 2")
public class Design2TeleOpV2 extends LinearOpMode {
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

    private static final double ACCELERATION_RATE = 3.0;

    private static final double MIN_LOOP_TIME = 0.001;
    private static final double MAX_LOOP_TIME = 0.100;

    private double leftPower = 0.0;
    private double rightPower = 0.0;

    private String drivingMode = "TANK";



    // ARM SETTINGS====================


    // Initial elbow position
    private double elbowPosition = 0.50;

    // Approximate  limits(note:needs calibration)

    private static final double ELBOW_MIN = 0.333;
    private static final double ELBOW_MAX = 0.667;

    private static final double ELBOW_STEP = 0.01;

    // Claw positions,(note:needs calibration)

    private static final double CLAW_OPEN = 0.20;
    private static final double CLAW_CLOSED = 0.80;

    private boolean clawClosed = false;



    // FLYWHEEL SETTINGS============


    // HexCore intake

    private static final double INTAKE_POWER = 0.35;

    // UltraPlanetary shooter (encoder).

    // PLACEHOLDER: Determine actual output ticks/revolution.
    private static final double SHOOTER_TICKS_PER_REV = 0.0;

    // PLACEHOLDER: Determine desired shooter RPM.
    private static final double SHOOTER_TARGET_RPM = 0.0;

    // Temporary power setting until RPM is calibrated.
    private static final double SHOOTER_START_POWER = 0.30;

    private boolean intakeOn = false;
    private boolean shooterOn = false;



    // BUTTON TRACKING========


    private boolean previousA = false;
    private boolean previousB = false;
    private boolean previousLB = false;
    private boolean previousRB = false;
    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;



    // MAIN PROGRAM==========


    @Override
    public void runOpMode() {


        // HARDWARE MAPPING========


        leftMotor = hardwareMap.get(
                DcMotor.class, "leftMotor");

        rightMotor = hardwareMap.get(
                DcMotor.class, "rightMotor");

        elbowServo = hardwareMap.get(
                Servo.class, "elbowServo");

        clawServo = hardwareMap.get(
                Servo.class, "clawServo");

        intakeMotor = hardwareMap.get(
                DcMotor.class, "intakeMotor");

        shooterMotor = hardwareMap.get(
                DcMotorEx.class, "shooterMotor");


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
        shooterMotor.setDirection(DcMotor.Direction.FORWARD);


        // --------------------------------------
        // ENCODER CONFIGURATION
        // --------------------------------------

        // Reset drivetrain encoders.

        leftMotor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        rightMotor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Reset shooter encoder.

        shooterMotor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);


        // Drivetrain uses encoder-enabled operation.

        leftMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        rightMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        // Shooter uses encoder-enabled operation.

        shooterMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        // HexCore has no encoder.

        intakeMotor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        // ZERO POWER BEHAVIOR=======

        leftMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        rightMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        intakeMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        shooterMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);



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


            // 1. TANK DRIVE=======


            double leftStick = applyDeadzone(
                    -gamepad1.left_stick_y);

            double rightStick = applyDeadzone(
                    -gamepad1.right_stick_y);


            // Speed selection

            double speedMultiplier = NORMAL_SPEED;

            if (gamepad1.left_trigger > 0.5) {

                speedMultiplier = PRECISION_SPEED;

            } else if (gamepad1.right_trigger > 0.5) {

                speedMultiplier = TURBO_SPEED;

            }


            double targetLeft = leftStick * speedMultiplier;
            double targetRight = rightStick * speedMultiplier;


            // Acceleration ramping

            leftPower = rampPower(
                    leftPower, targetLeft, deltaTime);

            rightPower = rampPower(
                    rightPower, targetRight, deltaTime);


            leftMotor.setPower(leftPower);
            rightMotor.setPower(rightPower);



            // 2. ARM ELBOW=====

            //-------------------------------------------
            // D-pad UP raises the arm.
            // D-pad DOWN lowers the arm.

            // ==========================================
// ARM ELBOW CONTROL - CONTINUOUS MOVEMENT
// ==========================================

            if (gamepad1.dpad_up) {

                elbowPosition += 0.50 * deltaTime;

            }

            if (gamepad1.dpad_down) {

                elbowPosition -= 0.50 * deltaTime;

            }

//  limits

            elbowPosition = Range.clip(
                    elbowPosition,
                    ELBOW_MIN,
                    ELBOW_MAX
            );

            elbowServo.setPosition(elbowPosition);



            // 3. CLAW===============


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
            // 4. SEPARATE INTAKE & SHOOTER
            // ==================================

            // RIGHT BUMPER toggles intake.

            if (gamepad1.right_bumper && !previousRB) {

                intakeOn = !intakeOn;

            }

            // LEFT BUMPER toggles shooter.

            if (gamepad1.left_bumper && !previousLB) {

                shooterOn = !shooterOn;

            }

            // B immediately disables both motors.

            if (gamepad1.b && !previousB) {

                intakeOn = false;
                shooterOn = false;

            }


            if (intakeOn) {

                // HexCore intake: open-loop power.

                intakeMotor.setPower(INTAKE_POWER);

            } else {

                intakeMotor.setPower(0.0);

            }

            if (shooterOn) {

                // Shooter: encoder-based operation.
                // Use velocity control once calibrated.

                if (SHOOTER_TICKS_PER_REV > 0
                        && SHOOTER_TARGET_RPM > 0) {

                    double targetTicksPerSecond =
                            (SHOOTER_TARGET_RPM
                                    * SHOOTER_TICKS_PER_REV) / 60.0;

                    shooterMotor.setVelocity(
                            targetTicksPerSecond);

                } else {

                    // Temporary setting until gearbox
                    // and target RPM are established.

                    shooterMotor.setPower(
                            SHOOTER_START_POWER);

                }

            } else {

                shooterMotor.setPower(0.0);

            }


            // ==================================
            // 5. UPDATE BUTTON STATES
            // ==================================

            previousA = gamepad1.a;
            previousB = gamepad1.b;
            previousLB = gamepad1.left_bumper;
            previousRB = gamepad1.right_bumper;

            previousDpadUp = gamepad1.dpad_up;
            previousDpadDown = gamepad1.dpad_down;


            // ==================================
            // 6. ENCODER READINGS
            // ==================================

            double leftRevs =
                    leftMotor.getCurrentPosition()
                            / TICKS_PER_REV;

            double rightRevs =
                    rightMotor.getCurrentPosition()
                            / TICKS_PER_REV;


            // ==================================
            // 7. TELEMETRY
            // ==================================

            telemetry.addLine("=== DESIGN 2 TELEOP ===");

            telemetry.addLine("--- DRIVETRAIN ---");

            telemetry.addData("Drive Mode", drivingMode);

            telemetry.addData("Left Power",
                    "%.2f", leftPower);

            telemetry.addData("Right Power",
                    "%.2f", rightPower);

            telemetry.addData("Left Encoder",
                    "%d (%.2f revs)",
                    leftMotor.getCurrentPosition(), leftRevs);

            telemetry.addData("Right Encoder",
                    "%d (%.2f revs)",
                    rightMotor.getCurrentPosition(), rightRevs);


            telemetry.addLine("--- ARM ---");

            telemetry.addData("Elbow Position",
                    "%.3f", elbowPosition);

            telemetry.addData("Claw",
                    clawClosed ? "CLOSED" : "OPEN");


            telemetry.addLine("--- FLYWHEEL ---");

            telemetry.addData("Intake",
                    intakeOn ? "ON" : "OFF");

            telemetry.addData("Shooter",
                    shooterOn ? "ON" : "OFF");

            telemetry.addData("Intake Power",
                    intakeOn ? INTAKE_POWER : 0.0);

            telemetry.addData("Shooter Encoder",
                    shooterMotor.getCurrentPosition());

            telemetry.addData("Shooter Mode",
                    (SHOOTER_TICKS_PER_REV > 0
                            && SHOOTER_TARGET_RPM > 0)
                            ? "VELOCITY CONTROL"
                            : "TEMPORARY POWER");

            telemetry.addData("Intake Encoder",
                    "NOT AVAILABLE");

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

        return Math.abs(value) < DEADZONE
                ? 0.0 : value;

    }


    // Acceleration ramping

    private double rampPower(
            double current,
            double target,
            double deltaTime) {

        double maxChange = ACCELERATION_RATE * deltaTime;

        double difference = Range.clip(
                target - current,
                -maxChange,
                maxChange
        );

        return current + difference;

    }


    // Stop both flywheel motors

    private void stopFlywheel() {

        intakeMotor.setPower(0.0);
        shooterMotor.setPower(0.0);

    }

}
