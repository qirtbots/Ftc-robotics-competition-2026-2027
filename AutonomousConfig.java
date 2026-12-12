
package org.firstinspires.ftc.teamcode;

public final class AutonomousConfig {

    private AutonomousConfig() {}

    // Hardware configuration names
    public static final String LEFT_DRIVE = "leftMotor";
    public static final String RIGHT_DRIVE = "rightMotor";
    public static final String INTAKE = "intakeMotor";
    public static final String SHOOTER = "shooterMotor";
    public static final String ELBOW = "elbowServo";
    public static final String CLAW = "clawServo";
    public static final String IMU = "imu";
    public static final String CAMERA = "hiveCamera";

    // REV Hub orientation.
    // VERIFY these against the physical Control Hub mounting.
    public static final boolean HUB_LOGO_UP = true;
    public static final boolean HUB_USB_FORWARD = true;

    // Field grid: 6 x 6 physical tiles, each split into 4.
    public static final int GRID_ROWS = 12;
    public static final int GRID_COLS = 12;

    public static final double TILE_SIZE_IN = 24.0;
    public static final double CELL_SIZE_IN = TILE_SIZE_IN / 2.0;

    /*
     * Coordinates are {column, row}.
     *
     * Copy the actual coordinates exported by your HTML editor.
     * Do not leave these arrays empty when you run the OpMode.
     */

    public static final int[][] START_CELLS = {
            // Paste 4 starting cells here.
    };

    public static final int[][] PARK_CELLS = {
            // Paste 4 parking cells here.
    };

    public static final int[][] HIVE_CELLS = {
            // Paste 8 HIVE cells here.
    };

    // Field coordinate system: +X right, +Y forward.
    public static final double START_HEADING_DEG = 0.0;

    // Initial field position placeholders.
    // These are replaced by the center of START_CELLS in the OpMode.
    public static final double START_X_IN = 0.0;
    public static final double START_Y_IN = 0.0;

    // HIVE reference position placeholders.
    // Must be calibrated against the actual field and tag location.
    public static final double HIVE_X_IN = 0.0;
    public static final double HIVE_Y_IN = 0.0;
    public static final double HIVE_TAG_OFFSET_X_IN = 0.0;
    public static final double HIVE_TAG_OFFSET_Y_IN = 0.0;

    // Camera mounting calibration placeholders.
    public static final double CAMERA_BEARING_SIGN = 1.0;
    public static final double CAMERA_YAW_OFFSET_DEG = 0.0;
    public static final double CAMERA_OFFSET_X_IN = 0.0;
    public static final double CAMERA_OFFSET_Y_IN = 0.0;

    // Robot measurements. Measure before using motion.
    public static final double ROBOT_LENGTH_IN = 0.0;
    public static final double ROBOT_WIDTH_IN = 0.0;
    public static final double SHOOTER_OFFSET_IN = 0.0;
    public static final double LAUNCH_DISTANCE_IN = 0.0;

    // Drive calibration.
    public static final double DRIVE_TICKS_PER_INCH = 0.0;

    // Navigation tuning.
    public static final double POSITION_TOLERANCE_IN = 1.5;
    public static final double HEADING_TOLERANCE_DEG = 3.0;
    public static final double DRIVE_TURN_KP = 0.015;
    public static final double TURN_KP = 0.015;
    public static final double DRIVE_POWER = 0.30;
    public static final double TURN_POWER = 0.25;

    // Autonomous timing.
    public static final double AUTO_SECONDS = 30.0;
    public static final double PARKING_RESERVE_SECONDS = 5.0;
    public static final double MAX_SHOOTING_SECONDS = 8.0;

    // Intake and shooter.
    public static final double INTAKE_POWER = 0.35;
    public static final double SHOOTER_POWER = 0.30;
    public static final int EXPECTED_PRELOADS = 4;

    // SAFETY LOCK.
    // Keep false until the robot is calibrated and tested.
    public static final boolean ENABLE_MOTION = false;
}
