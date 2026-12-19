package org.firstinspires.ftc.teamcode;

/** Central configuration for the BIOBUZZ autonomous system. */
public final class AutonomousConfig {
    private AutonomousConfig() { }

    public static final String LEFT_DRIVE = "leftMotor";
    public static final String RIGHT_DRIVE = "rightMotor";
    public static final String INTAKE = "intakeMotor";
    public static final String SHOOTER = "shooterMotor";
    public static final String ELBOW = "elbowServo";
    public static final String CLAW = "clawServo";
    public static final String IMU = "imu";
    public static final String CAMERA = "hiveCamera";

    public static final boolean HUB_LOGO_UP = true;
    public static final boolean HUB_USB_FORWARD = true;

    public static final int GRID_ROWS = 12;
    public static final int GRID_COLS = 12;
    public static final double TILE_SIZE_IN = 24.0;
    public static final double CELL_SIZE_IN = 12.0;

    public static int[][] START_CELLS = new int[0][2];
    public static int[][] PARK_CELLS = new int[0][2];
    public static int[][] HIVE_CELLS = new int[0][2];
    public static String ALLIANCE = "RED";

    // Field frame: +X is right/east, +Y is up/north; 0 degrees points +X.
    // Heading increases counter-clockwise. Robot front points along heading.
    public static double START_HEADING_DEG = 0.0;
    public static double START_X_IN = 0.0;
    public static double START_Y_IN = 0.0;

    public static final double ROBOT_LENGTH_IN = 18.0;
    public static final double ROBOT_WIDTH_IN = 18.0;

    // Robot-local offsets: +X is robot-right, +Y is robot-forward.
    // Shooter outlet is 3.5 in left and 8 in behind robot center.
    public static final double SHOOTER_OFFSET_X_IN = -3.5;
    public static final double SHOOTER_OFFSET_Y_IN = -8.0;
    public static final double SHOOTER_OUTLET_HEIGHT_MM = 2.0;

    // Camera is 9 in left of robot center, at mid-length, ~4 in high.
    public static final double CAMERA_OFFSET_X_IN = -9.0;
    public static final double CAMERA_OFFSET_Y_IN = 0.0;
    public static final double CAMERA_OFFSET_Z_IN = 4.0;
    public static final double CAMERA_YAW_OFFSET_DEG = 0.0;
    public static final double CAMERA_PITCH_DEG = 45.0;
    public static final double CAMERA_ROLL_OFFSET_DEG = 0.0;

    // 20:1 gearbox, 560 encoder counts per output-shaft revolution,
    // 90 mm wheel. This is the theoretical conversion; calibrate on carpet.
    public static final double DRIVE_ENCODER_TICKS_PER_OUTPUT_REV = 560.0;
    public static final double DRIVE_WHEEL_DIAMETER_MM = 90.0;
    public static final double DRIVE_WHEEL_DIAMETER_IN = DRIVE_WHEEL_DIAMETER_MM / 25.4;
    public static final double DRIVE_TICKS_PER_INCH =
            DRIVE_ENCODER_TICKS_PER_OUTPUT_REV / (Math.PI * DRIVE_WHEEL_DIAMETER_IN);

    // Must be measured on the actual field. Zero intentionally blocks shooting.
    public static final double LAUNCH_DISTANCE_IN = 0.0;

    public static final double POSITION_TOLERANCE_IN = 1.5;
    public static final double HEADING_TOLERANCE_DEG = 3.0;
    public static final double DRIVE_TURN_KP = 0.012;
    public static final double TURN_KP = 0.012;
    public static final double DRIVE_POWER = 0.30;
    public static final double TURN_POWER = 0.25;
    public static final double MIN_DRIVE_POWER = 0.10;
    public static final double MIN_TURN_POWER = 0.09;

    public static final double AUTO_SECONDS = 30.0;
    public static final double PARKING_RESERVE_SECONDS = 5.0;
    public static final double MAX_SHOOTING_SECONDS = 8.0;
    public static final double INTAKE_POWER = 0.35;
    public static final double SHOOTER_POWER = 0.30;
    public static final int EXPECTED_PRELOADS = 4;

    // Deliberately false until drivetrain and launch calibration are verified.
    public static final boolean ENABLE_MOTION = false;
}
