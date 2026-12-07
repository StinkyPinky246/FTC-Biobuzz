package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

public final class RobotConstants {
    private RobotConstants() {}

    public static final String FRONT_LEFT_MOTOR = "frontLeft";
    public static final String FRONT_RIGHT_MOTOR = "frontRight";
    public static final String BACK_LEFT_MOTOR = "backLeft";
    public static final String BACK_RIGHT_MOTOR = "backRight";

    public static final int FRONT_LEFT_PORT = 0;
    public static final int FRONT_RIGHT_PORT = 1;
    public static final int BACK_LEFT_PORT = 2;
    public static final int BACK_RIGHT_PORT = 3;

    public static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction BACK_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;

    public static final double DRIVE_TICKS_PER_REV = 1120.0;

    public static final double WHEEL_DIAMETER_MM = 96.0;

    public static final double DRIVE_TICKS_PER_MM = DRIVE_TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_MM);

    public static final double MOTOR_TEST_POWER = 0.3;

    public static final double TELEOP_MAX_POWER = 1.0;

    public static final double SLOW_MODE_SCALE = 0.35;

    public static final double STICK_DEADZONE = 0.08;

    public static final double STRAFE_CORRECTION = 1.49;

    public static final double FRONT_WHEEL_SCALE = 1.0;

    public static final double BACK_WHEEL_SCALE = 0.4;

    public static final double TURN_FRONT_WHEEL_SCALE = 1.0;

    public static final double TURN_BACK_WHEEL_SCALE = 0.4;

    public static final boolean TELEOP_COAST_ON_RELEASE = false;

    public static final double DRIVE_ACCEL_PER_S = 3.0;

    public static final double DRIVE_DECEL_PER_S = 1.5;

    public static final double WHEEL_SCALE_STEP = 0.02;

    public static final double WHEEL_SCALE_MIN = 0.01;

    public static final String PINPOINT_NAME = "pinpoint";

    public static final boolean DRIVE_FEEDFORWARD = true;

    public static final double[] WHEEL_KS = {0.0445, 0.0445, 0.0474, 0.0474};

    public static final double[] WHEEL_KV = {0.0014365, 0.0014365, 0.0005761, 0.0005761};

    public static final double DRIVE_MAX_MM_PER_S = 600.0;

    public static final double[] WHEEL_TRIM = {1.0, 1.0, 1.0, 1.0};

    public static final boolean POD_FORWARD_ON_Y = true;

    public static final int POD_FORWARD_SIGN = -1;

    public static final int POD_LEFT_SIGN = 1;

    public static final double POD_ANGLE_DEG = -4.0;

    public static final double FORWARD_POD_LEFT_MM = -27.0;

    public static final double SIDE_POD_FORWARD_MM = 56.0;

    public static final double POD_TICKS_PER_MM = 19.89436789;

    public static final double TURN_RADIUS_MM = 264.0;

    public static final double BUTTON_DRIVE_SPEED = 0.5;

    public static final boolean HEADING_HOLD = true;

    public static final double HEADING_KP = 1.5;

    public static final double HEADING_KD = 0.08;

    public static final double HEADING_MAX_CORRECTION = 0.35;

    public static final double HEADING_LOCK_RATE = 0.5;

    public static final double ENCODER_DRIVE_DISTANCE_MM = 600.0;

    public static final double ENCODER_DRIVE_POWER = 0.4;

    public static final double ENCODER_DRIVE_PAUSE_S = 1.0;

    public static final double ENCODER_DRIVE_TIMEOUT_S = 6.0;

    public static final String ENCODER_DRIVE_LOG_FILE = "encoder_drive_runs.csv";
}
