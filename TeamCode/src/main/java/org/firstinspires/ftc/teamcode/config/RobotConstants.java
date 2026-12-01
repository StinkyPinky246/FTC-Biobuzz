package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * RobotConstants = the robot's "settings page".
 *
 * Every hardware name and every number that describes the robot lives HERE and nowhere else.
 * When we move this code to the real competition robot, this should be the main file we edit.
 *
 * Rule of thumb: if you are about to type a motor name in quotes, or a "magic number"
 * like 1120, somewhere else in the code, put it in this file instead and use it from here.
 */
public final class RobotConstants {

    // Nobody should ever do "new RobotConstants()". It is just a holder for values.
    private RobotConstants() {}

    // ---------------------------------------------------------------------------------------
    // DRIVE MOTOR NAMES
    // These must match the Driver Hub robot configuration EXACTLY (capital letters count!).
    // If the name is wrong, the OpMode crashes on INIT with "Unable to find a hardware device".
    // ---------------------------------------------------------------------------------------
    //
    // HEADS UP: on the test pushbot, the Motor Test showed FRONT and BACK are swapped
    // (left/right were correct). The config name "backLeft" actually drives the FRONT-left
    // wheel, and so on. So we match each real wheel to the name that really drives it.
    // If someone later renames the Driver Hub config or swaps the cables to match,
    // change these back to the "obvious" names.
    public static final String FRONT_LEFT_MOTOR = "backLeft";
    public static final String FRONT_RIGHT_MOTOR = "backRight";
    public static final String BACK_LEFT_MOTOR = "frontLeft";
    public static final String BACK_RIGHT_MOTOR = "frontRight";

    // Which Control Hub motor port each REAL wheel is plugged into
    // (config ports: frontLeft=0, frontRight=1, backLeft=2, backRight=3, swapped as above).
    // The code does not NEED these (the name is enough); we only show them on telemetry
    // so it is easy to find the right cable when something is wrong.
    public static final int FRONT_LEFT_PORT = 2;
    public static final int FRONT_RIGHT_PORT = 3;
    public static final int BACK_LEFT_PORT = 0;
    public static final int BACK_RIGHT_PORT = 1;

    // ---------------------------------------------------------------------------------------
    // DRIVE MOTOR DIRECTIONS
    // Motors on the left and right sides face opposite ways, so "positive power" spins
    // them opposite ways. We flip one side so that positive power = robot goes FORWARD
    // for every wheel.
    //
    // These are a STARTING GUESS (left side reversed is the usual setup).
    // Use the "Motor Test" OpMode to check each wheel, and flip any wheel that spins backward.
    // ---------------------------------------------------------------------------------------
    public static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction BACK_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // ---------------------------------------------------------------------------------------
    // MOTOR + WHEEL NUMBERS
    // ---------------------------------------------------------------------------------------

    // AndyMark NeveRest 40 gearmotor: the encoder counts 28 "ticks" per turn of the motor
    // itself, and the 40:1 gearbox means the output shaft turns once every 40 motor turns.
    // 28 x 40 = 1120 ticks for ONE full turn of the wheel.
    public static final double DRIVE_TICKS_PER_REV = 1120.0;

    // Wheel diameter in millimeters. Used in Step 3 ("drive a set distance").
    // Our wheels: goBILDA 96mm Mecanum Wheel Set (70A durometer, bearing-supported rollers).
    public static final double WHEEL_DIAMETER_MM = 96.0;

    // How many encoder ticks it takes to roll ONE millimeter.
    // One wheel turn rolls the robot one circumference = pi x diameter = about 301.6 mm.
    // So: ticks per mm = ticks per turn / mm per turn = 1120 / 301.6 = about 3.71.
    public static final double DRIVE_TICKS_PER_MM = DRIVE_TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_MM);

    // ---------------------------------------------------------------------------------------
    // MOTOR TEST SETTINGS
    // ---------------------------------------------------------------------------------------

    // How hard to spin a wheel in the Motor Test. 0.3 = 30% power: slow and safe.
    public static final double MOTOR_TEST_POWER = 0.3;

    // ---------------------------------------------------------------------------------------
    // TELEOP DRIVING SETTINGS
    // ---------------------------------------------------------------------------------------

    // Top speed in normal mode (1.0 = full power). Lower it if drivers find the robot too wild.
    public static final double TELEOP_MAX_POWER = 1.0;

    // While the slow-mode button is held, every motor power is multiplied by this.
    // 0.35 = 35% speed, good for lining up precisely.
    public static final double SLOW_MODE_SCALE = 0.35;

    // Joysticks rarely sit at exactly 0 when you let go ("stick drift").
    // Any stick value smaller than this is treated as 0 so the robot doesn't creep.
    public static final double STICK_DEADZONE = 0.05;

    // Mecanum wheels strafe (drive sideways) a bit slower than they drive forward,
    // because the rollers slip. Multiplying the sideways input by a little more than 1
    // makes the robot strafe about as fast as it drives forward. Tune by feel: if diagonal
    // driving curves, adjust this between 1.0 and 1.2.
    public static final double STRAFE_CORRECTION = 1.1;

    // VELOCITY CONTROL ("cruise control" for each wheel).
    //   false = plain power: 0.5 means "half the battery's push". A wheel with more friction
    //           or a weaker motor simply spins slower, so the robot drifts or turns when strafing.
    //   true  = each motor uses its encoder to hold a SPEED: 0.5 means "half of top speed",
    //           and the motor adds or removes push to keep that speed. All wheels match better.
    // Needs working encoders on all four drive motors (we saw them count in Motor Test).
    // Can also be flipped live in TeleOp with the BACK button, to compare.
    public static final boolean DRIVE_VELOCITY_CONTROL = true;

    // With velocity control on, we never ask for 100% speed: a weak motor can't go faster
    // than its own top speed, so the strong ones must leave room to slow down and match it.
    // 0.85 = top speed is 85% of the motor's max. Lower it if the robot still turns at full stick.
    public static final double VELOCITY_CONTROL_HEADROOM = 0.85;

    // ---------------------------------------------------------------------------------------
    // ENCODER DRIVE AUTO (Step 3: drive a set distance, pause, drive back)
    // ---------------------------------------------------------------------------------------

    // How far to drive forward, in millimeters. 600 mm = about 2 feet (one field tile).
    public static final double ENCODER_DRIVE_DISTANCE_MM = 600.0;

    // Motor power while driving the distance. Slower = more accurate, less wheel slip.
    public static final double ENCODER_DRIVE_POWER = 0.4;

    // How long to wait (seconds) between driving out and driving back.
    public static final double ENCODER_DRIVE_PAUSE_S = 1.0;

    // Safety: if a move takes longer than this (seconds), give up and stop the motors.
    // (For example if the robot is stuck against a wall.)
    public static final double ENCODER_DRIVE_TIMEOUT_S = 6.0;

    // Where run results are saved on the Control Hub (a spreadsheet-style CSV file).
    public static final String ENCODER_DRIVE_LOG_FILE = "encoder_drive_runs.csv";
}
