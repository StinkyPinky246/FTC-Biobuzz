package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

/**
 * DriveTrain = the four mecanum wheels, packaged up so every OpMode can use them the same way.
 *
 * Instead of each OpMode looking up motors and setting directions on its own (and maybe
 * getting it slightly different), they all do:
 *
 *     DriveTrain drive = new DriveTrain(hardwareMap);
 *     drive.drive(forward, strafe, turn);
 *
 * All names and directions come from RobotConstants.
 */
public class DriveTrain {

    public final DcMotorEx frontLeft;
    public final DcMotorEx frontRight;
    public final DcMotorEx backLeft;
    public final DcMotorEx backRight;

    /** Finds the four motors and sets them up. Call this during INIT. */
    public DriveTrain(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotorEx.class, RobotConstants.FRONT_LEFT_MOTOR);
        frontRight = hardwareMap.get(DcMotorEx.class, RobotConstants.FRONT_RIGHT_MOTOR);
        backLeft = hardwareMap.get(DcMotorEx.class, RobotConstants.BACK_LEFT_MOTOR);
        backRight = hardwareMap.get(DcMotorEx.class, RobotConstants.BACK_RIGHT_MOTOR);

        frontLeft.setDirection(RobotConstants.FRONT_LEFT_DIRECTION);
        frontRight.setDirection(RobotConstants.FRONT_RIGHT_DIRECTION);
        backLeft.setDirection(RobotConstants.BACK_LEFT_DIRECTION);
        backRight.setDirection(RobotConstants.BACK_RIGHT_DIRECTION);

        for (DcMotorEx motor : allMotors()) {
            // BRAKE: when power is 0 the wheels hold still instead of coasting.
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        resetEncoders();
    }

    /**
     * Drive the robot using mecanum math. All three inputs go from -1 to +1.
     *
     * @param forward +1 = full speed forward,     -1 = full speed backward
     * @param strafe  +1 = full speed to the RIGHT, -1 = to the left
     * @param turn    +1 = spin clockwise (right),  -1 = counter-clockwise (left)
     *
     * HOW MECANUM WORKS (the short version):
     *   The rollers on each wheel sit at 45 degrees, so each wheel pushes the robot
     *   diagonally. By mixing which wheels go forward or backward, the diagonal pushes
     *   add up to forward, sideways, or spinning:
     *
     *     forward: all four wheels forward
     *     strafe right: front-left and back-right forward, the other two backward
     *     turn right: both LEFT wheels forward, both RIGHT wheels backward
     *
     *   We just add up those three "recipes" for each wheel.
     */
    public void drive(double forward, double strafe, double turn) {
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;

        // A motor can't go faster than 1.0. If any wheel's number came out bigger than 1,
        // shrink ALL four by the same amount so the robot still moves in the right direction
        // (just a bit slower) instead of cutting off one wheel and driving crooked.
        double biggest = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));

        setPowers(fl / biggest, fr / biggest, bl / biggest, br / biggest);
    }

    /** Set each wheel's power directly (-1 to +1). */
    public void setPowers(double fl, double fr, double bl, double br) {
        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        backLeft.setPower(bl);
        backRight.setPower(br);
    }

    /** Stop all four wheels. */
    public void stop() {
        setPowers(0, 0, 0, 0);
    }

    /** Set every encoder count back to 0, then go back to plain power control. */
    public void resetEncoders() {
        for (DcMotorEx motor : allMotors()) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            // RUN_WITHOUT_ENCODER = "just use the power I give you".
            // The encoder still COUNTS; the motor just doesn't use it to control speed.
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /** All four motors in a fixed order: FL, FR, BL, BR. Handy for loops. */
    public DcMotorEx[] allMotors() {
        return new DcMotorEx[] {frontLeft, frontRight, backLeft, backRight};
    }
}
