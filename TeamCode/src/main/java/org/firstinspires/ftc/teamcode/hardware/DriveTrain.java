package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

public class DriveTrain {
    public final DcMotorEx frontLeft;
    public final DcMotorEx frontRight;
    public final DcMotorEx backLeft;
    public final DcMotorEx backRight;

    private boolean velocityControl = RobotConstants.DRIVE_VELOCITY_CONTROL;
    private boolean coast = false;
    private double frontScale = RobotConstants.FRONT_WHEEL_SCALE;
    private double backScale = RobotConstants.BACK_WHEEL_SCALE;
    private double turnFrontScale = RobotConstants.TURN_FRONT_WHEEL_SCALE;
    private double turnBackScale = RobotConstants.TURN_BACK_WHEEL_SCALE;

    public DriveTrain(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotorEx.class, RobotConstants.FRONT_LEFT_MOTOR);
        frontRight = hardwareMap.get(DcMotorEx.class, RobotConstants.FRONT_RIGHT_MOTOR);
        backLeft = hardwareMap.get(DcMotorEx.class, RobotConstants.BACK_LEFT_MOTOR);
        backRight = hardwareMap.get(DcMotorEx.class, RobotConstants.BACK_RIGHT_MOTOR);

        frontLeft.setDirection(RobotConstants.FRONT_LEFT_DIRECTION);
        frontRight.setDirection(RobotConstants.FRONT_RIGHT_DIRECTION);
        backLeft.setDirection(RobotConstants.BACK_LEFT_DIRECTION);
        backRight.setDirection(RobotConstants.BACK_RIGHT_DIRECTION);

        setCoast(false);
        resetEncoders();
    }

    public void drive(double forward, double strafe, double turn) {
        double flMove = forward + strafe;
        double frMove = forward - strafe;
        double blMove = forward - strafe;
        double brMove = forward + strafe;

        double biggest = Math.max(1.0, Math.max(
                Math.max(Math.abs(flMove + turn), Math.abs(frMove - turn)),
                Math.max(Math.abs(blMove + turn), Math.abs(brMove - turn))));

        if (velocityControl) {
            double[] wheel = {(flMove + turn) / biggest, (frMove - turn) / biggest,
                    (blMove + turn) / biggest, (brMove - turn) / biggest};
            DcMotorEx[] motors = allMotors();
            for (int i = 0; i < 4; i++) {
                double ticksPerMm = RobotConstants.WHEEL_TICKS_PER_REV[i] / (Math.PI * RobotConstants.WHEEL_DIAMETER_MM);
                motors[i].setVelocity(wheel[i] * RobotConstants.DRIVE_MAX_MM_PER_S * ticksPerMm);
            }
            return;
        }

        double limit = 1.0 / biggest;

        frontLeft.setPower((flMove * frontScale + turn * turnFrontScale) * limit);
        frontRight.setPower((frMove * frontScale - turn * turnFrontScale) * limit);
        backLeft.setPower((blMove * backScale + turn * turnBackScale) * limit);
        backRight.setPower((brMove * backScale - turn * turnBackScale) * limit);
    }

    public void setVelocityControl(boolean on) {
        velocityControl = on;
        DcMotor.RunMode mode = on ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        DcMotorEx[] motors = allMotors();
        for (int i = 0; i < 4; i++) {
            motors[i].setMode(mode);
            double f = RobotConstants.WHEEL_VELOCITY_F[i];
            if (on && f > 0) {
                double p = 0.1 * f;
                motors[i].setVelocityPIDFCoefficients(p, 0.1 * p, 0.0, f);
            }
        }
    }

    public boolean isVelocityControl() {
        return velocityControl;
    }

    public void setCoast(boolean on) {
        coast = on;
        DcMotor.ZeroPowerBehavior behavior = on ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE;
        for (DcMotorEx motor : allMotors()) {
            motor.setZeroPowerBehavior(behavior);
        }
    }

    public boolean isCoast() {
        return coast;
    }

    public void setPowers(double fl, double fr, double bl, double br) {
        frontLeft.setPower(fl * frontScale);
        frontRight.setPower(fr * frontScale);
        backLeft.setPower(bl * backScale);
        backRight.setPower(br * backScale);
    }

    public double getFrontScale() {
        return frontScale;
    }

    public double getBackScale() {
        return backScale;
    }

    public double getTurnFrontScale() {
        return turnFrontScale;
    }

    public double getTurnBackScale() {
        return turnBackScale;
    }

    public void setBackScale(double scale) {
        backScale = clampScale(scale);
    }

    public void setFrontScale(double scale) {
        frontScale = clampScale(scale);
    }

    public double getBalance() {
        return balanceOf(frontScale, backScale);
    }

    public void setBalance(double balance) {
        double[] scales = scalesFor(balance);
        frontScale = scales[0];
        backScale = scales[1];
    }

    public double getTurnBalance() {
        return balanceOf(turnFrontScale, turnBackScale);
    }

    public void setTurnBalance(double balance) {
        double[] scales = scalesFor(balance);
        turnFrontScale = scales[0];
        turnBackScale = scales[1];
    }

    public void stop() {
        setPowers(0, 0, 0, 0);
    }

    public void resetEncoders() {
        for (DcMotorEx motor : allMotors()) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }
        setVelocityControl(velocityControl);
    }

    public DcMotorEx[] allMotors() {
        return new DcMotorEx[] {frontLeft, frontRight, backLeft, backRight};
    }

    private static double clampScale(double scale) {
        return Math.max(RobotConstants.WHEEL_SCALE_MIN, Math.min(1.0, scale));
    }

    private static double balanceOf(double front, double back) {
        if (back < 1.0) {
            return -(1.0 - back);
        }
        return 1.0 - front;
    }

    private static double[] scalesFor(double balance) {
        double limit = 1.0 - RobotConstants.WHEEL_SCALE_MIN;
        balance = Math.round(balance * 100.0) / 100.0;
        balance = Math.max(-limit, Math.min(limit, balance));
        if (balance < 0) {
            return new double[] {1.0, 1.0 + balance};
        }
        return new double[] {1.0 - balance, 1.0};
    }
}
