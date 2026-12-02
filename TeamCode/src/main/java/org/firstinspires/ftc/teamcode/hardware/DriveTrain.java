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
    private double frontScale = RobotConstants.FRONT_WHEEL_SCALE;
    private double backScale = RobotConstants.BACK_WHEEL_SCALE;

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
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        resetEncoders();
    }

    public void drive(double forward, double strafe, double turn) {
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;

        double biggest = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));

        double limit = velocityControl ? RobotConstants.VELOCITY_CONTROL_HEADROOM : 1.0;

        setPowers(fl / biggest * limit, fr / biggest * limit, bl / biggest * limit, br / biggest * limit);
    }

    public void setVelocityControl(boolean on) {
        velocityControl = on;
        DcMotor.RunMode mode = on ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        for (DcMotorEx motor : allMotors()) {
            motor.setMode(mode);
        }
    }

    public boolean isVelocityControl() {
        return velocityControl;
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

    public void setBackScale(double scale) {
        backScale = Math.max(RobotConstants.WHEEL_SCALE_MIN, Math.min(1.0, scale));
    }

    public void setFrontScale(double scale) {
        frontScale = Math.max(RobotConstants.WHEEL_SCALE_MIN, Math.min(1.0, scale));
    }

    public double getBalance() {
        if (backScale < 1.0) {
            return -(1.0 - backScale);
        }
        return 1.0 - frontScale;
    }

    public void setBalance(double balance) {
        double limit = 1.0 - RobotConstants.WHEEL_SCALE_MIN;
        balance = Math.round(balance * 100.0) / 100.0;
        balance = Math.max(-limit, Math.min(limit, balance));
        if (balance < 0) {
            frontScale = 1.0;
            backScale = 1.0 + balance;
        } else {
            frontScale = 1.0 - balance;
            backScale = 1.0;
        }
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
}
