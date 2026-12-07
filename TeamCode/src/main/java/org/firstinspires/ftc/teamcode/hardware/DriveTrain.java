package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

public class DriveTrain {
    public final DcMotorEx frontLeft;
    public final DcMotorEx frontRight;
    public final DcMotorEx backLeft;
    public final DcMotorEx backRight;

    private final VoltageSensor battery;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double voltage = 12.0;
    private boolean feedforward = RobotConstants.DRIVE_FEEDFORWARD;
    private boolean coast = false;
    private double frontScale = RobotConstants.FRONT_WHEEL_SCALE;
    private double backScale = RobotConstants.BACK_WHEEL_SCALE;
    private double turnFrontScale = RobotConstants.TURN_FRONT_WHEEL_SCALE;
    private double turnBackScale = RobotConstants.TURN_BACK_WHEEL_SCALE;
    private double[] trims = RobotConstants.WHEEL_TRIM.clone();
    private final double[] lastPowers = new double[4];
    private final double[] lastCommand = new double[3];

    public DriveTrain(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotorEx.class, RobotConstants.FRONT_LEFT_MOTOR);
        frontRight = hardwareMap.get(DcMotorEx.class, RobotConstants.FRONT_RIGHT_MOTOR);
        backLeft = hardwareMap.get(DcMotorEx.class, RobotConstants.BACK_LEFT_MOTOR);
        backRight = hardwareMap.get(DcMotorEx.class, RobotConstants.BACK_RIGHT_MOTOR);

        frontLeft.setDirection(RobotConstants.FRONT_LEFT_DIRECTION);
        frontRight.setDirection(RobotConstants.FRONT_RIGHT_DIRECTION);
        backLeft.setDirection(RobotConstants.BACK_LEFT_DIRECTION);
        backRight.setDirection(RobotConstants.BACK_RIGHT_DIRECTION);

        battery = hardwareMap.voltageSensor.iterator().next();
        voltage = battery.getVoltage();

        setCoast(false);
        resetEncoders();
    }

    public void drive(double forward, double strafe, double turn) {
        lastCommand[0] = forward;
        lastCommand[1] = strafe;
        lastCommand[2] = turn;
        double flMove = forward + strafe;
        double frMove = forward - strafe;
        double blMove = forward - strafe;
        double brMove = forward + strafe;

        double biggest = Math.max(1.0, Math.max(
                Math.max(Math.abs(flMove + turn), Math.abs(frMove - turn)),
                Math.max(Math.abs(blMove + turn), Math.abs(brMove - turn))));

        if (feedforward) {
            refreshVoltage();
            double[] wheel = {(flMove + turn) / biggest, (frMove - turn) / biggest,
                    (blMove + turn) / biggest, (brMove - turn) / biggest};
            DcMotorEx[] motors = allMotors();
            for (int i = 0; i < 4; i++) {
                double target = wheel[i] * RobotConstants.DRIVE_MAX_MM_PER_S * trims[i];
                double power = RobotConstants.WHEEL_KV[i] * target;
                if (Math.abs(wheel[i]) > 0.01) {
                    power += Math.signum(wheel[i]) * RobotConstants.WHEEL_KS[i];
                }
                power *= 12.0 / voltage;
                lastPowers[i] = Math.max(-1.0, Math.min(1.0, power));
                motors[i].setPower(lastPowers[i]);
            }
            return;
        }

        double limit = 1.0 / biggest;

        setRaw((flMove * frontScale + turn * turnFrontScale) * limit,
                (frMove * frontScale - turn * turnFrontScale) * limit,
                (blMove * backScale + turn * turnBackScale) * limit,
                (brMove * backScale - turn * turnBackScale) * limit);
    }

    public void setTrims(double[] newTrims) {
        trims = newTrims.clone();
    }

    public double[] getTrims() {
        return trims.clone();
    }

    public void setFeedforward(boolean on) {
        feedforward = on;
    }

    public boolean isFeedforward() {
        return feedforward;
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
        lastCommand[0] = 0;
        lastCommand[1] = 0;
        lastCommand[2] = 0;
        setRaw(fl * frontScale, fr * frontScale, bl * backScale, br * backScale);
    }

    private void setRaw(double fl, double fr, double bl, double br) {
        lastPowers[0] = fl;
        lastPowers[1] = fr;
        lastPowers[2] = bl;
        lastPowers[3] = br;
        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        backLeft.setPower(bl);
        backRight.setPower(br);
    }

    public double[] lastPowers() {
        return lastPowers.clone();
    }

    public double[] lastCommand() {
        return lastCommand.clone();
    }

    public double voltage() {
        refreshVoltage();
        return voltage;
    }

    private void refreshVoltage() {
        if (voltageTimer.seconds() > 0.25) {
            voltage = Math.max(8.0, battery.getVoltage());
            voltageTimer.reset();
        }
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
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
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
