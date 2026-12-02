package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

@TeleOp(name = "Motor Test", group = "Tests")
public class MotorTest extends LinearOpMode {
    private static final int FL = 0;
    private static final int FR = 1;
    private static final int BL = 2;
    private static final int BR = 3;

    private static final String[] WHEEL_LABELS = {"Front-left", "Front-right", "Back-left", "Back-right"};

    private static final String VERSION = "Motor Test v6 (front/back names fixed)";

    private final DcMotorEx[] motors = new DcMotorEx[4];

    @Override
    public void runOpMode() {
        motors[FL] = hardwareMap.get(DcMotorEx.class, RobotConstants.FRONT_LEFT_MOTOR);
        motors[FR] = hardwareMap.get(DcMotorEx.class, RobotConstants.FRONT_RIGHT_MOTOR);
        motors[BL] = hardwareMap.get(DcMotorEx.class, RobotConstants.BACK_LEFT_MOTOR);
        motors[BR] = hardwareMap.get(DcMotorEx.class, RobotConstants.BACK_RIGHT_MOTOR);

        motors[FL].setDirection(RobotConstants.FRONT_LEFT_DIRECTION);
        motors[FR].setDirection(RobotConstants.FRONT_RIGHT_DIRECTION);
        motors[BL].setDirection(RobotConstants.BACK_LEFT_DIRECTION);
        motors[BR].setDirection(RobotConstants.BACK_RIGHT_DIRECTION);

        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        resetEncoders();

        telemetry.addLine(VERSION);
        telemetry.addLine("Motor Test ready. Put the robot on a box (wheels off the ground).");
        telemetry.addLine("Gamepad: press START + A on the controller so it becomes gamepad 1.");
        telemetry.addLine("Press START, then hold X, Y, A or B.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_down) {
                resetEncoders();
            }

            boolean[] held = {
                    gamepad1.x,
                    gamepad1.y,
                    gamepad1.a,
                    gamepad1.b
            };
            int heldCount = 0;
            for (boolean h : held) {
                if (h) heldCount++;
            }

            double[] power = new double[4];
            String status;
            if (gamepad1.dpad_up) {
                for (int i = 0; i < 4; i++) power[i] = RobotConstants.MOTOR_TEST_POWER;
                status = "ALL wheels forward";
            } else if (heldCount > 1) {
                status = "Press only ONE button at a time";
            } else if (heldCount == 1) {
                int wheel = indexOfHeld(held);
                power[wheel] = RobotConstants.MOTOR_TEST_POWER;
                status = "Running: " + WHEEL_LABELS[wheel];
            } else {
                status = "Stopped (hold X, Y, A or B)";
            }

            for (int i = 0; i < 4; i++) {
                motors[i].setPower(power[i]);
            }

            telemetry.addLine(VERSION);
            telemetry.addLine(status);
            telemetry.addLine(String.format("Gamepad 1 buttons: X=%b Y=%b A=%b B=%b up=%b",
                    gamepad1.x, gamepad1.y, gamepad1.a, gamepad1.b, gamepad1.dpad_up));
            telemetry.addLine();
            addWheelLine(FL, RobotConstants.FRONT_LEFT_MOTOR, RobotConstants.FRONT_LEFT_PORT, "X");
            addWheelLine(FR, RobotConstants.FRONT_RIGHT_MOTOR, RobotConstants.FRONT_RIGHT_PORT, "Y");
            addWheelLine(BL, RobotConstants.BACK_LEFT_MOTOR, RobotConstants.BACK_LEFT_PORT, "A");
            addWheelLine(BR, RobotConstants.BACK_RIGHT_MOTOR, RobotConstants.BACK_RIGHT_PORT, "B");
            telemetry.addLine();
            telemetry.addLine("Check: right wheel spins? pushes FORWARD? encoder goes UP?");
            telemetry.addLine("D-pad up = all forward, D-pad down = reset encoders");
            telemetry.update();
        }

        for (DcMotorEx motor : motors) {
            motor.setPower(0);
        }
    }

    private void addWheelLine(int wheel, String configName, int port, String button) {
        telemetry.addLine(String.format("[%s] %s (%s, port %d): power %.2f, encoder %d, speed %.0f t/s",
                button, WHEEL_LABELS[wheel], configName, port,
                motors[wheel].getPower(), motors[wheel].getCurrentPosition(), motors[wheel].getVelocity()));
    }

    private static int indexOfHeld(boolean[] held) {
        for (int i = 0; i < held.length; i++) {
            if (held[i]) return i;
        }
        return -1;
    }

    private void resetEncoders() {
        for (DcMotorEx motor : motors) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }
}
