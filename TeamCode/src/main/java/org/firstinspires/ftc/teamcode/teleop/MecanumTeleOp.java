package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.DriveTrain;

@TeleOp(name = "Mecanum TeleOp", group = "Drive")
public class MecanumTeleOp extends LinearOpMode {
    private static final String VERSION = "Mecanum TeleOp v4 (wheel balance + gamepad debug)";

    @Override
    public void runOpMode() {
        DriveTrain drive = new DriveTrain(hardwareMap);

        telemetry.addLine(VERSION);
        telemetry.addLine("Ready. Press START + A on the controller, then press START (play).");
        telemetry.update();

        waitForStart();

        boolean backWasPressed = false;
        boolean leftWasPressed = false;
        boolean rightWasPressed = false;

        while (opModeIsActive()) {
            if (gamepad1.back && !backWasPressed) {
                drive.setVelocityControl(!drive.isVelocityControl());
            }
            backWasPressed = gamepad1.back;

            if (gamepad1.dpad_left && !leftWasPressed) {
                drive.setBackScale(drive.getBackScale() - RobotConstants.WHEEL_SCALE_STEP);
            }
            leftWasPressed = gamepad1.dpad_left;

            if (gamepad1.dpad_right && !rightWasPressed) {
                drive.setBackScale(drive.getBackScale() + RobotConstants.WHEEL_SCALE_STEP);
            }
            rightWasPressed = gamepad1.dpad_right;

            double forward = deadzone(-gamepad1.left_stick_y);
            double strafe = deadzone(gamepad1.left_stick_x) * RobotConstants.STRAFE_CORRECTION;
            double turn = deadzone(gamepad1.right_stick_x);

            boolean slowMode = gamepad1.right_bumper;
            double scale = slowMode ? RobotConstants.SLOW_MODE_SCALE : RobotConstants.TELEOP_MAX_POWER;

            drive.drive(forward * scale, strafe * scale, turn * scale);

            telemetry.addLine(VERSION);
            telemetry.addLine(String.format("Gamepad 1: LS x=%.2f y=%.2f  RS x=%.2f  RB=%b BACK=%b  dpad L=%b R=%b",
                    gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x,
                    gamepad1.right_bumper, gamepad1.back, gamepad1.dpad_left, gamepad1.dpad_right));
            telemetry.addData("Mode", slowMode ? "SLOW (right bumper held)" : "normal");
            telemetry.addData("Velocity control", drive.isVelocityControl()
                    ? "ON (wheels hold matching speeds)  - BACK to turn off"
                    : "OFF (plain power)  - BACK to turn on");
            telemetry.addData("Back wheel scale", "%.2f  (D-pad left = lower, right = higher)", drive.getBackScale());
            telemetry.addData("Front wheel scale", "%.2f", drive.getFrontScale());
            telemetry.addLine("When strafing goes straight, put the back scale into RobotConstants.BACK_WHEEL_SCALE");
            telemetry.addData("Sticks", "forward %.2f  strafe %.2f  turn %.2f", forward, strafe, turn);
            addMotorLine("Front-left ", drive.frontLeft);
            addMotorLine("Front-right", drive.frontRight);
            addMotorLine("Back-left  ", drive.backLeft);
            addMotorLine("Back-right ", drive.backRight);
            telemetry.update();
        }

        drive.stop();
    }

    private void addMotorLine(String label, DcMotorEx motor) {
        telemetry.addData(label, "power %5.2f   encoder %7d   speed %5.0f t/s",
                motor.getPower(), motor.getCurrentPosition(), motor.getVelocity());
    }

    private static double deadzone(double value) {
        return Math.abs(value) < RobotConstants.STICK_DEADZONE ? 0.0 : value;
    }
}
