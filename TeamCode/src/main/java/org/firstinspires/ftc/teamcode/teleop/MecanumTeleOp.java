package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.DriveTrain;

@TeleOp(name = "Mecanum TeleOp", group = "Drive")
public class MecanumTeleOp extends LinearOpMode {
    private static final String VERSION = "Mecanum TeleOp v2 (velocity control, BACK toggles)";

    @Override
    public void runOpMode() {
        DriveTrain drive = new DriveTrain(hardwareMap);

        telemetry.addLine(VERSION);
        telemetry.addLine("Ready. Press START + A on the controller, then press START (play).");
        telemetry.update();

        waitForStart();

        boolean backWasPressed = false;

        while (opModeIsActive()) {
            if (gamepad1.back && !backWasPressed) {
                drive.setVelocityControl(!drive.isVelocityControl());
            }
            backWasPressed = gamepad1.back;

            double forward = deadzone(-gamepad1.left_stick_y);
            double strafe = deadzone(gamepad1.left_stick_x) * RobotConstants.STRAFE_CORRECTION;
            double turn = deadzone(gamepad1.right_stick_x);

            boolean slowMode = gamepad1.right_bumper;
            double scale = slowMode ? RobotConstants.SLOW_MODE_SCALE : RobotConstants.TELEOP_MAX_POWER;

            drive.drive(forward * scale, strafe * scale, turn * scale);

            telemetry.addLine(VERSION);
            telemetry.addData("Mode", slowMode ? "SLOW (right bumper held)" : "normal");
            telemetry.addData("Velocity control", drive.isVelocityControl()
                    ? "ON (wheels hold matching speeds)  - BACK to turn off"
                    : "OFF (plain power)  - BACK to turn on");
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
