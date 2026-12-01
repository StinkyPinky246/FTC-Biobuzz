package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.DriveTrain;

/**
 * MECANUM TELEOP (robot-centric)
 *
 * Controls (gamepad 1):
 *   LEFT STICK   up/down    = drive forward / backward
 *   LEFT STICK   left/right = strafe (slide sideways) left / right
 *   RIGHT STICK  left/right = turn left / right
 *   RIGHT BUMPER (hold)     = slow mode, for lining up precisely
 *   BACK (press)            = velocity control on/off (see RobotConstants.DRIVE_VELOCITY_CONTROL)
 *
 * "Robot-centric" means "forward" is wherever the robot's FRONT is pointing.
 * If the robot is turned around and you push forward, it drives toward you.
 * (Field-centric, where forward is always "away from the driver", needs the robot's
 *  heading, so we'll add it after odometry is working.)
 */
@TeleOp(name = "Mecanum TeleOp", group = "Drive")
public class MecanumTeleOp extends LinearOpMode {

    private static final String VERSION = "Mecanum TeleOp v2 (velocity control, BACK toggles)";

    @Override
    public void runOpMode() {
        // ---------- INIT ----------
        DriveTrain drive = new DriveTrain(hardwareMap);

        telemetry.addLine(VERSION);
        telemetry.addLine("Ready. Press START + A on the controller, then press START (play).");
        telemetry.update();

        waitForStart();

        // Remembers whether BACK was held last loop, so one press = one toggle
        // (otherwise holding it would flip the mode on/off 50 times a second).
        boolean backWasPressed = false;

        // ---------- RUN ----------
        while (opModeIsActive()) {
            // BACK button: switch velocity control on/off, to compare how the robot strafes.
            if (gamepad1.back && !backWasPressed) {
                drive.setVelocityControl(!drive.isVelocityControl());
            }
            backWasPressed = gamepad1.back;

            // Read the sticks. On a gamepad, pushing the stick UP gives a NEGATIVE number
            // (a quirk from old joystick standards), so we flip it with a minus sign.
            double forward = deadzone(-gamepad1.left_stick_y);
            double strafe = deadzone(gamepad1.left_stick_x) * RobotConstants.STRAFE_CORRECTION;
            double turn = deadzone(gamepad1.right_stick_x);

            // Pick the speed limit: slow mode while the right bumper is held.
            boolean slowMode = gamepad1.right_bumper;
            double scale = slowMode ? RobotConstants.SLOW_MODE_SCALE : RobotConstants.TELEOP_MAX_POWER;

            drive.drive(forward * scale, strafe * scale, turn * scale);

            // ---------- TELEMETRY ----------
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

    /** One line per motor: its power, encoder count, and speed (encoder ticks per second). */
    private void addMotorLine(String label, DcMotorEx motor) {
        telemetry.addData(label, "power %5.2f   encoder %7d   speed %5.0f t/s",
                motor.getPower(), motor.getCurrentPosition(), motor.getVelocity());
    }

    /** Treat tiny stick values (drift) as exactly 0. */
    private static double deadzone(double value) {
        return Math.abs(value) < RobotConstants.STICK_DEADZONE ? 0.0 : value;
    }
}
