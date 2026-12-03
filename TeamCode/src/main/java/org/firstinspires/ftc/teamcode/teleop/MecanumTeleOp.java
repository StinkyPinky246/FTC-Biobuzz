package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.DriveTrain;

@TeleOp(name = "Mecanum TeleOp", group = "Drive")
public class MecanumTeleOp extends LinearOpMode {
    private static final String VERSION = "Mecanum TeleOp v12 (8 min fit, gyro recal at START)";

    private static final String[] WHEEL_LABELS = {"Front-left ", "Front-right", "Back-left  ", "Back-right "};
    private static final String[] WHEEL_BUTTONS = {"X", "Y", "A", "B"};
    private static final String[] WHEEL_CONFIG_NAMES = {
            RobotConstants.FRONT_LEFT_MOTOR, RobotConstants.FRONT_RIGHT_MOTOR,
            RobotConstants.BACK_LEFT_MOTOR, RobotConstants.BACK_RIGHT_MOTOR};
    private static final int[] WHEEL_PORTS = {
            RobotConstants.FRONT_LEFT_PORT, RobotConstants.FRONT_RIGHT_PORT,
            RobotConstants.BACK_LEFT_PORT, RobotConstants.BACK_RIGHT_PORT};

    @Override
    public void runOpMode() {
        DriveTrain drive = new DriveTrain(hardwareMap);
        DcMotorEx[] motors = drive.allMotors();
        drive.setCoast(RobotConstants.TELEOP_COAST_ON_RELEASE);

        GoBildaPinpointDriver pinpoint = null;
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT_NAME);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.resetPosAndIMU();
        } catch (IllegalArgumentException e) {
            pinpoint = null;
        }
        boolean headingHold = RobotConstants.HEADING_HOLD && pinpoint != null;
        boolean headingLocked = false;
        double targetHeading = 0;

        telemetry.addLine(VERSION);
        telemetry.addLine(pinpoint == null ? "WARNING: no Pinpoint found, heading hold off" : "Pinpoint found. Keep the robot still until START.");
        telemetry.addLine("Ready. Press START + A on the controller, then press START (play).");
        telemetry.update();

        waitForStart();

        if (pinpoint != null) {
            telemetry.addLine(VERSION);
            telemetry.addLine("Calibrating gyro - keep the robot still...");
            telemetry.update();
            pinpoint.recalibrateIMU();
            sleep(400);
            pinpoint.update();
        }

        boolean backWasPressed = false;
        boolean leftWasPressed = false;
        boolean rightWasPressed = false;
        boolean stickWasPressed = false;
        boolean rightStickWasPressed = false;

        double rampForward = 0;
        double rampStrafe = 0;
        double rampTurn = 0;
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            if (gamepad1.back && !backWasPressed) {
                drive.setFeedforward(!drive.isFeedforward());
            }
            backWasPressed = gamepad1.back;

            if (gamepad1.left_stick_button && !stickWasPressed) {
                drive.setCoast(!drive.isCoast());
            }
            stickWasPressed = gamepad1.left_stick_button;

            if (gamepad1.right_stick_button && !rightStickWasPressed && pinpoint != null) {
                headingHold = !headingHold;
                headingLocked = false;
            }
            rightStickWasPressed = gamepad1.right_stick_button;

            double heading = 0;
            double headingRate = 0;
            if (pinpoint != null) {
                pinpoint.update();
                heading = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
                headingRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            }
            double correction = 0;

            boolean tuneTurn = gamepad1.left_bumper;

            if (gamepad1.dpad_left && !leftWasPressed) {
                if (tuneTurn) {
                    drive.setTurnBalance(drive.getTurnBalance() - RobotConstants.WHEEL_SCALE_STEP);
                } else {
                    drive.setBalance(drive.getBalance() - RobotConstants.WHEEL_SCALE_STEP);
                }
            }
            leftWasPressed = gamepad1.dpad_left;

            if (gamepad1.dpad_right && !rightWasPressed) {
                if (tuneTurn) {
                    drive.setTurnBalance(drive.getTurnBalance() + RobotConstants.WHEEL_SCALE_STEP);
                } else {
                    drive.setBalance(drive.getBalance() + RobotConstants.WHEEL_SCALE_STEP);
                }
            }
            rightWasPressed = gamepad1.dpad_right;

            boolean[] held = {gamepad1.x, gamepad1.y, gamepad1.a, gamepad1.b};
            int heldCount = 0;
            int heldWheel = -1;
            for (int i = 0; i < 4; i++) {
                if (held[i]) {
                    heldCount++;
                    heldWheel = i;
                }
            }

            String status;
            boolean slowMode = gamepad1.right_bumper;
            double forward = 0;
            double strafe = 0;
            double turn = 0;

            if (heldCount == 1) {
                double[] p = new double[4];
                p[heldWheel] = RobotConstants.MOTOR_TEST_POWER;
                drive.setPowers(p[0], p[1], p[2], p[3]);
                status = String.format("WHEEL TEST [%s]: %s (config \"%s\", port %d) should spin FORWARD",
                        WHEEL_BUTTONS[heldWheel], WHEEL_LABELS[heldWheel].trim(),
                        WHEEL_CONFIG_NAMES[heldWheel], WHEEL_PORTS[heldWheel]);
            } else if (heldCount > 1) {
                drive.stop();
                status = "WHEEL TEST: press only ONE of X, Y, A, B";
            } else if (gamepad1.dpad_up) {
                double p = RobotConstants.MOTOR_TEST_POWER;
                drive.setPowers(p, p, p, p);
                status = "WHEEL TEST: all four at the same power - compare speeds below";
            } else {
                forward = deadzone(-gamepad1.left_stick_y);
                strafe = deadzone(gamepad1.left_stick_x) * RobotConstants.STRAFE_CORRECTION;
                turn = deadzone(gamepad1.right_stick_x);
                double scale = slowMode ? RobotConstants.SLOW_MODE_SCALE : RobotConstants.TELEOP_MAX_POWER;
                rampForward = ramp(rampForward, forward * scale, dt);
                rampStrafe = ramp(rampStrafe, strafe * scale, dt);
                rampTurn = ramp(rampTurn, turn * scale, dt);

                if (!headingHold || turn != 0 || Math.abs(rampTurn) > 0.02) {
                    headingLocked = false;
                } else if (!headingLocked && Math.abs(headingRate) < RobotConstants.HEADING_LOCK_RATE) {
                    headingLocked = true;
                    targetHeading = heading;
                }
                boolean translating = Math.abs(rampForward) + Math.abs(rampStrafe) > 0.02;
                if (headingLocked && translating) {
                    double error = targetHeading - heading;
                    correction = -RobotConstants.HEADING_KP * error + RobotConstants.HEADING_KD * headingRate;
                    correction = Math.max(-RobotConstants.HEADING_MAX_CORRECTION,
                            Math.min(RobotConstants.HEADING_MAX_CORRECTION, correction));
                } else if (headingLocked) {
                    targetHeading = heading;
                }
                drive.drive(rampForward, rampStrafe, rampTurn + correction);
                status = slowMode ? "Driving (SLOW)" : "Driving";
            }

            if (heldCount > 0 || gamepad1.dpad_up) {
                rampForward = 0;
                rampStrafe = 0;
                rampTurn = 0;
            }

            telemetry.addLine(VERSION);
            telemetry.addLine(String.format(
                    "Gamepad 1: LS x=%.2f y=%.2f RS x=%.2f | X=%b Y=%b A=%b B=%b | up=%b L=%b R=%b LB=%b RB=%b LS=%b BACK=%b",
                    gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x,
                    gamepad1.x, gamepad1.y, gamepad1.a, gamepad1.b,
                    gamepad1.dpad_up, gamepad1.dpad_left, gamepad1.dpad_right,
                    gamepad1.left_bumper, gamepad1.right_bumper, gamepad1.left_stick_button, gamepad1.back));
            telemetry.addLine(status);
            telemetry.addLine(balanceText("Drive", "BACK_WHEEL_SCALE", "FRONT_WHEEL_SCALE",
                    drive.getFrontScale(), drive.getBackScale()));
            telemetry.addLine(balanceText("Turn", "TURN_BACK_WHEEL_SCALE", "TURN_FRONT_WHEEL_SCALE",
                    drive.getTurnFrontScale(), drive.getTurnBackScale()));
            telemetry.addLine("D-pad LEFT = slow the BACK pair more, D-pad RIGHT = slow the FRONT pair more");
            telemetry.addLine("Hold LB + D-pad = tune TURN balance only (spin in place, watch which end drifts)");
            telemetry.addData("Stop mode", drive.isCoast() ? "COAST (left stick click for BRAKE)" : "BRAKE (left stick click for COAST)");
            telemetry.addData("Heading hold", pinpoint == null ? "NO PINPOINT"
                    : (headingHold ? (headingLocked ? "ON, locked" : "ON, free (turning)") : "OFF") + " (right stick click)");
            telemetry.addData("Heading", "%.1f deg  target %.1f  correction %.3f",
                    Math.toDegrees(heading), Math.toDegrees(targetHeading), correction);
            telemetry.addData("Per-wheel feedforward", drive.isFeedforward() ? "ON (BACK = old balance mode)" : "OFF (BACK to turn on)");
            telemetry.addData("Sticks", "forward %.2f  strafe %.2f  turn %.2f", forward, strafe, turn);
            for (int i = 0; i < 4; i++) {
                telemetry.addLine(String.format("[%s] %s (%s, port %d): power %5.2f",
                        WHEEL_BUTTONS[i], WHEEL_LABELS[i], WHEEL_CONFIG_NAMES[i], WHEEL_PORTS[i],
                        motors[i].getPower()));
            }
            telemetry.update();
        }

        drive.stop();
    }

    private static String balanceText(String label, String backName, String frontName, double front, double back) {
        if (front >= 1.0 && back >= 1.0) {
            return String.format("%s balance: even (front 1.00, back 1.00)", label);
        }
        if (back < 1.0) {
            return String.format("%s balance: BACK pair %.2f (front %.2f) -> %s = %.2f", label, back, front, backName, back);
        }
        return String.format("%s balance: FRONT pair %.2f (back %.2f) -> %s = %.2f", label, front, back, frontName, front);
    }

    private static double ramp(double current, double target, double dt) {
        boolean slowingDown = Math.abs(target) < Math.abs(current) || target * current < 0;
        double rate = slowingDown ? RobotConstants.DRIVE_DECEL_PER_S : RobotConstants.DRIVE_ACCEL_PER_S;
        double maxStep = rate * dt;
        double change = target - current;
        if (Math.abs(change) <= maxStep) {
            return target;
        }
        return current + Math.signum(change) * maxStep;
    }

    private static double deadzone(double value) {
        return Math.abs(value) < RobotConstants.STICK_DEADZONE ? 0.0 : value;
    }
}
