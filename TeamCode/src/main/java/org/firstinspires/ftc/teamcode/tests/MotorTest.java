package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

/**
 * MOTOR TEST
 *
 * Goal: check that every wheel is plugged in, named right, and spins the right way.
 *
 * HOW TO USE (put the robot up on a box so the wheels are off the ground!):
 *   The X/Y/A/B buttons are a diamond. Tilt your head and they match the robot's
 *   wheels seen from above:
 *
 *        X = front-left wheel      Y = front-right wheel
 *        A = back-left wheel       B = back-right wheel
 *
 *   (PlayStation-style controller: square = X, triangle = Y, cross = A, circle = B.)
 *
 *   Hold ONE of them -> that one wheel spins slowly. Let go -> it stops.
 *   Hold D-PAD UP    -> all four wheels spin together (final check: robot should drive forward).
 *   Press D-PAD DOWN -> reset all encoder counts to 0.
 *
 * WHAT "CORRECT" LOOKS LIKE for each wheel:
 *   1. The wheel you expected is the one that spins (if not: the name or cable is swapped).
 *   2. The wheel spins the way that would push the robot FORWARD
 *      (if not: flip that wheel's DIRECTION in RobotConstants).
 *   3. Its encoder count goes UP while it spins
 *      (if it goes down, the direction is flipped; if it stays at 0, the encoder cable is
 *       loose or in the wrong port).
 *
 * Mecanum note: the rollers make each single wheel push the robot a bit sideways too.
 * That's normal. Just look at which way the WHEEL itself turns.
 */
@TeleOp(name = "Motor Test", group = "Tests")
public class MotorTest extends LinearOpMode {

    // Array index for each wheel, so we can loop over all four instead of copy-pasting code.
    private static final int FL = 0;
    private static final int FR = 1;
    private static final int BL = 2;
    private static final int BR = 3;

    // Human-friendly labels for telemetry, in the same order as the indexes above.
    private static final String[] WHEEL_LABELS = {"Front-left", "Front-right", "Back-left", "Back-right"};

    // Shown on screen so we can tell which version of the code is actually on the robot.
    // Change it every time you change this file.
    private static final String VERSION = "Motor Test v5 (shows wheel speed)";

    private final DcMotorEx[] motors = new DcMotorEx[4];

    @Override
    public void runOpMode() {
        // ---------- INIT: runs once when you press INIT ----------
        // Look up each motor by the name stored in RobotConstants.
        motors[FL] = hardwareMap.get(DcMotorEx.class, RobotConstants.FRONT_LEFT_MOTOR);
        motors[FR] = hardwareMap.get(DcMotorEx.class, RobotConstants.FRONT_RIGHT_MOTOR);
        motors[BL] = hardwareMap.get(DcMotorEx.class, RobotConstants.BACK_LEFT_MOTOR);
        motors[BR] = hardwareMap.get(DcMotorEx.class, RobotConstants.BACK_RIGHT_MOTOR);

        // Set each motor's direction (which way "positive power" spins it).
        motors[FL].setDirection(RobotConstants.FRONT_LEFT_DIRECTION);
        motors[FR].setDirection(RobotConstants.FRONT_RIGHT_DIRECTION);
        motors[BL].setDirection(RobotConstants.BACK_LEFT_DIRECTION);
        motors[BR].setDirection(RobotConstants.BACK_RIGHT_DIRECTION);

        for (DcMotorEx motor : motors) {
            // BRAKE = when power is 0, the motor actively holds still instead of coasting.
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        resetEncoders();

        telemetry.addLine(VERSION);
        telemetry.addLine("Motor Test ready. Put the robot on a box (wheels off the ground).");
        telemetry.addLine("Gamepad: press START + A on the controller so it becomes gamepad 1.");
        telemetry.addLine("Press START, then hold X, Y, A or B.");
        telemetry.update();

        waitForStart();

        // ---------- RUN: loops until you press STOP ----------
        while (opModeIsActive()) {
            if (gamepad1.dpad_down) {
                resetEncoders();
            }

            // Read which wheel buttons are held right now (same order as FL, FR, BL, BR).
            boolean[] held = {
                    gamepad1.x,   // FL
                    gamepad1.y,   // FR
                    gamepad1.a,   // BL
                    gamepad1.b    // BR
            };
            int heldCount = 0;
            for (boolean h : held) {
                if (h) heldCount++;
            }

            // Decide what each motor's power should be this loop.
            double[] power = new double[4]; // Java starts every entry at 0.0 = stopped
            String status;
            if (gamepad1.dpad_up) {
                // All four together: the robot should drive straight forward.
                for (int i = 0; i < 4; i++) power[i] = RobotConstants.MOTOR_TEST_POWER;
                status = "ALL wheels forward";
            } else if (heldCount > 1) {
                // Pressing two at once makes it hard to tell what's what, so do nothing.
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

            // ---------- TELEMETRY: what the drivers see on the Driver Hub ----------
            telemetry.addLine(VERSION);
            telemetry.addLine(status);
            // Raw button readings. If these stay "false" while you press buttons, the robot is
            // NOT getting your controller: on the Driver Hub press START + A (Xbox/Logitech)
            // or OPTIONS + CROSS (PlayStation) to make it "gamepad 1".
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

        // Pressing STOP ends the loop; make sure every motor is off.
        for (DcMotorEx motor : motors) {
            motor.setPower(0);
        }
    }

    /**
     * One telemetry line per wheel, e.g.
     * "[X] Front-left (backLeft, port 2): power 0.30, encoder 512, speed 480 t/s".
     * "speed" = encoder ticks per second. With the robot on a box, every wheel at the same
     * power should show about the same speed. A wheel that is clearly slower is rubbing,
     * has a tight belt/bearing, or has a tired motor.
     */
    private void addWheelLine(int wheel, String configName, int port, String button) {
        telemetry.addLine(String.format("[%s] %s (%s, port %d): power %.2f, encoder %d, speed %.0f t/s",
                button, WHEEL_LABELS[wheel], configName, port,
                motors[wheel].getPower(), motors[wheel].getCurrentPosition(), motors[wheel].getVelocity()));
    }

    /** Returns the index of the first "true" entry, or -1 if none are true. */
    private static int indexOfHeld(boolean[] held) {
        for (int i = 0; i < held.length; i++) {
            if (held[i]) return i;
        }
        return -1;
    }

    /** Sets every encoder count back to 0, then lets the motors run on plain power again. */
    private void resetEncoders() {
        for (DcMotorEx motor : motors) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            // RUN_WITHOUT_ENCODER = "just use the power I give you". The encoder still COUNTS;
            // the motor just doesn't use it to control its speed.
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }
}
