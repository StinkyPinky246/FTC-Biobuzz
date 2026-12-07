package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.LiveTuning;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.DriveTrain;
import org.firstinspires.ftc.teamcode.util.BlackBox;
import org.firstinspires.ftc.teamcode.util.DriveCalibration;
import org.firstinspires.ftc.teamcode.util.LiveView;
import org.firstinspires.ftc.teamcode.util.PodOdometry;

@TeleOp(name = "Mecanum TeleOp", group = "Drive")
public class MecanumTeleOp extends LinearOpMode {
    private static final String VERSION = "Mecanum TeleOp v15 (auto-cal trims, X/Y/A/B test moves, black box, dashboard)";
    private static final String[] WHEEL_LABELS = {"Front-left ", "Front-right", "Back-left  ", "Back-right "};
    private static final double[] NO_TRIM = {1, 1, 1, 1};

    @Override
    public void runOpMode() {
        DriveCalibration cal = DriveCalibration.load();
        DriveTrain drive = new DriveTrain(hardwareMap);
        drive.setCoast(RobotConstants.TELEOP_COAST_ON_RELEASE);
        drive.setTrims(cal.trims);
        boolean trimsOn = true;

        PodOdometry odo = PodOdometry.tryCreate(hardwareMap, cal);
        boolean headingHold = RobotConstants.HEADING_HOLD && odo != null;
        boolean headingLocked = false;
        double targetHeading = 0;

        telemetry.addLine(VERSION);
        telemetry.addLine(cal.summary());
        telemetry.addLine(odo == null ? "WARNING: no Pinpoint found, heading hold and drift readout off" : "Pinpoint found. Keep the robot still until START.");
        telemetry.addLine("Ready. Press START + A on the controller, then press START (play).");
        telemetry.update();

        waitForStart();
        BlackBox box = new BlackBox("teleop");
        LiveView live = new LiveView();

        if (odo != null) {
            telemetry.addLine(VERSION);
            telemetry.addLine("Calibrating gyro - keep the robot still...");
            telemetry.update();
            odo.recalibrateGyro();
            sleep(400);
            odo.sync();
            odo.update();
            odo.resetPose();
        }

        boolean backWas = false;
        boolean stickWas = false;
        boolean rightStickWas = false;
        boolean upWas = false;
        boolean moveWas = false;

        double rampForward = 0;
        double rampStrafe = 0;
        double rampTurn = 0;
        double moveX0 = 0;
        double moveY0 = 0;
        double moveH0 = 0;
        double moveDirF = 0;
        double moveDirL = 0;
        String moveName = "";
        String moveResult = "Hold Y/A/X/B to drive a straight test line";
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            if (gamepad1.back && !backWas) {
                drive.setFeedforward(!drive.isFeedforward());
            }
            backWas = gamepad1.back;

            if (gamepad1.left_stick_button && !stickWas) {
                drive.setCoast(!drive.isCoast());
            }
            stickWas = gamepad1.left_stick_button;

            if (gamepad1.right_stick_button && !rightStickWas && odo != null) {
                headingHold = !headingHold;
                headingLocked = false;
            }
            rightStickWas = gamepad1.right_stick_button;

            if (gamepad1.dpad_up && !upWas) {
                trimsOn = !trimsOn;
            }
            upWas = gamepad1.dpad_up;
            double[] adjust = {LiveTuning.ADJUST_FL, LiveTuning.ADJUST_FR, LiveTuning.ADJUST_BL, LiveTuning.ADJUST_BR};
            double[] activeTrims = new double[4];
            for (int i = 0; i < 4; i++) {
                activeTrims[i] = (trimsOn ? cal.trims[i] : NO_TRIM[i]) * adjust[i];
            }
            drive.setTrims(activeTrims);
            double strafeCorrection = cal.strafeCorrection * LiveTuning.ADJUST_STRAFE;

            double heading = 0;
            double headingRate = 0;
            if (odo != null) {
                odo.update();
                heading = odo.heading();
                headingRate = odo.omega();
            }

            double buttonF = (gamepad1.y ? 1 : 0) - (gamepad1.a ? 1 : 0);
            double buttonS = (gamepad1.b ? 1 : 0) - (gamepad1.x ? 1 : 0);
            boolean moving = buttonF != 0 || buttonS != 0;
            boolean slowMode = gamepad1.right_bumper;
            double scale = slowMode ? LiveTuning.SLOW_MODE_SCALE : RobotConstants.TELEOP_MAX_POWER;

            double forward;
            double strafe;
            double turn;
            if (moving) {
                forward = buttonF * LiveTuning.BUTTON_DRIVE_SPEED;
                strafe = buttonS * LiveTuning.BUTTON_DRIVE_SPEED * strafeCorrection;
                turn = 0;
                scale = 1.0;
            } else {
                forward = deadzone(-gamepad1.left_stick_y);
                strafe = deadzone(gamepad1.left_stick_x) * strafeCorrection;
                turn = deadzone(gamepad1.right_stick_x);
            }

            if (moving && !moveWas && odo != null) {
                moveX0 = odo.x();
                moveY0 = odo.y();
                moveH0 = odo.heading();
                double norm = Math.hypot(buttonF, buttonS);
                moveDirF = buttonF / norm;
                moveDirL = -buttonS / norm;
                moveName = buttonF > 0 ? "FORWARD (Y)" : buttonF < 0 ? "BACK (A)" : buttonS > 0 ? "RIGHT (B)" : "LEFT (X)";
                if (buttonF != 0 && buttonS != 0) {
                    moveName = "DIAGONAL";
                }
            }
            moveWas = moving;

            rampForward = ramp(rampForward, forward * scale, dt);
            rampStrafe = ramp(rampStrafe, strafe * scale, dt);
            rampTurn = ramp(rampTurn, turn * scale, dt);

            double correction = 0;
            if (!headingHold || moving || turn != 0 || Math.abs(rampTurn) > 0.02) {
                headingLocked = false;
            } else if (!headingLocked && Math.abs(headingRate) < LiveTuning.HEADING_LOCK_RATE) {
                headingLocked = true;
                targetHeading = heading;
            }
            boolean translating = Math.abs(rampForward) + Math.abs(rampStrafe) > 0.02;
            if (headingLocked && translating) {
                double error = targetHeading - heading;
                correction = -LiveTuning.HEADING_KP * error + LiveTuning.HEADING_KD * headingRate;
                correction = Math.max(-LiveTuning.HEADING_MAX_CORRECTION,
                        Math.min(LiveTuning.HEADING_MAX_CORRECTION, correction));
            } else if (headingLocked) {
                targetHeading = heading;
            }
            drive.drive(rampForward, rampStrafe, rampTurn + correction);
            String state = moving ? "test " + moveName : slowMode ? "slow" : "drive";
            if (headingLocked) {
                state += " hold";
            }
            if (!trimsOn) {
                state += " notrim";
            }
            box.record(state, gamepad1, drive, odo);
            live.put("heading target deg", Math.toDegrees(targetHeading));
            live.put("heading correction", correction);
            live.put("test result", moveResult);
            live.send(state, drive, odo);

            if (odo != null && !moveName.isEmpty()) {
                double dx = odo.x() - moveX0;
                double dy = odo.y() - moveY0;
                double rf = dx * Math.cos(moveH0) + dy * Math.sin(moveH0);
                double rl = -dx * Math.sin(moveH0) + dy * Math.cos(moveH0);
                double along = rf * moveDirF + rl * moveDirL;
                double side = -rf * moveDirL + rl * moveDirF;
                double turned = Math.toDegrees(odo.heading() - moveH0);
                moveResult = String.format("%s: went %.0f mm, drifted %s %.0f mm (%.0f per m), turned %+.1f deg %s",
                        moveName, along, side > 0 ? "LEFT" : "RIGHT", Math.abs(side),
                        1000 * Math.abs(side) / Math.max(100, Math.abs(along)), turned,
                        turned > 0.5 ? "(nose went LEFT)" : turned < -0.5 ? "(nose went RIGHT)" : "(straight)");
                live.put("test went mm", along);
                live.put("test drift left mm", side);
                live.put("test turned deg", turned);
            }

            telemetry.addLine(VERSION);
            telemetry.addLine(moving ? "TEST MOVE (heading hold paused so you see the real drift)" : slowMode ? "Driving (SLOW)" : "Driving");
            telemetry.addLine(moveResult);
            telemetry.addLine("Y = forward, A = back, X = left, B = right (hold). D-pad UP = trims on/off to compare");
            telemetry.addData("Calibration", "%s | trims %s", cal.summary(), trimsOn ? "ON" : "OFF");
            telemetry.addData("Stop mode", drive.isCoast() ? "COAST (left stick click for BRAKE)" : "BRAKE (left stick click for COAST)");
            telemetry.addData("Heading hold", odo == null ? "NO PINPOINT"
                    : (headingHold ? (headingLocked ? "ON, locked" : "ON, free") : "OFF") + " (right stick click)");
            telemetry.addData("Heading", "%.1f deg  target %.1f  correction %.3f",
                    Math.toDegrees(heading), Math.toDegrees(targetHeading), correction);
            if (odo != null) {
                telemetry.addData("Speed", "forward %.0f mm/s  left %.0f mm/s  turn %.1f deg/s",
                        odo.velForward(), odo.velLeft(), Math.toDegrees(odo.omega()));
            }
            telemetry.addData("Feedforward", drive.isFeedforward() ? "ON (BACK = old balance mode)" : "OFF (BACK to turn on)");
            double[] powers = drive.lastPowers();
            for (int i = 0; i < 4; i++) {
                telemetry.addLine(String.format("%s power %5.2f", WHEEL_LABELS[i], powers[i]));
            }
            telemetry.addData("Black box", box.ok() ? box.name() : "WRITE FAILED");
            telemetry.update();
        }

        drive.stop();
        box.flush();
    }

    private static double ramp(double current, double target, double dt) {
        boolean slowingDown = Math.abs(target) < Math.abs(current) || target * current < 0;
        double rate = slowingDown ? LiveTuning.DRIVE_DECEL_PER_S : LiveTuning.DRIVE_ACCEL_PER_S;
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
