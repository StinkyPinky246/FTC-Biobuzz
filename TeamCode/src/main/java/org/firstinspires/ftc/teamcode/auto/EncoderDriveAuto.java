package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.DriveTrain;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * ENCODER DRIVE AUTO ("drive a set distance")
 *
 * What it does:
 *   1. Drive FORWARD ENCODER_DRIVE_DISTANCE_MM (from RobotConstants) using wheel encoders.
 *   2. Pause for a moment.
 *   3. Drive BACK to where it started.
 *   4. Save the results as one row in a CSV file, so we can compare many runs.
 *
 * The idea (like counting steps): we know how many encoder ticks = 1 mm, so
 *   target ticks = distance in mm x ticks per mm.
 * Each motor is told "go to this tick count and stop" (RUN_TO_POSITION mode). The motor
 * controller inside the Control Hub does the speeding up and slowing down for us.
 *
 * HOW TO TEST REPEATABILITY:
 *   - Put a piece of tape on the floor at the robot's front-left corner before each run.
 *   - Run it. When it comes back, measure how far the corner is from the tape.
 *   - Do it 5-10 times. The encoders will say "I came back perfectly" almost every time,
 *     but the tape measure will tell the truth: wheels slip, especially mecanum wheels.
 *     That gap between "what the encoders think" and "where the robot really is" is
 *     exactly why we add dead-wheel odometry and the camera later.
 */
@Autonomous(name = "Encoder Drive (out and back)", group = "Tests")
public class EncoderDriveAuto extends LinearOpMode {

    private static final String VERSION = "Encoder Drive v1";

    private static final String LOG_HEADER =
            "time,run,distance_mm,target_ticks,power,battery_V,"
                    + "out_fl,out_fr,out_bl,out_br,out_avg_error_mm,out_seconds,out_timed_out,"
                    + "back_fl,back_fr,back_bl,back_br,back_avg_error_mm,back_seconds,back_timed_out,"
                    + "tape_measured_error_mm";

    private DriveTrain drive;

    /** What happened during one move (out or back). */
    private static class MoveResult {
        int[] finalTicks = new int[4]; // FL, FR, BL, BR
        double avgErrorMm;             // average of |target - actual| over the 4 wheels, in mm
        double seconds;
        boolean timedOut;
    }

    @Override
    public void runOpMode() {
        // ---------- INIT ----------
        drive = new DriveTrain(hardwareMap);
        RunLog log = new RunLog(RobotConstants.ENCODER_DRIVE_LOG_FILE, LOG_HEADER);

        int targetTicks = (int) Math.round(RobotConstants.ENCODER_DRIVE_DISTANCE_MM * RobotConstants.DRIVE_TICKS_PER_MM);

        telemetry.addLine(VERSION);
        telemetry.addData("Distance", "%.0f mm  =  %d ticks  (%.3f ticks per mm)",
                RobotConstants.ENCODER_DRIVE_DISTANCE_MM, targetTicks, RobotConstants.DRIVE_TICKS_PER_MM);
        telemetry.addData("Runs saved so far", log.runCount());
        telemetry.addLine("Put tape at the robot's front-left corner, clear the path, then press START.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        int runNumber = log.runCount() + 1;
        double batteryVolts = hardwareMap.voltageSensor.iterator().next().getVoltage();

        // ---------- 1. DRIVE OUT ----------
        drive.resetEncoders(); // start counting from 0
        MoveResult out = moveAllWheelsTo(targetTicks, "Driving OUT");

        // ---------- 2. PAUSE ----------
        ElapsedTime pause = new ElapsedTime();
        while (opModeIsActive() && pause.seconds() < RobotConstants.ENCODER_DRIVE_PAUSE_S) {
            telemetry.addLine(VERSION);
            telemetry.addLine("Pausing...");
            telemetry.update();
        }

        // ---------- 3. DRIVE BACK (to tick 0 = where we started) ----------
        MoveResult back = moveAllWheelsTo(0, "Driving BACK");

        // ---------- 4. SAVE THE RESULTS ----------
        String time = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
        String row = String.format(Locale.US,
                "%s,%d,%.0f,%d,%.2f,%.2f,%d,%d,%d,%d,%.1f,%.2f,%b,%d,%d,%d,%d,%.1f,%.2f,%b,",
                time, runNumber, RobotConstants.ENCODER_DRIVE_DISTANCE_MM, targetTicks,
                RobotConstants.ENCODER_DRIVE_POWER, batteryVolts,
                out.finalTicks[0], out.finalTicks[1], out.finalTicks[2], out.finalTicks[3],
                out.avgErrorMm, out.seconds, out.timedOut,
                back.finalTicks[0], back.finalTicks[1], back.finalTicks[2], back.finalTicks[3],
                back.avgErrorMm, back.seconds, back.timedOut);
        // The last column (tape_measured_error_mm) is left empty: fill it in by hand
        // in the spreadsheet after measuring from the tape mark.
        boolean saved = log.appendLine(row);

        // ---------- SHOW THE SUMMARY until STOP is pressed ----------
        while (opModeIsActive()) {
            telemetry.addLine(VERSION + "  -  DONE");
            telemetry.addData("Run #", runNumber);
            telemetry.addData("Battery", "%.2f V", batteryVolts);
            telemetry.addData("OUT", "avg wheel error %.1f mm, %.2f s%s",
                    out.avgErrorMm, out.seconds, out.timedOut ? "  (TIMED OUT!)" : "");
            telemetry.addData("BACK", "avg wheel error %.1f mm, %.2f s%s",
                    back.avgErrorMm, back.seconds, back.timedOut ? "  (TIMED OUT!)" : "");
            telemetry.addData("Saved", saved ? log.path() : "FAILED to save log");
            telemetry.addLine("Now measure the robot's corner vs. the tape and write it down!");
            telemetry.update();
        }
    }

    /**
     * Tell all four wheels to go to the same tick count, and wait until they get there
     * (or until the safety timeout runs out, or STOP is pressed).
     */
    private MoveResult moveAllWheelsTo(int target, String label) {
        DcMotorEx[] motors = drive.allMotors();
        String[] names = {"Front-left ", "Front-right", "Back-left  ", "Back-right "};

        // The target MUST be set before switching to RUN_TO_POSITION, or the SDK throws an error.
        for (DcMotorEx motor : motors) {
            motor.setTargetPosition(target);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }
        // In RUN_TO_POSITION, power is the SPEED LIMIT. The direction comes from the target.
        for (DcMotorEx motor : motors) {
            motor.setPower(RobotConstants.ENCODER_DRIVE_POWER);
        }

        ElapsedTime timer = new ElapsedTime();
        MoveResult result = new MoveResult();

        // Keep going while ANY wheel is still moving toward its target.
        while (opModeIsActive() && anyBusy(motors)) {
            if (timer.seconds() > RobotConstants.ENCODER_DRIVE_TIMEOUT_S) {
                result.timedOut = true;
                break;
            }
            telemetry.addLine(VERSION);
            telemetry.addLine(label);
            telemetry.addData("Time", "%.1f s", timer.seconds());
            for (int i = 0; i < 4; i++) {
                telemetry.addData(names[i], "target %6d   current %6d", target, motors[i].getCurrentPosition());
            }
            telemetry.update();
        }

        drive.stop();
        result.seconds = timer.seconds();

        double totalErrorTicks = 0;
        for (int i = 0; i < 4; i++) {
            result.finalTicks[i] = motors[i].getCurrentPosition();
            totalErrorTicks += Math.abs(target - result.finalTicks[i]);
        }
        result.avgErrorMm = (totalErrorTicks / 4.0) / RobotConstants.DRIVE_TICKS_PER_MM;
        return result;
    }

    private static boolean anyBusy(DcMotorEx[] motors) {
        for (DcMotorEx motor : motors) {
            if (motor.isBusy()) return true;
        }
        return false;
    }
}
