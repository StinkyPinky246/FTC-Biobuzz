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

@Autonomous(name = "Encoder Drive (out and back)", group = "Tests")
public class EncoderDriveAuto extends LinearOpMode {
    private static final String VERSION = "Encoder Drive v1";

    private static final String LOG_HEADER =
            "time,run,distance_mm,target_ticks,power,battery_V,"
                    + "out_fl,out_fr,out_bl,out_br,out_avg_error_mm,out_seconds,out_timed_out,"
                    + "back_fl,back_fr,back_bl,back_br,back_avg_error_mm,back_seconds,back_timed_out,"
                    + "tape_measured_error_mm";

    private DriveTrain drive;

    private static class MoveResult {
        int[] finalTicks = new int[4];
        double avgErrorMm;
        double seconds;
        boolean timedOut;
    }

    @Override
    public void runOpMode() {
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

        drive.resetEncoders();
        MoveResult out = moveAllWheelsTo(targetTicks, "Driving OUT");

        ElapsedTime pause = new ElapsedTime();
        while (opModeIsActive() && pause.seconds() < RobotConstants.ENCODER_DRIVE_PAUSE_S) {
            telemetry.addLine(VERSION);
            telemetry.addLine("Pausing...");
            telemetry.update();
        }

        MoveResult back = moveAllWheelsTo(0, "Driving BACK");

        String time = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
        String row = String.format(Locale.US,
                "%s,%d,%.0f,%d,%.2f,%.2f,%d,%d,%d,%d,%.1f,%.2f,%b,%d,%d,%d,%d,%.1f,%.2f,%b,",
                time, runNumber, RobotConstants.ENCODER_DRIVE_DISTANCE_MM, targetTicks,
                RobotConstants.ENCODER_DRIVE_POWER, batteryVolts,
                out.finalTicks[0], out.finalTicks[1], out.finalTicks[2], out.finalTicks[3],
                out.avgErrorMm, out.seconds, out.timedOut,
                back.finalTicks[0], back.finalTicks[1], back.finalTicks[2], back.finalTicks[3],
                back.avgErrorMm, back.seconds, back.timedOut);
        boolean saved = log.appendLine(row);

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

    private MoveResult moveAllWheelsTo(int target, String label) {
        DcMotorEx[] motors = drive.allMotors();
        String[] names = {"Front-left ", "Front-right", "Back-left  ", "Back-right "};

        for (DcMotorEx motor : motors) {
            motor.setTargetPosition(target);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }
        for (DcMotorEx motor : motors) {
            motor.setPower(RobotConstants.ENCODER_DRIVE_POWER);
        }

        ElapsedTime timer = new ElapsedTime();
        MoveResult result = new MoveResult();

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
