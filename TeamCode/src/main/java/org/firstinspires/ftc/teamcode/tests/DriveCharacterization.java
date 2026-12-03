package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.DriveTrain;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Drive Characterization", group = "Tests")
public class DriveCharacterization extends LinearOpMode {
    private static final String VERSION = "Drive Characterization v3 (about 4.5 min)";
    private static final String HEADER = "seg,motion,stop_mode,phase,p_fl,p_fr,p_bl,p_br,voltage,t,enc_x,enc_y,heading_rad,status,pass";

    private static final String[] MOTIONS = {"forward", "backward", "strafe_right", "strafe_left", "turn_right", "turn_left"};
    private static final double[][] PATTERNS = {
            {1, 1, 1, 1},
            {-1, -1, -1, -1},
            {1, -1, -1, 1},
            {-1, 1, 1, -1},
            {1, -1, 1, -1},
            {-1, 1, -1, 1}};
    private static final double[] LEVELS = {0.25, 0.40, 0.55};
    private static final double[] BACK_RATIOS = {0.30, 0.45, 0.60};
    private static final double BRAKE_LEVEL = 0.40;
    private static final double BRAKE_RATIO = 0.45;
    private static final int PASSES = 2;
    private static final double DRIVE_S = 1.4;
    private static final double STOP_S = 0.8;
    private static final int TOTAL_SEGMENTS = PASSES * (LEVELS.length * BACK_RATIOS.length + 1) * 6;

    private DcMotorEx[] motors;
    private DriveTrain drive;
    private GoBildaPinpointDriver pinpoint;
    private VoltageSensor battery;
    private final List<String> rows = new ArrayList<>();
    private int segment = 0;
    private int pass = 0;
    private String phase = "starting";

    @Override
    public void runOpMode() {
        drive = new DriveTrain(hardwareMap);
        motors = drive.allMotors();
        battery = hardwareMap.voltageSensor.iterator().next();
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT_NAME);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        while (opModeInInit()) {
            pinpoint.update();
            telemetry.addLine(VERSION);
            telemetry.addLine("Robot ON THE FLOOR in the middle of a clear 2 m x 2 m space.");
            telemetry.addLine("Push forward by hand -> a pod changes. Slide sideways -> the other pod changes.");
            telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
            telemetry.addData("X pod ticks", pinpoint.getEncoderX());
            telemetry.addData("Y pod ticks", pinpoint.getEncoderY());
            telemetry.addData("Heading deg", "%.1f", Math.toDegrees(pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS)));
            telemetry.addLine("Put it back in the middle, then press START.");
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }

        String fileName = "drive_char_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";

        while (opModeIsActive() && !gamepad1.x) {
            telemetry.addLine(VERSION);
            telemetry.addLine("HANDS OFF. Stand back. About 4.5 minutes of driving, strafing and spinning.");
            telemetry.addLine("If it gets near a wall or object: press STOP, move it to the middle, run again.");
            telemetry.addLine("Press X to start.");
            telemetry.update();
        }

        ElapsedTime settle = new ElapsedTime();
        while (opModeIsActive() && settle.seconds() < 1.0) {
            telemetry.addLine(VERSION);
            telemetry.addLine("Calibrating gyro - do not touch the robot...");
            telemetry.update();
        }
        pinpoint.recalibrateIMU();
        settle.reset();
        while (opModeIsActive() && settle.seconds() < 0.5) {
            idle();
        }

        for (pass = 1; pass <= PASSES && opModeIsActive(); pass++) {
            drive.setCoast(true);
            for (double level : LEVELS) {
                for (double ratio : BACK_RATIOS) {
                    runBlock(level, ratio, "coast");
                }
            }
            drive.setCoast(false);
            runBlock(BRAKE_LEVEL, BRAKE_RATIO, "brake");
        }
        drive.setCoast(true);
        setPowers(new double[4]);

        RunLog log = new RunLog(fileName, HEADER);
        boolean saved = log.appendLine(String.join("\n", rows));

        while (opModeIsActive()) {
            telemetry.addLine(VERSION);
            telemetry.addLine(saved ? "DONE. Data saved:" : "SAVE FAILED:");
            telemetry.addLine(log.path());
            telemetry.addData("Segments", "%d of %d", segment, TOTAL_SEGMENTS);
            telemetry.addLine("Press STOP, then plug the Control Hub into the laptop.");
            telemetry.update();
        }
    }

    private void runBlock(double level, double backRatio, String stopMode) {
        for (int m = 0; m < MOTIONS.length; m++) {
            if (!opModeIsActive()) {
                return;
            }
            double[] p = new double[4];
            for (int i = 0; i < 4; i++) {
                p[i] = PATTERNS[m][i] * level * (i < 2 ? 1.0 : backRatio);
            }
            segment++;
            phase = String.format(Locale.US, "pass %d: %s front %.2f back %.2f (%s)",
                    pass, MOTIONS[m], level, level * backRatio, stopMode);
            double volts = battery.getVoltage();

            setPowers(p);
            record(MOTIONS[m], stopMode, "drive", p, volts, DRIVE_S);
            setPowers(new double[4]);
            record(MOTIONS[m], stopMode, "stop", p, volts, STOP_S);
        }
    }

    private void record(String motion, String stopMode, String part, double[] p, double volts, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            pinpoint.update();
            rows.add(String.format(Locale.US, "%d,%s,%s,%s,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%d,%d,%.6f,%s,%d",
                    segment, motion, stopMode, part, p[0], p[1], p[2], p[3], volts, timer.seconds(),
                    pinpoint.getEncoderX(), pinpoint.getEncoderY(),
                    pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS), pinpoint.getDeviceStatus(), pass));
            telemetry.addLine(VERSION);
            telemetry.addData("Running", phase);
            telemetry.addData("Segment", "%d of %d", segment, TOTAL_SEGMENTS);
            telemetry.update();
        }
    }

    private void setPowers(double[] p) {
        for (int i = 0; i < 4; i++) {
            motors[i].setPower(p[i]);
        }
    }
}
