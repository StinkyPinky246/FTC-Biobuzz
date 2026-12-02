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
    private static final String VERSION = "Drive Characterization v1";
    private static final String HEADER = "seg,motion,stop_mode,phase,p_fl,p_fr,p_bl,p_br,voltage,t,enc_x,enc_y,heading_rad,status";

    private static final String[] MOTIONS = {"forward", "backward", "strafe_right", "strafe_left", "turn_right", "turn_left"};
    private static final double[][] PATTERNS = {
            {1, 1, 1, 1},
            {-1, -1, -1, -1},
            {1, -1, -1, 1},
            {-1, 1, 1, -1},
            {1, -1, 1, -1},
            {-1, 1, -1, 1}};
    private static final double[] BALANCED_LEVELS = {0.3, 0.5, 0.7};
    private static final double RAW_LEVEL = 0.25;
    private static final double BRAKE_LEVEL = 0.5;
    private static final double DRIVE_S = 0.9;
    private static final double STOP_S = 0.8;

    private DcMotorEx[] motors;
    private DriveTrain drive;
    private GoBildaPinpointDriver pinpoint;
    private VoltageSensor battery;
    private final List<String> rows = new ArrayList<>();
    private int segment = 0;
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
            telemetry.addLine("Check: push the robot forward by hand -> X pod changes.");
            telemetry.addLine("Slide it sideways by hand -> Y pod changes. Spin it -> heading changes.");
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

        phase = "waiting for X";
        while (opModeIsActive() && !gamepad1.x) {
            telemetry.addLine(VERSION);
            telemetry.addLine("HANDS OFF. Stand back. The robot will drive, strafe and spin for about 60 s.");
            telemetry.addLine("Press X to start. Press STOP on the Driver Hub to abort any time.");
            telemetry.update();
        }

        drive.setCoast(true);
        for (double level : BALANCED_LEVELS) {
            runBlock(level, RobotConstants.FRONT_WHEEL_SCALE, RobotConstants.BACK_WHEEL_SCALE, "coast");
        }
        runBlock(RAW_LEVEL, 1.0, 1.0, "coast");
        drive.setCoast(false);
        runBlock(BRAKE_LEVEL, RobotConstants.FRONT_WHEEL_SCALE, RobotConstants.BACK_WHEEL_SCALE, "brake");
        drive.setCoast(true);
        setPowers(new double[4]);

        RunLog log = new RunLog(fileName, HEADER);
        boolean saved = log.appendLine(String.join("\n", rows));

        while (opModeIsActive()) {
            telemetry.addLine(VERSION);
            telemetry.addLine(saved ? "DONE. Data saved:" : "SAVE FAILED:");
            telemetry.addLine(log.path());
            telemetry.addData("Segments", segment);
            telemetry.addData("Rows", rows.size());
            telemetry.addLine("Press STOP, then plug the Control Hub into the laptop.");
            telemetry.update();
        }
    }

    private void runBlock(double level, double frontScale, double backScale, String stopMode) {
        for (int m = 0; m < MOTIONS.length; m++) {
            if (!opModeIsActive()) {
                return;
            }
            double[] p = new double[4];
            for (int i = 0; i < 4; i++) {
                double scale = i < 2 ? frontScale : backScale;
                p[i] = PATTERNS[m][i] * level * scale;
            }
            segment++;
            phase = String.format(Locale.US, "%s at %.2f (%s)", MOTIONS[m], level, stopMode);
            double volts = battery.getVoltage();

            setPowers(p);
            record(MOTIONS[m], stopMode, "drive", p, volts, DRIVE_S);
            double[] zero = new double[4];
            setPowers(zero);
            record(MOTIONS[m], stopMode, "stop", p, volts, STOP_S);
        }
    }

    private void record(String motion, String stopMode, String part, double[] p, double volts, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            pinpoint.update();
            double t = timer.seconds();
            rows.add(String.format(Locale.US, "%d,%s,%s,%s,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%d,%d,%.6f,%s",
                    segment, motion, stopMode, part, p[0], p[1], p[2], p[3], volts, t,
                    pinpoint.getEncoderX(), pinpoint.getEncoderY(),
                    pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS), pinpoint.getDeviceStatus()));
            telemetry.addLine(VERSION);
            telemetry.addData("Running", phase);
            telemetry.addData("Segment", segment);
            telemetry.update();
        }
    }

    private void setPowers(double[] p) {
        for (int i = 0; i < 4; i++) {
            motors[i].setPower(p[i]);
        }
    }
}
