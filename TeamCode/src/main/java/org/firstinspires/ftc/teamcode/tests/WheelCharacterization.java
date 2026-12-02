package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.DriveTrain;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Wheel Characterization", group = "Tests")
public class WheelCharacterization extends LinearOpMode {
    private static final String VERSION = "Wheel Characterization v1";
    private static final String[] NAMES = {"FL", "FR", "BL", "BR"};
    private static final double HAND_TURNS = 5.0;
    private static final double[] POWERS = {
            0.03, 0.05, 0.07, 0.09, 0.11, 0.13, 0.15, 0.20, 0.25, 0.30,
            0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00};
    private static final double SETTLE_S = 1.0;
    private static final double MEASURE_S = 0.6;
    private static final double SPIN_UP_S = 1.5;
    private static final double STOP_RECORD_S = 2.0;
    private static final String HEADER = "kind,wheel,mode,dir,power,voltage,t,pos,vel_pos,vel_hub,value";

    private DriveTrain drive;
    private DcMotorEx[] motors;
    private List<LynxModule> hubs;
    private VoltageSensor battery;
    private final List<String> rows = new ArrayList<>();
    private String phase = "starting";

    @Override
    public void runOpMode() {
        drive = new DriveTrain(hardwareMap);
        motors = drive.allMotors();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.addLine(VERSION);
        telemetry.addLine("Put the robot ON A BOX so all four wheels are off the ground.");
        telemetry.addLine("Use a fully charged battery. Press START.");
        telemetry.update();
        waitForStart();

        String fileName = "wheel_char_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";

        handTurnPhase();
        if (opModeIsActive()) {
            waitForGo();
        }
        if (opModeIsActive()) {
            sweepPhase();
        }
        if (opModeIsActive()) {
            stopPhase(DcMotor.ZeroPowerBehavior.FLOAT, "coast");
        }
        if (opModeIsActive()) {
            stopPhase(DcMotor.ZeroPowerBehavior.BRAKE, "brake");
        }
        setAll(0);

        RunLog log = new RunLog(fileName, HEADER);
        boolean saved = log.appendLine(String.join("\n", rows));

        while (opModeIsActive()) {
            telemetry.addLine(VERSION);
            telemetry.addLine(saved ? "DONE. Data saved:" : "SAVE FAILED:");
            telemetry.addLine(log.path());
            telemetry.addData("Rows", rows.size());
            telemetry.addLine("Press STOP. Plug the Control Hub into the laptop so Claude can read the file.");
            telemetry.update();
        }
    }

    private void handTurnPhase() {
        phase = "hand turn";
        drive.setCoast(true);
        drive.resetEncoders();
        while (opModeIsActive() && !gamepad1.a && !gamepad1.b) {
            clearCache();
            telemetry.addLine(VERSION);
            telemetry.addLine("STEP 1: put a tape mark on each wheel.");
            telemetry.addLine(String.format(Locale.US, "Turn EVERY wheel by hand exactly %.0f full turns, then press A.", HAND_TURNS));
            telemetry.addLine("Press B to skip (results will assume all motors are NeveRest 40).");
            for (int i = 0; i < 4; i++) {
                telemetry.addLine(String.format(Locale.US, "%s ticks: %d", NAMES[i], motors[i].getCurrentPosition()));
            }
            telemetry.update();
        }
        if (gamepad1.a) {
            clearCache();
            for (int i = 0; i < 4; i++) {
                double tpr = Math.abs(motors[i].getCurrentPosition()) / HAND_TURNS;
                rows.add(String.format(Locale.US, "tpr,%s,,,,,,,,,%.2f", NAMES[i], tpr));
            }
        }
        while (opModeIsActive() && (gamepad1.a || gamepad1.b)) {
            idle();
        }
    }

    private void waitForGo() {
        phase = "waiting for X";
        while (opModeIsActive() && !gamepad1.x) {
            telemetry.addLine(VERSION);
            telemetry.addLine("STEP 2: HANDS OFF the wheels. Robot must be on the box.");
            telemetry.addLine("Press X to start. Wheels will spin for about 90 seconds.");
            telemetry.update();
        }
        pause(1.0);
    }

    private void sweepPhase() {
        drive.setCoast(true);
        drive.resetEncoders();
        int[] dirs = {1, -1};
        for (int dir : dirs) {
            for (double p : POWERS) {
                if (!opModeIsActive()) {
                    return;
                }
                phase = String.format(Locale.US, "sweep power %.2f dir %d", p, dir);
                setAll(p * dir);
                pause(SETTLE_S);

                clearCache();
                double[] pos0 = positions();
                ElapsedTime timer = new ElapsedTime();
                double[] hubSum = new double[4];
                double voltSum = 0;
                int samples = 0;
                while (opModeIsActive() && timer.seconds() < MEASURE_S) {
                    clearCache();
                    for (int i = 0; i < 4; i++) {
                        hubSum[i] += motors[i].getVelocity();
                    }
                    voltSum += battery.getVoltage();
                    samples++;
                }
                clearCache();
                double[] pos1 = positions();
                double seconds = timer.seconds();
                if (samples == 0) {
                    return;
                }
                double volts = voltSum / samples;
                for (int i = 0; i < 4; i++) {
                    double velPos = (pos1[i] - pos0[i]) / seconds;
                    rows.add(String.format(Locale.US, "sweep,%s,,%d,%.3f,%.3f,,,%.2f,%.2f,",
                            NAMES[i], dir, p * dir, volts, velPos, hubSum[i] / samples));
                }
            }
            setAll(0);
            pause(1.0);
        }
    }

    private void stopPhase(DcMotor.ZeroPowerBehavior behavior, String label) {
        drive.setCoast(behavior == DcMotor.ZeroPowerBehavior.FLOAT);
        int[] dirs = {1, -1};
        for (int dir : dirs) {
            if (!opModeIsActive()) {
                return;
            }
            phase = "stop test " + label + " dir " + dir;
            ElapsedTime timer = new ElapsedTime();
            setAll(dir);
            while (opModeIsActive() && timer.seconds() < SPIN_UP_S) {
                recordStopRow(label, dir, timer.seconds() - SPIN_UP_S);
            }
            setAll(0);
            double zero = timer.seconds();
            while (opModeIsActive() && timer.seconds() - zero < STOP_RECORD_S) {
                recordStopRow(label, dir, timer.seconds() - zero);
            }
        }
        pause(0.5);
    }

    private void recordStopRow(String label, int dir, double t) {
        clearCache();
        double volts = battery.getVoltage();
        for (int i = 0; i < 4; i++) {
            rows.add(String.format(Locale.US, "stop,%s,%s,%d,,%.3f,%.4f,%d,,%.2f,",
                    NAMES[i], label, dir, volts, t, motors[i].getCurrentPosition(), motors[i].getVelocity()));
        }
    }

    private void pause(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            telemetry.addLine(VERSION);
            telemetry.addData("Running", phase);
            telemetry.addData("Rows recorded", rows.size());
            telemetry.addLine("Press STOP at any time to abort.");
            telemetry.update();
        }
    }

    private void setAll(double power) {
        for (DcMotorEx motor : motors) {
            motor.setPower(power);
        }
    }

    private double[] positions() {
        double[] pos = new double[4];
        for (int i = 0; i < 4; i++) {
            pos[i] = motors[i].getCurrentPosition();
        }
        return pos;
    }

    private void clearCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }
}
