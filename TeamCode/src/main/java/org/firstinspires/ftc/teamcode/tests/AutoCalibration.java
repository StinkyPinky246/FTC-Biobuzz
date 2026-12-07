package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.DriveTrain;
import org.firstinspires.ftc.teamcode.util.BlackBox;
import org.firstinspires.ftc.teamcode.util.DriveCalibration;
import org.firstinspires.ftc.teamcode.util.LiveView;
import org.firstinspires.ftc.teamcode.util.PodOdometry;
import org.firstinspires.ftc.teamcode.util.RunLog;
import org.firstinspires.ftc.teamcode.util.WheelCalibrator;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Auto Calibration", group = "Tests")
public class AutoCalibration extends LinearOpMode {
    private static final String VERSION = "Auto Calibration v3 (about 3 min, stays near start, black box, dashboard)";
    private static final String HEADER = "round,motion,level,trim_fl,trim_fr,trim_bl,trim_br,w_fl,w_fr,w_bl,w_br,"
            + "vx,vy,omega,heading_change_deg,voltage";

    private static final String[] MOTIONS = {"forward", "backward", "strafe_right", "strafe_left"};
    private static final double[][] COMMANDS = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    private static final double[] LEVELS = {0.45, 0.75};
    private static final int MAX_ROUNDS = 10;
    private static final int MIN_ROUNDS = 4;
    private static final double CONVERGED = 0.005;
    private static final double RAMP_S = 0.3;
    private static final double DRIVE_S = 1.6;
    private static final double WINDOW_START_S = 0.6;
    private static final double STOP_S = 0.5;
    private static final double HOME_TOL_MM = 20;
    private static final double HOME_TOL_RAD = Math.toRadians(1.5);
    private static final double HOME_TIMEOUT_S = 5.0;

    private DriveTrain drive;
    private PodOdometry odo;
    private DriveCalibration cal;
    private VoltageSensor battery;
    private final List<String> rows = new ArrayList<>();
    private final List<String> verifyLines = new ArrayList<>();
    private String phase = "starting";
    private String lastResult = "";
    private BlackBox box;
    private final LiveView live = new LiveView();

    @Override
    public void runOpMode() {
        cal = DriveCalibration.load();
        drive = new DriveTrain(hardwareMap);
        drive.setFeedforward(true);
        drive.setCoast(false);
        drive.setTrims(cal.trims);
        battery = hardwareMap.voltageSensor.iterator().next();
        odo = new PodOdometry(hardwareMap, cal);

        while (opModeInInit()) {
            odo.update();
            telemetry.addLine(VERSION);
            telemetry.addLine("Put the robot ON THE FLOOR in the middle of a clear 2 m x 2 m space.");
            telemetry.addLine("It drives about 0.8 m each way and drives itself back to the start after every move.");
            telemetry.addLine("Starting from: " + cal.summary());
            telemetry.addData("Pinpoint", odo.status());
            telemetry.addLine("Press START, then X. Hands off after that.");
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        while (opModeIsActive() && !gamepad1.x) {
            telemetry.addLine(VERSION);
            telemetry.addLine("Press X to begin. Robot must be still. B at any time = stop early and show results.");
            telemetry.update();
        }

        box = new BlackBox("autocal");
        calibrateGyro();
        if (opModeIsActive()) {
            detectPods();
        }

        WheelCalibrator fitter = new WheelCalibrator(RobotConstants.TURN_RADIUS_MM, 1.0 / cal.strafeCorrection);
        double[] trims = cal.trims.clone();
        String fileName = "auto_cal_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";
        int rounds = 0;
        double lastChange = 1;

        odo.resetPose();
        for (int round = 1; round <= MAX_ROUNDS && running(); round++) {
            double level = LEVELS[(round - 1) % LEVELS.length];
            for (int m = 0; m < MOTIONS.length && running(); m++) {
                home();
                phase = String.format(Locale.US, "round %d of up to %d: %s at %.2f", round, MAX_ROUNDS, MOTIONS[m], level);
                double[] meas = driveAndMeasure(COMMANDS[m][0] * level, COMMANDS[m][1] * level);
                if (meas == null) {
                    break;
                }
                double[] w = wheelTargets(COMMANDS[m][0] * level, COMMANDS[m][1] * level);
                fitter.add(trims, w, meas[0], meas[1], meas[2]);
                rows.add(String.format(Locale.US, "%d,%s,%.2f,%.5f,%.5f,%.5f,%.5f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.5f,%.3f,%.2f",
                        round, MOTIONS[m], level, trims[0], trims[1], trims[2], trims[3], w[0], w[1], w[2], w[3],
                        meas[0], meas[1], meas[2], Math.toDegrees(meas[3]), battery.getVoltage()));
            }
            if (!running()) {
                break;
            }
            fitter.fit();
            double[] next = fitter.trims();
            lastChange = 0;
            for (int i = 0; i < 4; i++) {
                next[i] = Math.max(0.6, Math.min(1.4, next[i]));
                lastChange = Math.max(lastChange, Math.abs(next[i] / trims[i] - 1));
            }
            trims = next;
            drive.setTrims(trims);
            rounds = round;
            lastResult = String.format(Locale.US, "after round %d: FL %.3f FR %.3f BL %.3f BR %.3f | change %.1f%% | strafe eff %.3f | pod angle fix %+.2f deg",
                    round, trims[0], trims[1], trims[2], trims[3], lastChange * 100, fitter.eta(),
                    Math.toDegrees(fitter.alphaOffsetRad()));
            if (round >= MIN_ROUNDS && lastChange < CONVERGED) {
                break;
            }
        }

        DriveCalibration result = new DriveCalibration();
        result.trims = trims;
        result.strafeCorrection = Math.max(1.0, Math.min(1.8, 1.0 / Math.max(0.3, fitter.eta())));
        result.forwardOnY = cal.forwardOnY;
        result.forwardSign = cal.forwardSign;
        result.leftSign = cal.leftSign;
        result.podAngleDeg = cal.podAngleDeg + Math.toDegrees(fitter.alphaOffsetRad());
        result.forwardPodLeftMm = cal.forwardPodLeftMm;
        result.sidePodForwardMm = cal.sidePodForwardMm;

        if (opModeIsActive() && rounds > 0) {
            cal.podAngleDeg = result.podAngleDeg;
            cal.strafeCorrection = result.strafeCorrection;
            verify();
            home();
        }
        drive.stop();
        box.record("done", gamepad1, drive, odo);
        box.flush();

        RunLog log = new RunLog(fileName, HEADER);
        boolean logged = rows.isEmpty() || log.appendLine(String.join("\n", rows));

        String saveState = rounds > 0 ? "Press A to SAVE these values for TeleOp, Y to throw them away." : "No full round finished. Nothing to save.";
        while (opModeIsActive()) {
            if (rounds > 0 && gamepad1.a && saveState.startsWith("Press")) {
                result.loadedFromFile = true;
                saveState = result.save() ? "SAVED. Mecanum TeleOp now uses these values." : "SAVE FAILED.";
            }
            if (rounds > 0 && gamepad1.y && saveState.startsWith("Press")) {
                saveState = "Thrown away. Old values kept.";
            }
            telemetry.addLine(VERSION);
            telemetry.addLine(String.format(Locale.US, "DONE: %d rounds, last change %.1f%%", rounds, lastChange * 100));
            telemetry.addLine(lastResult);
            telemetry.addLine("New: " + result.summary());
            telemetry.addLine("Check drive (lower is better):");
            for (String line : verifyLines) {
                telemetry.addLine("  " + line);
            }
            telemetry.addLine(saveState);
            telemetry.addLine(logged ? "Log: " + log.path() : "LOG SAVE FAILED");
            telemetry.addLine("Black box: " + (box.ok() ? box.name() : "WRITE FAILED"));
            telemetry.update();
        }
    }

    private boolean running() {
        return opModeIsActive() && !gamepad1.b;
    }

    private void calibrateGyro() {
        drive.stop();
        phase = "gyro: keep still";
        waitFor(1.0);
        odo.recalibrateGyro();
        waitFor(0.6);
        odo.sync();
        double start = odo.heading();
        ElapsedTime t = new ElapsedTime();
        waitFor(1.5);
        double bias = (odo.heading() - start) / t.seconds();
        odo.setBias(bias);
        lastResult = String.format(Locale.US, "gyro drift removed: %.3f deg/s", Math.toDegrees(bias));
    }

    private void detectPods() {
        phase = "checking which pod is which";
        odo.update();
        int x0 = odo.rawX();
        int y0 = odo.rawY();
        nudge(0.35, 0);
        int fx = odo.rawX() - x0;
        int fy = odo.rawY() - y0;
        nudge(-0.35, 0);
        x0 = odo.rawX();
        y0 = odo.rawY();
        nudge(0, -0.35);
        int lx = odo.rawX() - x0;
        int ly = odo.rawY() - y0;
        nudge(0, 0.35);

        boolean onY = Math.abs(fy) > Math.abs(fx);
        int fwd = onY ? fy : fx;
        int left = onY ? lx : ly;
        double minTicks = 30 * RobotConstants.POD_TICKS_PER_MM;
        if (Math.abs(fwd) > minTicks && Math.abs(left) > minTicks) {
            cal.forwardOnY = onY;
            cal.forwardSign = fwd > 0 ? 1 : -1;
            cal.leftSign = left > 0 ? 1 : -1;
            lastResult = String.format(Locale.US, "pods: forward on %s (sign %d), left sign %d",
                    onY ? "Y" : "X", cal.forwardSign, cal.leftSign);
        } else {
            lastResult = "pods: nudge too small, kept saved mapping";
        }
        odo.sync();
    }

    private void nudge(double f, double s) {
        drive.drive(f, s, 0);
        waitFor(0.5);
        drive.stop();
        waitFor(0.4);
    }

    private void waitFor(double seconds) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < seconds) {
            odo.update();
            show();
        }
    }

    private void home() {
        phase = "returning to start";
        ElapsedTime total = new ElapsedTime();
        ElapsedTime inside = new ElapsedTime();
        boolean wasInside = false;
        while (opModeIsActive() && total.seconds() < HOME_TIMEOUT_S) {
            odo.update();
            double h = odo.heading();
            double ex = -odo.x();
            double ey = -odo.y();
            double fr = ex * Math.cos(h) + ey * Math.sin(h);
            double lr = -ex * Math.sin(h) + ey * Math.cos(h);
            boolean in = Math.hypot(ex, ey) < HOME_TOL_MM && Math.abs(h) < HOME_TOL_RAD;
            if (in && !wasInside) {
                inside.reset();
            }
            wasInside = in;
            if (in && inside.seconds() > 0.25) {
                break;
            }
            double f = clamp(fr / 350.0, 0.45);
            double s = clamp(-lr / 350.0 * cal.strafeCorrection, 0.45);
            double t = clamp(1.2 * h, 0.35);
            if (in) {
                f = 0;
                s = 0;
                t = 0;
            }
            drive.drive(f, s, t);
            show();
        }
        drive.stop();
        waitFor(0.2);
    }

    private double[] driveAndMeasure(double f, double s) {
        ElapsedTime t = new ElapsedTime();
        double f0 = 0;
        double l0 = 0;
        double h0 = 0;
        double tStart = 0;
        boolean started = false;
        while (opModeIsActive() && t.seconds() < DRIVE_S) {
            double k = Math.min(1.0, t.seconds() / RAMP_S);
            drive.drive(f * k, s * k, 0);
            odo.update();
            if (!started && t.seconds() >= WINDOW_START_S) {
                started = true;
                f0 = odo.totalForward();
                l0 = odo.totalLeft();
                h0 = odo.heading();
                tStart = t.seconds();
            }
            show();
        }
        double span = t.seconds() - tStart;
        double vx = (odo.totalForward() - f0) / span;
        double vy = (odo.totalLeft() - l0) / span;
        double dh = odo.heading() - h0;
        drive.stop();
        waitFor(STOP_S);
        if (!opModeIsActive() || !started) {
            return null;
        }
        return new double[] {vx, vy, dh / span, dh};
    }

    private void verify() {
        String[] names = {"forward", "strafe right", "spin right", "spin left"};
        double[][] cmds = {{0.6, 0, 0}, {0, 0.6, 0}, {0, 0, 0.5}, {0, 0, -0.5}};
        for (int i = 0; i < names.length && running(); i++) {
            home();
            phase = "checking: " + names[i];
            odo.update();
            double x0 = odo.x();
            double y0 = odo.y();
            double h0 = odo.heading();
            ElapsedTime t = new ElapsedTime();
            while (opModeIsActive() && t.seconds() < 1.5) {
                double k = Math.min(1.0, t.seconds() / RAMP_S);
                drive.drive(cmds[i][0] * k, cmds[i][1] * k, cmds[i][2] * k);
                odo.update();
                show();
            }
            drive.stop();
            waitFor(STOP_S);
            double dx = odo.x() - x0;
            double dy = odo.y() - y0;
            double dh = odo.heading() - h0;
            double along = dx * Math.cos(h0) + dy * Math.sin(h0);
            double side = -dx * Math.sin(h0) + dy * Math.cos(h0);
            if (i == 0) {
                verifyLines.add(String.format(Locale.US, "forward %.0f mm: drifted %s %.0f mm (%.1f per m), turned %+.1f deg",
                        along, side > 0 ? "LEFT" : "RIGHT", Math.abs(side), 1000 * Math.abs(side) / Math.max(1, Math.abs(along)),
                        Math.toDegrees(dh)));
            } else if (i == 1) {
                verifyLines.add(String.format(Locale.US, "strafe right %.0f mm: drifted %s %.0f mm (%.1f per m), turned %+.1f deg",
                        -side, along > 0 ? "FORWARD" : "BACK", Math.abs(along), 1000 * Math.abs(along) / Math.max(1, Math.abs(side)),
                        Math.toDegrees(dh)));
            } else {
                verifyLines.add(String.format(Locale.US, "%s %.0f deg: center wandered %.0f mm",
                        names[i], Math.abs(Math.toDegrees(dh)), Math.hypot(dx, dy)));
            }
        }
    }

    private static double[] wheelTargets(double f, double s) {
        double[] mix = {f + s, f - s, f - s, f + s};
        double biggest = 1.0;
        for (double m : mix) {
            biggest = Math.max(biggest, Math.abs(m));
        }
        double[] w = new double[4];
        for (int i = 0; i < 4; i++) {
            w[i] = mix[i] / biggest * RobotConstants.DRIVE_MAX_MM_PER_S;
        }
        return w;
    }

    private static double clamp(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }

    private void show() {
        if (box != null) {
            box.record(phase, gamepad1, drive, odo);
        }
        live.put("result", lastResult);
        live.send(phase, drive, odo);
        telemetry.addLine(VERSION);
        telemetry.addData("Now", phase);
        telemetry.addLine(lastResult);
        telemetry.addData("Position", "x %.0f mm  y %.0f mm  heading %.1f deg", odo.x(), odo.y(), Math.toDegrees(odo.heading()));
        telemetry.addLine("Hold B = stop early. Press STOP if it heads for a wall.");
        telemetry.update();
    }
}
