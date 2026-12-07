package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.config.RobotConstants;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

public class DriveCalibration {
    public static final String FILE_NAME = "drive_calibration.txt";

    public double[] trims = RobotConstants.WHEEL_TRIM.clone();
    public double strafeCorrection = RobotConstants.STRAFE_CORRECTION;
    public boolean forwardOnY = RobotConstants.POD_FORWARD_ON_Y;
    public int forwardSign = RobotConstants.POD_FORWARD_SIGN;
    public int leftSign = RobotConstants.POD_LEFT_SIGN;
    public double podAngleDeg = RobotConstants.POD_ANGLE_DEG;
    public double forwardPodLeftMm = RobotConstants.FORWARD_POD_LEFT_MM;
    public double sidePodForwardMm = RobotConstants.SIDE_POD_FORWARD_MM;
    public boolean loadedFromFile = false;

    public static File file() {
        return new File(AppUtil.ROBOT_DATA_DIR, FILE_NAME);
    }

    public static DriveCalibration load() {
        DriveCalibration cal = new DriveCalibration();
        File f = file();
        if (!f.exists()) {
            return cal;
        }
        try (BufferedReader reader = new BufferedReader(new FileReader(f))) {
            String line;
            while ((line = reader.readLine()) != null) {
                String[] kv = line.split("=");
                if (kv.length == 2) {
                    cal.apply(kv[0].trim(), kv[1].trim());
                }
            }
            cal.loadedFromFile = true;
        } catch (IOException | NumberFormatException e) {
            return new DriveCalibration();
        }
        return cal;
    }

    public static boolean delete() {
        File f = file();
        return !f.exists() || f.delete();
    }

    private void apply(String key, String value) {
        switch (key) {
            case "trim_fl": trims[0] = Double.parseDouble(value); break;
            case "trim_fr": trims[1] = Double.parseDouble(value); break;
            case "trim_bl": trims[2] = Double.parseDouble(value); break;
            case "trim_br": trims[3] = Double.parseDouble(value); break;
            case "strafe_correction": strafeCorrection = Double.parseDouble(value); break;
            case "forward_on_y": forwardOnY = Boolean.parseBoolean(value); break;
            case "forward_sign": forwardSign = Integer.parseInt(value); break;
            case "left_sign": leftSign = Integer.parseInt(value); break;
            case "pod_angle_deg": podAngleDeg = Double.parseDouble(value); break;
            case "forward_pod_left_mm": forwardPodLeftMm = Double.parseDouble(value); break;
            case "side_pod_forward_mm": sidePodForwardMm = Double.parseDouble(value); break;
            default: break;
        }
    }

    public boolean save() {
        File f = file();
        f.getParentFile().mkdirs();
        try (FileWriter writer = new FileWriter(f, false)) {
            writer.write(String.format(Locale.US,
                    "trim_fl=%.5f%ntrim_fr=%.5f%ntrim_bl=%.5f%ntrim_br=%.5f%n"
                            + "strafe_correction=%.4f%nforward_on_y=%b%nforward_sign=%d%nleft_sign=%d%n"
                            + "pod_angle_deg=%.3f%nforward_pod_left_mm=%.1f%nside_pod_forward_mm=%.1f%n",
                    trims[0], trims[1], trims[2], trims[3], strafeCorrection, forwardOnY, forwardSign, leftSign,
                    podAngleDeg, forwardPodLeftMm, sidePodForwardMm));
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    public String summary() {
        return String.format(Locale.US, "trims FL %.3f FR %.3f BL %.3f BR %.3f | strafe x%.2f | pods %s, angle %.1f deg%s",
                trims[0], trims[1], trims[2], trims[3], strafeCorrection,
                forwardOnY ? "fwd=Y" : "fwd=X", podAngleDeg, loadedFromFile ? " (from Auto Calibration)" : " (defaults)");
    }
}
