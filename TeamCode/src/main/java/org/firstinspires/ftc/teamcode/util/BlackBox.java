package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.hardware.DriveTrain;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;

public class BlackBox {
    public static final String FOLDER = "blackbox";
    private static final double PERIOD_S = 0.02;
    private static final double FLUSH_S = 0.5;
    private static final int KEEP_FILES = 40;
    private static final String HEADER = "t,state,lsx,lsy,rsx,rsy,lt,rt,buttons,cmd_f,cmd_s,cmd_t,"
            + "p_fl,p_fr,p_bl,p_br,voltage,x_mm,y_mm,heading_deg,v_fwd,v_left,turn_dps,pod_x,pod_y";

    private final File file;
    private final ElapsedTime clock = new ElapsedTime();
    private final StringBuilder buffer = new StringBuilder();
    private double lastRow = -1;
    private double lastFlush = 0;
    private boolean ok = true;

    public BlackBox(String opModeName) {
        File folder = new File(AppUtil.ROBOT_DATA_DIR, FOLDER);
        folder.mkdirs();
        prune(folder);
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        file = new File(folder, opModeName + "_" + stamp + ".csv");
        buffer.append(HEADER).append('\n');
    }

    public void record(String state, Gamepad g, DriveTrain drive, PodOdometry odo) {
        double t = clock.seconds();
        if (lastRow >= 0 && t - lastRow < PERIOD_S) {
            return;
        }
        lastRow = t;
        double[] c = drive.lastCommand();
        double[] p = drive.lastPowers();
        buffer.append(String.format(Locale.US, "%.3f,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f",
                t, state.replace(',', ';'), g.left_stick_x, g.left_stick_y, g.right_stick_x, g.right_stick_y,
                g.left_trigger, g.right_trigger, buttons(g), c[0], c[1], c[2], p[0], p[1], p[2], p[3], drive.voltage()));
        if (odo != null) {
            buffer.append(String.format(Locale.US, ",%.1f,%.1f,%.2f,%.0f,%.0f,%.1f,%d,%d",
                    odo.x(), odo.y(), Math.toDegrees(odo.heading()), odo.velForward(), odo.velLeft(),
                    Math.toDegrees(odo.omega()), odo.rawX(), odo.rawY()));
        } else {
            buffer.append(",,,,,,,,");
        }
        buffer.append('\n');
        if (t - lastFlush > FLUSH_S) {
            flush();
            lastFlush = t;
        }
    }

    public void flush() {
        if (buffer.length() == 0) {
            return;
        }
        try (FileWriter writer = new FileWriter(file, true)) {
            writer.write(buffer.toString());
            buffer.setLength(0);
        } catch (IOException e) {
            ok = false;
        }
    }

    public boolean ok() {
        return ok;
    }

    public String name() {
        return file.getName();
    }

    private static String buttons(Gamepad g) {
        StringBuilder b = new StringBuilder();
        add(b, g.a, "A");
        add(b, g.b, "B");
        add(b, g.x, "X");
        add(b, g.y, "Y");
        add(b, g.left_bumper, "LB");
        add(b, g.right_bumper, "RB");
        add(b, g.dpad_up, "UP");
        add(b, g.dpad_down, "DOWN");
        add(b, g.dpad_left, "LEFT");
        add(b, g.dpad_right, "RIGHT");
        add(b, g.back, "BACK");
        add(b, g.start, "START");
        add(b, g.left_stick_button, "LS");
        add(b, g.right_stick_button, "RS");
        return b.length() == 0 ? "-" : b.toString();
    }

    private static void add(StringBuilder b, boolean pressed, String name) {
        if (pressed) {
            if (b.length() > 0) {
                b.append('+');
            }
            b.append(name);
        }
    }

    private static void prune(File folder) {
        File[] files = folder.listFiles();
        if (files == null || files.length < KEEP_FILES) {
            return;
        }
        Arrays.sort(files, (a, b) -> Long.compare(a.lastModified(), b.lastModified()));
        for (int i = 0; i <= files.length - KEEP_FILES; i++) {
            files[i].delete();
        }
    }
}
