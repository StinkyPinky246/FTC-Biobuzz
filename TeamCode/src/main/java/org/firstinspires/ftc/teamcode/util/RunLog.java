package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

public class RunLog {
    private final File file;

    public RunLog(String fileName, String header) {
        File folder = AppUtil.ROBOT_DATA_DIR;
        folder.mkdirs();
        file = new File(folder, fileName);
        if (!file.exists()) {
            appendLine(header);
        }
    }

    public boolean appendLine(String line) {
        try (FileWriter writer = new FileWriter(file, true)) {
            writer.write(line);
            writer.write("\n");
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    public String path() {
        return file.getAbsolutePath();
    }

    public int runCount() {
        int lines = 0;
        try (java.io.BufferedReader reader = new java.io.BufferedReader(new java.io.FileReader(file))) {
            while (reader.readLine() != null) lines++;
        } catch (IOException e) {
            return -1;
        }
        return Math.max(0, lines - 1);
    }
}
