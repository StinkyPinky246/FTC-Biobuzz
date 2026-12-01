package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

/**
 * RunLog = a tiny "lab notebook" that saves one line per test run into a CSV file.
 *
 * CSV ("comma-separated values") is the simplest spreadsheet format: each line is a row,
 * and commas separate the columns. You can open it in Google Sheets or Excel.
 *
 * The file is saved ON THE CONTROL HUB, in the folder /sdcard/FIRST/data/.
 * To copy it to a computer (robot plugged in by USB), run:
 *     adb pull /sdcard/FIRST/data/<file name>
 */
public class RunLog {

    private final File file;

    /**
     * @param fileName for example "encoder_drive_runs.csv"
     * @param header   the column names, separated by commas. Written once, when the file is new.
     */
    public RunLog(String fileName, String header) {
        File folder = AppUtil.ROBOT_DATA_DIR; // /sdcard/FIRST/data
        //noinspection ResultOfMethodCallIgnored
        folder.mkdirs();
        file = new File(folder, fileName);
        if (!file.exists()) {
            appendLine(header);
        }
    }

    /** Add one row to the end of the file. Returns true if it saved OK. */
    public boolean appendLine(String line) {
        // "try-with-resources": Java closes the file for us automatically, even if
        // something goes wrong. FileWriter(file, true) means APPEND, don't overwrite.
        try (FileWriter writer = new FileWriter(file, true)) {
            writer.write(line);
            writer.write("\n");
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    /** Full path of the log file, to show on telemetry. */
    public String path() {
        return file.getAbsolutePath();
    }

    /** How many runs are saved so far (number of lines minus the header line). */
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
