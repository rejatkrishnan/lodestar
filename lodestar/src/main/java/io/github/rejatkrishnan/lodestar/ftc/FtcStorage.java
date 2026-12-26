package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.util.RobotLog;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.hardware.CodeFiles;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.hardware.SafeFile;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.Properties;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/** What Lodestar keeps on the Control Hub, as files in a folder of FIRST's app. */
class FtcStorage implements Storage {
    /** Where the tuning OpModes save what they measure. */
    public static final File CALIBRATION_FILE = new File(AppUtil.FIRST_FOLDER, "lodestar/calibration.properties");

    /** Where numbers changed on the dashboard are kept. */
    private static final File VALUES_FILE = new File(AppUtil.FIRST_FOLDER, "lodestar/values.properties");

    /** The web pages stay closed for as long as this file is there. */
    private static final File NO_PAGES = new File(AppUtil.FIRST_FOLDER, "lodestar/web-pages-are-off.txt");

    /** What a team has written and uploaded with OnBot Java. */
    private static final CodeFiles CODE = new BlocksPaths(new OnBotJava(AppUtil.FIRST_FOLDER));
    private static final File UPLOADS = new File(AppUtil.FIRST_FOLDER, "ExternalLibraries");

    private static final Logs LOGS = new FtcLogs();

    @Override
    public RobotCalibration loadCalibration() {
        if (!CALIBRATION_FILE.exists()) return null;
        try {
            return RobotCalibration.load(CALIBRATION_FILE);
        } catch (IOException e) {
            RobotLog.addGlobalWarningMessage("Lodestar: " + e.getMessage());
            return null;
        }
    }

    @Override
    public void saveCalibration(RobotCalibration calibration) {
        try {
            calibration.save(CALIBRATION_FILE);
        } catch (IOException e) {
            throw new IllegalStateException("Could not save the calibration: " + e.getMessage(), e);
        }
    }

    @Override
    public Properties loadValues() {
        if (!VALUES_FILE.exists()) return null;
        Properties p = new Properties();
        try (InputStream in = new FileInputStream(VALUES_FILE)) {
            p.load(in);
        } catch (IOException | IllegalArgumentException e) {
            RobotLog.addGlobalWarningMessage("Lodestar: could not read the saved dashboard values, so the code's are used.");
            return null;
        }
        return p;
    }

    @Override
    public void saveValues(Properties values) {
        try {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            values.store(out, "Numbers changed on the Lodestar dashboard. Delete this file to use the code's.");
            SafeFile.write(VALUES_FILE, out.toByteArray());
        } catch (IOException e) {
            throw new IllegalStateException("The numbers could not be saved: " + e.getMessage(), e);
        }
    }

    @Override
    public boolean hasPages() {
        return !NO_PAGES.exists();
    }

    @Override
    public void switchPages(boolean on) {
        if (on == hasPages()) return;
        try {
            if (!on) SafeFile.write(NO_PAGES, ("\"" + TuningOpModes.WEB_PAGES + "\" has written this. Delete it to have the pages back.\n").getBytes("UTF-8"));
            else if (!NO_PAGES.delete()) throw new IOException("Could not delete " + NO_PAGES);
        } catch (IOException e) {
            throw new IllegalStateException("The web pages could not be switched " + (on ? "on: " : "off for good: ") + e.getMessage(), e);
        }
    }

    @Override
    public Logs logs() {
        return LOGS;
    }

    @Override
    public CodeFiles code() {
        return CODE;
    }

    @Override
    public File uploads() {
        return UPLOADS;
    }
}
