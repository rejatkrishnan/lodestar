package io.github.rejatkrishnan.lodestar.hardware;

import io.github.rejatkrishnan.lodestar.RobotCalibration;
import java.io.File;
import java.util.Properties;

/** What a robot's computer keeps from one program to the next, and while the robot is off. */
public interface Storage {
    /** Loads the saved calibration, or returns null if there is none. */
    RobotCalibration loadCalibration();

    void saveCalibration(RobotCalibration calibration);

    /** Numbers that were changed on the dashboard and saved, or null. */
    default Properties loadValues() {
        return null;
    }

    /** Keeps numbers changed on the dashboard for the next time. If that is not possible, the message of the exception says why. */
    default void saveValues(Properties values) {}

    /** False while the web pages are switched off. */
    default boolean hasPages() {
        return true;
    }

    /**
     * Switches the web pages off or on, until somebody does that again. The rules of a competition allow none on a robot's Wi-Fi. If this is not
     * possible, the message of the exception says why.
     */
    default void switchPages(boolean on) {}

    /** Where to keep what happens during a run, or null if nobody wants to know. */
    default Logs logs() {
        return null;
    }

    /** The team's code, or null if the robot does not have it. */
    default CodeFiles code() {
        return null;
    }

    /** The folder with the libraries that a team has uploaded with OnBot Java, or null if there is none. */
    default File uploads() {
        return null;
    }
}
