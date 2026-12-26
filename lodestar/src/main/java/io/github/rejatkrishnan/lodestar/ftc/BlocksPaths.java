package io.github.rejatkrishnan.lodestar.ftc;

import io.github.rejatkrishnan.lodestar.dashboard.DrawnPaths;
import io.github.rejatkrishnan.lodestar.hardware.CodeFiles;
import io.github.rejatkrishnan.lodestar.hardware.SafeFile;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * The paths that a team has drawn for its Blocks programs. All of them are in one file on the hub. The path maker changes it, and the block
 * lodestar.MyPath.driveDrawn finds a path there by its name. The team's Java files, if there are any, stay what they are.
 */
final class BlocksPaths implements CodeFiles {
    /** What the path maker calls this file. */
    static final String NAME = "Paths for FTC Blocks";

    private final CodeFiles java;

    BlocksPaths(CodeFiles java) {
        this.java = java;
    }

    private static File file() {
        return new File(BlocksRobot.folder(), "paths.txt");
    }

    /** What the file says, or some paths for this season as long as nobody has drawn any. */
    static String text() {
        try {
            if (file().isFile()) return new String(BlocksRobot.read(file()), "UTF-8").replace("\r\n", "\n");
        } catch (IOException e) {
            BlocksRobot.log(e, "The drawn paths could not be read from " + file());
        }
        return BlocksRobot.SEASON.pathsForBlocks();
    }

    static DrawnPaths drawn() {
        return new DrawnPaths(text());
    }

    @Override
    public String drawnPaths() {
        return file().isFile() || BlocksRobot.isSaved() && !TuningOpModes.isInJava() ? NAME : null;
    }

    @Override
    public List<String> files() {
        List<String> all = new ArrayList<>();
        if (drawnPaths() != null) all.add(NAME);
        all.addAll(java.files());
        return all;
    }

    @Override
    public String read(String file) {
        return file.equals(NAME) ? text() : java.read(file);
    }

    @Override
    public synchronized String write(String file, String before, String after) {
        if (!file.equals(NAME)) return java.write(file, before, after);
        if (after == null) return "There is nothing to save.";
        if (!text().equals(before)) return "The paths on the robot were changed somewhere else. Load this page again.";
        try {
            SafeFile.write(file(), after.getBytes("UTF-8"));
            return null;
        } catch (IOException e) {
            return "The paths could not be saved: " + e.getMessage();
        }
    }

    @Override
    public List<String> mistakes() {
        return java.mistakes();
    }
}
