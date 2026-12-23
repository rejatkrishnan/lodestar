package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Csv;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import java.util.ArrayList;
import java.util.List;

/**
 * Remembers the last minute or so of driving, loop by loop, with what the mechanisms did. It is saved on the robot
 * when the program ends, so that you can see afterward what the robot did.
 */
final class RunLog {
    private static final String DRIVING = "seconds,x,y,heading,forwardSpeed,leftSpeed,turnSpeed,mode,"
            + "targetX,targetY,targetHeading,positionError,headingError,distanceLeft,targetSpeed,"
            + "frontLeft,frontRight,backLeft,backRight,volts,"
            + "odometryRead,gyroError,sensorsMs,commandsMs,mechanismsMs,motorsMs";
    private static final int ROWS = 8000;

    private final List<Mechanism> mechanisms = new ArrayList<>();
    private final List<String> kinds = new ArrayList<>();
    private final View view = new View();
    private final String header;
    private final int columns;
    private final float[] data;
    private int rows;
    private double began = Double.NaN;

    /** The part of a loop that ended last, and how long the parts took. */
    private double partEnded;
    private final double[] parts = new double[4];
    private int part;

    /** @param all the robot's mechanisms; those that show a number on the dashboard are in the log too */
    RunLog(List<Mechanism> all) {
        StringBuilder names = new StringBuilder(DRIVING);
        for (Mechanism m : all) {
            look(m);
            if (view.kind.equals("text")) continue;
            mechanisms.add(m);
            kinds.add(view.kind);
            String name = m.name().replaceAll("[\",\\r\\n]", " ");
            if (!view.kind.equals("roller")) names.append(',').append(name);
            if (moves(view.kind)) names.append(',').append(name).append(" goal");
            if (!view.kind.equals("servo")) names.append(',').append(name).append(" power");
        }
        columns = names.toString().split(",").length;
        // The last column is empty. Its title says which version of Lodestar wrote this.
        header = names.append(",Lodestar ").append(Lodestar.VERSION).append('\n').toString();
        data = new float[columns * ROWS];
    }

    /** True for what a motor moves to a goal: a wheel at a speed, or an arm to an angle. */
    private static boolean moves(String kind) {
        return !kind.equals("roller") && !kind.equals("servo");
    }

    private void look(Mechanism m) {
        view.value = view.goal = view.power = Double.NaN;
        view.kind = "text";
        try {
            m.doView(view);
        } catch (RuntimeException e) {
            view.kind = "text"; // a mistake in how a team draws its mechanism must not stop the robot
        }
    }

    void loopBegins(double seconds) {
        partEnded = seconds;
        part = 0;
    }

    /** A part of the loop is over: reading the sensors, the commands, the mechanisms or the drive motors. */
    void partEnds(double seconds) {
        parts[part++] = seconds - partEnded;
        partEnded = seconds;
    }

    /** @param gyroError what the gyro was found to count too much, in degrees per second */
    void add(double seconds, Drive drive, double gyroError) {
        if (Double.isNaN(began)) began = seconds;
        PathFollower f = drive.follower();
        Pose p = drive.pose(), to = f.target();
        Twist v = drive.odometry().velocity();
        double[] power = drive.lastPowers();
        int i = rows++ % ROWS * columns;
        data[i++] = (float) (seconds - began);
        data[i++] = (float) p.x;
        data[i++] = (float) p.y;
        data[i++] = (float) p.headingDegrees();
        data[i++] = (float) v.vx;
        data[i++] = (float) v.vy;
        data[i++] = (float) Math.toDegrees(v.omega);
        data[i++] = f.mode().ordinal();
        data[i++] = to == null ? 0 : (float) to.x;
        data[i++] = to == null ? 0 : (float) to.y;
        data[i++] = to == null ? 0 : (float) to.headingDegrees();
        data[i++] = (float) f.positionError();
        data[i++] = (float) f.headingErrorDegrees();
        data[i++] = (float) f.distanceRemaining();
        data[i++] = (float) f.targetSpeed();
        for (int k = 0; k < 4; k++) data[i++] = (float) power[k];
        data[i++] = (float) drive.voltage();
        data[i++] = drive.odometry().readFailed() ? 0 : 1;
        data[i++] = (float) gyroError;
        for (int k = 0; k < 4; k++) data[i++] = (float) (1000 * parts[k]);
        for (int k = 0; k < mechanisms.size(); k++) {
            look(mechanisms.get(k));
            String kind = kinds.get(k);
            if (!kind.equals("roller")) data[i++] = (float) view.value;
            if (moves(kind)) data[i++] = (float) view.goal;
            if (!kind.equals("servo")) data[i++] = (float) view.power;
        }
    }

    int rows() {
        return rows;
    }

    /** Everything as text that opens in a spreadsheet. */
    String text() {
        StringBuilder b = new StringBuilder(Math.min(rows, ROWS) * 6 * columns);
        b.append(header);
        for (int r = Math.max(0, rows - ROWS); r < rows; r++) {
            int i = r % ROWS * columns;
            for (int c = 0; c < columns; c++) {
                Csv.number(b, data[i + c]);
                b.append(',');
            }
            b.append('\n');
        }
        return b.toString();
    }
}
