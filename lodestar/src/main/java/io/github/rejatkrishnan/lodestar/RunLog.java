package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Csv;

/**
 * Remembers the last minute or so of driving, loop by loop. It is saved on the robot when the program ends,
 * so that you can see afterward what the robot did.
 */
final class RunLog {
    private static final String HEADER = "seconds,x,y,heading,forwardSpeed,leftSpeed,turnSpeed,mode,"
            + "targetX,targetY,targetHeading,positionError,headingError,distanceLeft,targetSpeed,"
            + "frontLeft,frontRight,backLeft,backRight,volts\n";
    private static final int COLUMNS = 20, ROWS = 8000;

    private final float[] data = new float[COLUMNS * ROWS];
    private int rows;
    private double began = Double.NaN;

    void add(double seconds, Drive drive) {
        if (Double.isNaN(began)) began = seconds;
        PathFollower f = drive.follower();
        Pose p = drive.pose(), to = f.target();
        Twist v = drive.odometry().velocity();
        double[] power = drive.lastPowers();
        int i = rows++ % ROWS * COLUMNS;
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
        data[i] = (float) drive.voltage();
    }

    int rows() {
        return rows;
    }

    /** Everything as text that opens in a spreadsheet. */
    String text() {
        StringBuilder b = new StringBuilder(Math.min(rows, ROWS) * 120);
        b.append(HEADER);
        for (int r = Math.max(0, rows - ROWS); r < rows; r++) {
            int i = r % ROWS * COLUMNS;
            for (int c = 0; c < COLUMNS; c++) {
                Csv.number(b, data[i + c]);
                b.append(c + 1 < COLUMNS ? ',' : '\n');
            }
        }
        return b.toString();
    }
}
