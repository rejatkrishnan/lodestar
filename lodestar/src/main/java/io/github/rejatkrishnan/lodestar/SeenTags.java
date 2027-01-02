package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.hardware.Csv;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import java.util.ArrayList;
import java.util.List;

/**
 * Every tag that the cameras have seen during a run, for its log: which one it was, where in the picture, and how old that was. So somebody can find
 * out later how well a camera sees on a real field.
 */
final class SeenTags {
    private static final int NUMBERS = 4; // out of the lens, left, up, and how many milliseconds old

    private final List<TagCamera> cameras;
    private final List<TagMap.Landmark> tags = new ArrayList<>();
    private final int[] rows, which; // the row of the log, and the tag and the camera in one number
    private final float[] data;
    private int count;

    /** @param most so many of them fit in. Then the oldest ones are forgotten */
    SeenTags(List<TagCamera> cameras, int most) {
        this.cameras = cameras;
        rows = new int[most];
        which = new int[most];
        data = new float[NUMBERS * most];
    }

    /**
     * @param seen what all cameras have seen in this loop, one camera after the other
     * @param upTo for each camera, where those of the next one begin
     */
    void add(int row, double seconds, List<TagSighting> seen, int[] upTo) {
        int camera = 0;
        for (int k = 0; k < seen.size(); k++) {
            TagSighting t = seen.get(k);
            while (k >= upTo[camera]) camera++;
            int tag = 0;
            while (tag < tags.size() && tags.get(tag) != t.landmark) tag++;
            if (tag == tags.size()) tags.add(t.landmark);
            int at = count++ % rows.length, i = NUMBERS * at;
            rows[at] = row;
            which[at] = tag * cameras.size() + camera;
            data[i] = (float) t.ahead;
            data[i + 1] = (float) t.left;
            data[i + 2] = (float) t.up;
            data[i + 3] = (float) (1000 * (seconds - t.time));
        }
    }

    /** The oldest one that is still there. */
    int first() {
        return Math.max(0, count - rows.length);
    }

    /**
     * Writes down what the cameras have seen in one row. The rows have to come in their order.
     *
     * @param next the first one that hasn't been written yet
     * @return the same for the next row
     */
    int write(StringBuilder line, int row, int next) {
        boolean isFirst = true;
        for (; next < count && rows[next % rows.length] <= row; next++) {
            int at = next % rows.length, n = cameras.size();
            if (rows[at] < row) continue;
            if (!isFirst) line.append(" / ");
            isFirst = false;
            if (n > 1) line.append(RunLog.cell(cameras.get(which[at] % n).name())).append(": ");
            line.append(RunLog.cell(tags.get(which[at] / n).key));
            for (int k = 0; k < NUMBERS; k++) Csv.number(line.append(' '), data[NUMBERS * at + k]);
        }
        return next;
    }
}
