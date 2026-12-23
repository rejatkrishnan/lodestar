package io.github.rejatkrishnan.lodestar.hardware;

/** Writes numbers for a table that opens in a spreadsheet. */
public final class Csv {
    private Csv() {}

    /** Adds a number with three decimals. String.format would take seconds for a whole run on a Control Hub. */
    public static void number(StringBuilder b, double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) return;
        long thousandths = Math.round(Math.abs(value) * 1000);
        if (value < 0 && thousandths > 0) b.append('-');
        b.append(thousandths / 1000).append('.');
        long rest = thousandths % 1000;
        if (rest < 100) b.append('0');
        if (rest < 10) b.append('0');
        b.append(rest);
    }
}
