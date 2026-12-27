package io.github.rejatkrishnan.lodestar.benchmarks;

import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.FieldDrawing;
import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;

/** Draws the pictures for the analysis as SVG files, with nothing but text output. */
final class Charts {
    /** Each library keeps its color in every picture. Gray is for things that are neither. */
    static final String LODESTAR = "#257de0", PEDRO = "#f47230", ROAD_RUNNER = "#00b894", OTHER = "#8a8a8a";
    private static final String TEXT = "#191919", SECOND = "#666666", GRID = "#e8e8e8", AXIS = "#b8b8b8";
    private static final int WIDTH = 760;

    private final File folder;

    Charts(File folder) {
        this.folder = folder;
    }

    /** One line in a line chart. */
    static final class Line {
        final String name, color;
        final List<double[]> points;

        Line(String name, String color, List<double[]> points) {
            this.name = name;
            this.color = color;
            this.points = points;
        }
    }

    private static String f(String format, Object... values) {
        return String.format(java.util.Locale.US, format, values);
    }

    private static String safe(String s) {
        return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;");
    }

    private static String text(double x, double y, int size, String color, String anchor, boolean bold, String words) {
        return f("<text x=\"%.1f\" y=\"%.1f\" font-size=\"%d\" fill=\"%s\" text-anchor=\"%s\"%s>%s</text>%n",
                x, y, size, color, anchor, bold ? " font-weight=\"600\"" : "", safe(words));
    }

    /** The title, the line under it and the legend. Every picture says that it is a simulation. */
    private static String top(int height, String title, String about, String[] series, String[] colors) {
        StringBuilder s = new StringBuilder(f("<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 %d %d\" "
                + "width=\"%d\" height=\"%d\" font-family=\"Inter, Segoe UI, Helvetica, Arial, sans-serif\" role=\"img\" "
                + "aria-label=\"%s\">%n<rect width=\"%d\" height=\"%d\" fill=\"#ffffff\"/>%n",
                WIDTH, height, WIDTH, height, safe(title), WIDTH, height));
        s.append(text(20, 30, 17, TEXT, "start", true, title));
        s.append(text(20, 50, 13, SECOND, "start", false, about));
        double x = 20;
        for (int i = 0; i < series.length; i++) {
            s.append(f("<rect x=\"%.1f\" y=\"66\" width=\"12\" height=\"12\" rx=\"3\" fill=\"%s\"/>%n", x, colors[i]));
            s.append(text(x + 18, 76.5, 13, TEXT, "start", false, series[i]));
            x += 18 + 7.2 * series[i].length() + 26;
        }
        return s.toString();
    }

    private static String top(int height, String title, String about, Line[] lines) {
        String[] names = new String[lines.length], colors = new String[lines.length];
        for (int i = 0; i < names.length; i++) {
            names[i] = lines[i].name;
            colors[i] = lines[i].color;
        }
        return top(height, title, about, names, colors);
    }

    /** A step that gives about four round marks on an axis. */
    private static double step(double max) {
        double raw = max / 4, size = Math.pow(10, Math.floor(Math.log10(raw)));
        for (double m : new double[] {1, 2, 2.5, 5, 10}) if (raw <= m * size) return m * size;
        return 10 * size;
    }

    private static String mark(double v, double step) {
        return step >= 1 ? f("%.0f", v) : step * 10 == Math.rint(step * 10) ? f("%.1f", v) : f("%.2f", v);
    }

    private void save(String file, String svg) throws IOException {
        try (PrintWriter w = new PrintWriter(new File(folder, file), "UTF-8")) {
            w.print(svg);
        }
    }

    /** Bars lying down, in groups, with the number at the end of each. */
    void bars(String file, String title, String about, String[] groups, String[] series, String[] colors, double[][] values,
            String unit) throws IOException {
        int bar = 15, gap = 2, between = 22, left = 168, right = 84, y = 100;
        int height = y + groups.length * (series.length * (bar + gap) + between) + 34;
        double max = 0;
        for (double[] g : values) for (double v : g) max = Math.max(max, v);
        double step = step(max), scale = (WIDTH - left - right) / max;
        StringBuilder s = new StringBuilder(top(height, title, about, series, colors));
        double bottom = height - 40;
        for (double v = 0; v <= max * 1.0001; v += step) {
            double x = left + v * scale;
            s.append(f("<line x1=\"%.1f\" y1=\"%d\" x2=\"%.1f\" y2=\"%.1f\" stroke=\"%s\"/>%n",
                    x, y - 6, x, bottom, v == 0 ? AXIS : GRID));
            s.append(text(x, bottom + 17, 12, SECOND, "middle", false, mark(v, step)));
        }
        s.append(text(WIDTH - 20, bottom + 17, 12, SECOND, "end", false, unit));
        for (int g = 0; g < groups.length; g++) {
            double top = y + g * (series.length * (bar + gap) + between) + 4;
            s.append(text(left - 12, top + series.length * (bar + gap) / 2.0 + 4, 13, TEXT, "end", false, groups[g]));
            for (int i = 0; i < series.length; i++) {
                double w = Math.max(1, values[g][i] * scale), at = top + i * (bar + gap), r = Math.min(4, w);
                s.append(f("<path d=\"M%d %.1fh%.1fa%.1f %.1f 0 0 1 %.1f %.1fv%.1fa%.1f %.1f 0 0 1 -%.1f %.1fh-%.1fz\" fill=\"%s\"/>%n",
                        left, at, w - r, r, r, r, r, bar - 2 * r, r, r, r, r, w - r, colors[i]));
                s.append(text(left + w + 7, at + bar - 3, 12, TEXT, "start", false, f(max < 10 ? "%.2f" : "%.1f", values[g][i])));
            }
        }
        save(file, s + "</svg>\n");
    }

    /** Lines over a shared bottom axis. Both axes start at zero. */
    void lines(String file, String title, String about, String xName, String yName, double xMax, double yMax,
            Line... lines) throws IOException {
        int height = 400, left = 58, right = 28, topEdge = 108;
        double bottom = height - 54, xs = (WIDTH - left - right) / xMax, ys = (bottom - topEdge) / yMax;
        StringBuilder s = new StringBuilder(top(height, title, about, lines));
        double stepY = step(yMax), stepX = step(xMax);
        for (double v = 0; v <= yMax * 1.0001; v += stepY) {
            double y = bottom - v * ys;
            s.append(f("<line x1=\"%d\" y1=\"%.1f\" x2=\"%d\" y2=\"%.1f\" stroke=\"%s\"/>%n",
                    left, y, WIDTH - right, y, v == 0 ? AXIS : GRID));
            s.append(text(left - 8, y + 4, 12, SECOND, "end", false, mark(v, stepY)));
        }
        for (double v = 0; v <= xMax * 1.0001; v += stepX) {
            s.append(text(left + v * xs, bottom + 18, 12, SECOND, "middle", false, mark(v, stepX)));
        }
        s.append(text(left, topEdge - 12, 12, SECOND, "start", false, yName));
        s.append(text(WIDTH - right, bottom + 38, 12, SECOND, "end", false, xName));
        for (int i = lines.length - 1; i >= 0; i--) {
            StringBuilder d = new StringBuilder();
            for (double[] p : lines[i].points) {
                if (p[0] > xMax) break;
                d.append(f("%s%.1f %.1f", d.length() == 0 ? "M" : "L", left + p[0] * xs, bottom - Math.min(p[1], yMax) * ys));
            }
            s.append(f("<path d=\"%s\" fill=\"none\" stroke=\"%s\" stroke-width=\"2\" stroke-linejoin=\"round\" "
                    + "stroke-linecap=\"round\"/>%n", d, lines[i].color));
        }
        save(file, s + "</svg>\n");
    }

    /** The field from above, with where each robot really drove. */
    void map(String file, String title, String about, List<double[]> plan, Line... lines) throws IOException {
        // Shows the red half: x from audience (right) to far side, y from the red wall up to just past the middle.
        double x0 = -72, x1 = 72, y0 = -72, y1 = -3, scale = (WIDTH - 40) / (x1 - x0);
        int top = 96;
        int height = (int) (top + (y1 - y0) * scale + 24);
        StringBuilder s = new StringBuilder(top(height, title, about, lines));
        s.append(f("<clipPath id=\"f\"><rect x=\"20\" y=\"%d\" width=\"%d\" height=\"%.1f\"/></clipPath>%n<g clip-path=\"url(#f)\">%n",
                top, WIDTH - 40, (y1 - y0) * scale));
        s.append(f("<rect x=\"20\" y=\"%d\" width=\"%d\" height=\"%.1f\" fill=\"#f4f3f0\"/>%n", top, WIDTH - 40, (y1 - y0) * scale));
        for (double tile = -47.1; tile < 72; tile += 23.55) {
            double x = 20 + (tile - x0) * scale, y = top + (y1 - tile) * scale;
            s.append(f("<line x1=\"%.1f\" y1=\"%d\" x2=\"%.1f\" y2=\"%d\" stroke=\"#e4e2dc\"/>%n", x, top, x, height));
            s.append(f("<line x1=\"20\" y1=\"%.1f\" x2=\"%d\" y2=\"%.1f\" stroke=\"#e4e2dc\"/>%n", y, WIDTH - 20, y));
        }
        FieldDrawing drawing = new FieldDrawing();
        new Biobuzz().draw(drawing);
        for (FieldDrawing.Shape shape : drawing.shapes()) {
            double[] n = shape.numbers;
            double x = 20 + (n[0] - x0) * scale, y = top + (y1 - n[1]) * scale;
            String color = "red".equals(shape.color) ? "#c9544d" : "blue".equals(shape.color) ? "#6b8fb8"
                    : "yellow".equals(shape.color) ? "#d9ad3c" : "#8f8d86";
            if (shape.kind.equals("box")) {
                double w = Math.abs(n[2] - n[0]) * scale, h = Math.abs(n[3] - n[1]) * scale;
                s.append(f("<rect x=\"%.1f\" y=\"%.1f\" width=\"%.1f\" height=\"%.1f\" fill=\"%s\" fill-opacity=\"0.12\" "
                        + "stroke=\"%s\" stroke-opacity=\"0.6\"/>%n", 20 + (Math.min(n[0], n[2]) - x0) * scale,
                        top + (y1 - Math.max(n[1], n[3])) * scale, w, h, color, color));
            } else if (shape.kind.equals("line")) {
                s.append(f("<line x1=\"%.1f\" y1=\"%.1f\" x2=\"%.1f\" y2=\"%.1f\" stroke=\"%s\" stroke-width=\"2\"/>%n",
                        x, y, 20 + (n[2] - x0) * scale, top + (y1 - n[3]) * scale, color));
            } else if (shape.kind.equals("circle")) {
                s.append(f("<circle cx=\"%.1f\" cy=\"%.1f\" r=\"%.1f\" fill=\"%s\" fill-opacity=\"0.5\"/>%n", x, y, n[2] * scale, color));
            } else if (shape.kind.equals("shape")) {
                List<double[]> corners = new ArrayList<>();
                for (int i = 0; i < n.length; i += 2) corners.add(new double[] {n[i], n[i + 1]});
                s.append(f("<path d=\"%sZ\" fill=\"%s\" fill-opacity=\"0.5\"/>%n", trail(corners, x0, y1, scale, top), color));
            } else if (!shape.text.equals("LOADING")) {
                s.append(text(x, y, 11, SECOND, "middle", false, shape.text));
            }
        }
        s.append(text(20 + (-35.3 - x0) * scale, top + (y1 + 65) * scale, 11, SECOND, "middle", false, "LOADING ZONE"));
        s.append(f("<path d=\"%s\" fill=\"none\" stroke=\"%s\" stroke-width=\"1.5\" stroke-dasharray=\"6 4\"/>%n",
                trail(plan, x0, y1, scale, top), SECOND));
        for (int i = lines.length - 1; i >= 0; i--) {
            s.append(f("<path d=\"%s\" fill=\"none\" stroke=\"%s\" stroke-width=\"2\" stroke-linejoin=\"round\" stroke-linecap=\"round\"/>%n",
                    trail(lines[i].points, x0, y1, scale, top), lines[i].color));
        }
        save(file, s + "</g></svg>\n");
    }

    private static String trail(List<double[]> points, double x0, double y1, double scale, int top) {
        StringBuilder d = new StringBuilder();
        boolean lift = true;
        for (double[] p : points) {
            if (p == null) {
                lift = true;
                continue;
            }
            d.append(f("%s%.2f %.2f", lift ? "M" : "L", 20 + (p[0] - x0) * scale, top + (y1 - p[1]) * scale));
            lift = false;
        }
        return d.toString();
    }
}
