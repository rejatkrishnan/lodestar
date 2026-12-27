package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Shapes that make up a picture of the field. Everything is in inches from the center of the field. */
public final class FieldDrawing {
    /** One shape. {@code kind} is "box", "line", "circle", "shape" or "text". */
    public static final class Shape {
        public final String kind, color, text;
        public final double[] numbers;

        private Shape(String kind, String color, String text, double... numbers) {
            this.kind = kind;
            this.color = color;
            this.text = text;
            this.numbers = numbers;
        }
    }

    private final List<Shape> shapes = new ArrayList<>();

    /** A rectangle between two corners. Colors are "red", "blue", "yellow", "white" or "gray". */
    public FieldDrawing box(String color, double x0, double y0, double x1, double y1) {
        shapes.add(new Shape("box", color, "", x0, y0, x1, y1));
        return this;
    }

    public FieldDrawing line(String color, double x0, double y0, double x1, double y1) {
        shapes.add(new Shape("line", color, "", x0, y0, x1, y1));
        return this;
    }

    public FieldDrawing circle(String color, double x, double y, double radius) {
        shapes.add(new Shape("circle", color, "", x, y, radius));
        return this;
    }

    /** Something with any number of corners: x and y of the first one, then of the next one, and so on. */
    public FieldDrawing shape(String color, double... corners) {
        shapes.add(new Shape("shape", color, "", corners));
        return this;
    }

    /** Something that stands on the field, as it is on the robot's map. */
    public FieldDrawing obstacle(String color, Obstacle o) {
        if (o.radius > 0) return circle(color, o.x, o.y, o.radius);
        Vec2[] corners = o.corners();
        double[] numbers = new double[2 * corners.length];
        for (int i = 0; i < corners.length; i++) {
            numbers[2 * i] = corners[i].x;
            numbers[2 * i + 1] = corners[i].y;
        }
        return shape(color, numbers);
    }

    public FieldDrawing text(String color, double x, double y, String text) {
        shapes.add(new Shape("text", color, text, x, y));
        return this;
    }

    public List<Shape> shapes() {
        return Collections.unmodifiableList(shapes);
    }
}
