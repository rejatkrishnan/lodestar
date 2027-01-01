package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import java.util.Map;

/**
 * Servos that go to a place by themselves, and hold it there. For the same place of the mechanism, each of them needs its own position from 0 to 1,
 * because it may face the other way, or sit on its shaft a little turned.
 */
final class ServoPlaces {
    private final String[] names;
    private final double[] atNone, atAll; // where the mechanism is when this servo is at its position 0, and at 1
    private ServoIO[] servos = new ServoIO[0];

    ServoPlaces(String[] servoNames) {
        names = servoNames;
        atNone = new double[names.length];
        atAll = new double[names.length];
    }

    void connect(Devices from) {
        servos = DeviceSearch.all(names, from::servo).toArray(new ServoIO[0]);
    }

    int count() {
        return names.length;
    }

    String name(int servo) {
        return names[servo];
    }

    /** False as long as nobody has said or measured where these servos go. */
    boolean areKnown() {
        for (int i = 0; i < names.length; i++) if (atNone[i] == atAll[i]) return false;
        return true;
    }

    /** At the position 0 of this servo, the mechanism is at the first of these places, and at 1 at the second one. */
    void goes(int servo, double from, double to) {
        atNone[servo] = from;
        atAll[servo] = to;
    }

    /** The same when somebody has seen it at any two positions of this servo. */
    void goes(int servo, double position, double place, double otherPosition, double otherPlace) {
        double each = (otherPlace - place) / (otherPosition - position);
        goes(servo, place - position * each, place + (1 - position) * each);
    }

    /** The lowest place that all of them can reach. */
    double lowest() {
        double most = -Double.MAX_VALUE;
        for (int i = 0; i < names.length; i++) most = Math.max(most, Math.min(atNone[i], atAll[i]));
        return most;
    }

    double highest() {
        double least = Double.MAX_VALUE;
        for (int i = 0; i < names.length; i++) least = Math.min(least, Math.max(atNone[i], atAll[i]));
        return least;
    }

    /** How far the one with the smallest range moves the mechanism. */
    double range() {
        double least = Double.MAX_VALUE;
        for (int i = 0; i < names.length; i++) least = Math.min(least, Math.abs(atAll[i] - atNone[i]));
        return least;
    }

    /** All of them bring the mechanism there. */
    void bringTo(double place) {
        for (int i = 0; i < servos.length; i++) servos[i].setPosition(Math.max(0, Math.min(1, (place - atNone[i]) / (atAll[i] - atNone[i]))));
    }

    /** Only this one holds it, and all of the others are limp. */
    void only(int servo, double position) {
        servos[servo].setPosition(position); // first, so that it does not fall in between
        for (int i = 0; i < servos.length; i++) if (i != servo) servos[i].letGo();
    }

    // ---- For the tuning file ------------------------------------------------------------------------------------

    /** True if these numbers were measured with as many servos, and with servos of this kind. */
    boolean areIn(Map<String, Double> numbers) {
        return numbers.containsKey("from" + (names.length - 1)) && !numbers.containsKey("from" + names.length);
    }

    void read(Map<String, Double> numbers) {
        for (int i = 0; i < names.length; i++) goes(i, numbers.get("from" + i), numbers.get("to" + i));
    }

    void write(Map<String, Double> numbers) {
        for (int i = 0; i < names.length; i++) {
            numbers.put("from" + i, atNone[i]);
            numbers.put("to" + i, atAll[i]);
        }
    }
}
