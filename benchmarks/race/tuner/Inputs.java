package org.firstinspires.ftc.teamcode.race.tuner;

/** Takes the place of Pedro Pathing's class with the same name, which asks on a web page. Here every answer is the usual one. */
class Inputs {
    static class Field<T> {
        private T value;

        Field<T> withDefault(T usual) {
            value = usual;
            return this;
        }

        T get() {
            return value;
        }
    }

    Field<Double> d(String name) {
        return new Field<>();
    }
}
