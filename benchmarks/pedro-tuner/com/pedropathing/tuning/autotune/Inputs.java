package com.pedropathing.tuning.autotune;

/** Stand-in for Pedro Pathing's class. */
public class Inputs {
    public static class Field<T> {
        private T value;

        public Field<T> withDefault(T newValue) {
            value = newValue;
            return this;
        }

        public T get() {
            return value;
        }
    }

    public Field<Double> d(String name) {
        return new Field<>();
    }
}
