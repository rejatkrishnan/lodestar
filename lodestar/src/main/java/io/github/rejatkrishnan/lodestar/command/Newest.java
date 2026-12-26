package io.github.rejatkrishnan.lodestar.command;

/**
 * Code that a command asks on every loop, such as a condition, or the place that a turret should look at.
 *
 * <p>A program may ask for the same command in every loop, see {@link Command#doing}. Then the first one goes on, but the code of a later one
 * may know better, because it may use a number that has just been worked out. So the first one takes over the newest code. Two pieces of code
 * are the same if they come from the same place in the program.
 */
public final class Newest<T> {
    private T code;

    public Newest(T code) {
        this.code = code;
    }

    /** The newest code. */
    public T get() {
        return code;
    }

    /** Takes over the code of another one that {@link #equals} this one. */
    @SuppressWarnings("unchecked")
    void take(Newest<?> newer) {
        code = (T) newer.code;
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof Newest && ((Newest<?>) other).code.getClass() == code.getClass();
    }

    @Override
    public int hashCode() {
        return code.getClass().hashCode();
    }
}
