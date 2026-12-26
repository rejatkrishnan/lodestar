package io.github.rejatkrishnan.lodestar;

/**
 * Two threads hand the robot to each other. One is the program's own, and it runs the robot's loops. When it is busy with something else for
 * a while, for example because the team's code sleeps, a second one runs them until the first one is back.
 *
 * <p>Whoever reads the sensors or moves the robot holds the robot's lock meanwhile. But commands are the team's code, which may sleep, too, so
 * the program doesn't hold the lock while it runs them. Instead it gives a sign before and after each of them. In the team's code, the second
 * thread waits for {@link #PATIENCE} after the last sign. In between, Lodestar's own code runs, which may be in the middle of something, but
 * never takes long. So there it waits for {@link #MUCH_PATIENCE}, and that is over only if something has gone wrong.
 */
final class Relay {
    /** After so many seconds without a sign of the program, the robot goes on without it. The first one is about as long as two loops. */
    private static final double PATIENCE = 0.02, MUCH_PATIENCE = 0.25;

    private final Object lock;
    private volatile int signs; // how many the program has given
    private volatile boolean inOurs; // the program runs Lodestar's own code
    private volatile boolean alone; // the second thread has the robot

    // Only for the second thread: the last sign that it knows of, and when it saw that for the first time.
    private int seen = -1;
    private double seenAt;

    /** @param lock of the robot */
    Relay(Object lock) {
        this.lock = lock;
    }

    /** True while the program runs Lodestar's own code. */
    boolean isInOurs() {
        return inOurs;
    }

    /**
     * The program is there and goes on with Lodestar's own code. This comes back once nobody else does anything with the robot. Only the
     * program's own thread calls this.
     *
     * @return true if the robot has gone on without the program until now
     */
    boolean comesBack() {
        inOurs = true;
        signs++;
        if (!alone) return false;
        synchronized (lock) { // when the second thread has ended its loop
            alone = false;
        }
        return true;
    }

    /** The program is there and goes on with the team's code, or with Lodestar's own one. */
    void goesOn(boolean inOursAgain) {
        signs++; // first, because a sign counts from the moment in which the second thread sees it
        inOurs = inOursAgain;
    }

    /** For the second thread: for how many seconds the program has been gone, or 0 if it may be back in a moment. */
    double goneFor(double now) {
        if (seen != signs) {
            seen = signs;
            seenAt = now;
        }
        return now - seenAt < (inOurs ? MUCH_PATIENCE : PATIENCE) ? 0 : now - seenAt;
    }

    /**
     * For the second thread, once it holds the lock: takes the robot over. Whatever the program does next, one of the two sees it. Either the
     * program sees here that it is not alone, or this sees the program's sign.
     *
     * @return false if the program is there again
     */
    boolean takesOver() {
        boolean before = alone;
        alone = true;
        if (seen == signs) return true;
        alone = before;
        return false;
    }
}
