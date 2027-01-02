package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;

/**
 * Knows how the robot is really moving, and where it will be by the time the next command matters.
 *
 * <p>It does two jobs. First, it blends measured velocity with what the motor model expects, which
 * gives a clean velocity and also the leftover push that the model cannot explain: a dragging wheel, a
 * heavier robot, a tilted field. The follower cancels that push. Whenever the robot takes off, it also
 * finds out how much grip the floor has and how the robot's weight stands on its wheels. Second, it plays the commands already
 * sent to the motors forward in time, so the follower steers the robot from where it is about to be
 * and not from where it was when the sensors were read.
 *
 * <p>Inside, everything is about the point the robot turns around, because that is what the motor model
 * describes. What goes in and comes out is about the point that counts as the robot's position.
 */
public final class MotionObserver {
    private final DriveModel model;
    final Commands commands = new Commands();

    private double vx, vy, w; // of the point the robot turns around
    private double dx, dy, dw;
    private final AxisFilter fx = AxisFilter.forDriving(), fy, fw = AxisFilter.forTurning();
    private final RockFinder finder = new RockFinder();

    /** What becomes of the push of each wheel, and who learns that. */
    final WheelLoads loads;
    private final LoadFinder loadFinder;

    /** Who notices when one of the motors does nothing. */
    final MotorFinder motors;
    private final WheelLoads.Push push = new WheelLoads.Push(), earlier = new WheelLoads.Push(), later = new WheelLoads.Push();

    /** How far the robot leans back and to the right, see {@link WheelLoads#leans(double)}. */
    private double leanX, leanY;

    private double lastTime = Double.NaN;
    private final double[] accel = new double[3];

    /** How far off the last reading may have been in each direction, because nobody knows exactly when it was taken. */
    private final double[] blurs = new double[3];

    /** No command reaches the wheels in less than so many seconds. */
    private static final double SOONEST = 0.004;

    /** Looks ahead in steps of so many seconds at most. */
    private static final double STEP = 0.012;

    /** A guessed way is made of parts that take so many seconds. */
    private static final double PART = 0.05;

    private final FloorFinder floors;
    private final ShakeFinder shakes = new ShakeFinder();

    /** A robot speeds up when it moves across its push no faster than this, in in/s, and this share of its speed along the push. */
    private static final double ACROSS = 4, BENDS = 0.3;

    /** When it brakes with more than so many times the grip, all of its wheels slide. Where they push it then is hard to say. */
    private static final double SLIDES = 2;

    /**
     * A robot that loses so much speed, in in/s, while its wheels push ahead with more than this share of the grip has hit something.
     * It says nothing about the floor until it has stopped pushing hard for so many seconds.
     */
    private static final double LOST = 2, PUSHES = 0.3, HARD = 0.6, BLOCKED = 0.3;

    /** What it loses is a speed that the odometry has shown, on average over about so many seconds. */
    private static final double SHOWS = 0.03;

    private double fastest, shown, blockedFor, doubtful;

    /**
     * With plain wheels, pushes ahead and back only say something about the floor while the robot turns by less than so many radians per
     * second. In a bend, its tires also have to hold it to the side, and nobody knows how much of their grip that takes.
     */
    private static final double STRAIGHT = 0.3;

    /**
     * Its turns say something, too. On the usual floor only those on the spot do, so it must not drive faster than this, in in/s. On a
     * slippery one it is enough if holding it to the side takes less than this share of its grip.
     */
    private static final double SPOT = 5, HARDLY_BENDS = 0.3;

    /** Its tires slip when it slides to the outside of a bend by more than so many in/s, and so many more for each in/s that it drives. */
    private static final double OUTWARD = 3, OUTWARD_TOO = 0.06;

    /** What the robot does within so many seconds after something has hit it only comes from that. */
    private static final double SHOVES = 0.3;

    /** For so many seconds after it has touched a wall, its turns say nothing about the floor, and sliding to the side doesn't for longer. */
    private static final double TURNS_AGAIN = 0.3, SLIDES_AGAIN = 1;

    private double sinceWall = 1e9;

    /** Who notices when something pushes a robot with plain wheels to the side, and what it knew about the floor before that. */
    private final PushFinder aside;
    private final Memory beforeTurn = new Memory();

    /** False when the numbers of the robot are only a guess, see {@link PathFollower#goesByGuesses}. */
    boolean feelsFloor = true;
    private boolean seesSlides = true;

    /**
     * What shoves a robot looks like rocking at first, but rocking goes back and forth. So when two readings in a row are off to the same
     * side, by this many in/s more than the motors could have done, something shoved it. Real robots that only shook stayed well below
     * that.
     */
    private static final double SHOVED = 10;

    /** A reading comes up to so many seconds earlier or later than the clock says. So the robot looks faster or slower than it is. */
    private static final double CLOCK = 0.003;

    private double offX, offY, wasDone; // how far off the last reading was, and what the motors had done since the one before

    /** A robot that is slower than this for two readings in a row stands still, in in/s and rad/s. */
    private static final double STANDS = 1, STANDS_TURNED = 0.1;

    /** Nothing pushes a robot harder than with this share of its grip, and nothing turns it harder than with the second one. */
    private static final double PUSHED = 0.35, TURNED = 0.2;

    private boolean slow; // at the last reading

    /**
     * How hard something holds the robot, which is part of what seems to push it. A wall holds a robot that pushes against it. Unlike
     * other pushes, that ends as soon as the robot stops pushing.
     */
    double heldX, heldY;

    /**
     * No robot gets so many inches farther than its speed says, and so many more for each second in which nobody looked. Then somebody
     * has only corrected where it is.
     */
    private static final double JUMPS = 0.1, JOLTS = 10;

    private double seenX, seenY, seenW; // the last speed measured
    private double atX, atY; // where it was then, on the field, or NaN if nobody said
    private final BounceFinder bounces = new BounceFinder();
    private final Hits hits = new Hits();

    /** A robot with plain wheels that is so many in/s slower than it should be from one reading to the next has run into something. */
    private static final double AT_ONCE = 12;

    private double sinceHit = 1e9, sinceStopped = 1e9; // in seconds

    /** Predicted state, filled in by {@link #predict}. */
    public double px, py, pHeading, pvx, pvy, pw;

    /** How fast the robot will be when the next command reaches its wheels, in field directions, see {@link #foretell}. */
    double nextVx, nextVy, nextW;

    public MotionObserver(DriveModel model) {
        this(model, false);
    }

    private MotionObserver(DriveModel model, boolean tuning) {
        this.model = model;
        if (model.plain) fx.atOnce = AT_ONCE;
        fy = model.plain ? AxisFilter.forSliding() : AxisFilter.forDriving();
        loads = new WheelLoads(model);
        floors = new FloorFinder(loads, model.holds, tuning, model.plain);
        loadFinder = new LoadFinder(loads, model.plain);
        aside = new PushFinder(model);
        motors = new MotorFinder(model, this);
        feelsFloor = !(model.plain && tuning);
    }

    /** One that finds out how much the wheels hold on the floor where the robot is tuned. Before that, all other floors mean nothing. */
    public static MotionObserver whileTuning(DriveModel model) {
        return new MotionObserver(model.withHolds(1), true);
    }

    public void reset() {
        commands.forget();
        dx = dy = dw = 0;
        lastTime = Double.NaN;
    }

    /** Records motor powers sent at {@code time}. NaN stands for a motor that is off. */
    public void sent(double time, double[] wheelPowers, double batteryVolts) {
        commands.add(time, wheelPowers, batteryVolts);
        motors.sent(time, wheelPowers, batteryVolts);
    }

    /** Says that a motor was off since then, because its hub had no power. */
    void wasOff(int motor, double since) {
        commands.recall();
        commands.wasOff(motor, since);
        motors.wasOff(motor, since);
    }

    /** The newest command that has reached the wheels by {@code time}, or -1. */
    private int active(double time) {
        return commands.active(time, latency());
    }

    /** When a command reaches the wheels. */
    private double arrives(int command) {
        return commands.arrives(command, latency());
    }

    /** How many seconds a command takes to reach the wheels, as far as the robot has noticed by now. See {@link DriveModel#latency}. */
    double latency() {
        return Math.max(SOONEST, model.latency + loadFinder.late());
    }

    /** Works out what the motors do to the wheels after this command. */
    private void push(int command, double vx, double vy, double w, WheelLoads.Push out) {
        WheelSolver.push(model, commands.powers(command), commands.volts(command), vx, vy, w, loads.dead, out);
    }

    /**
     * Works out what the motors did to the wheels between two moments, on average. Most of the time a command reached them in between.
     *
     * @return false if none had reached them yet
     */
    private boolean push(double from, double to, WheelLoads.Push out) {
        int command = active(to);
        push(command, vx, vy, w, out);
        if (command < 0) return false;
        for (double since = arrives(command); since > from; ) {
            double before = --command < 0 ? from : Math.max(from, arrives(command));
            push(command, vx, vy, w, later);
            if (since > before) out.mix(later, (since - before) / (to - before)); // not if two of them came at the same time
            since = before;
        }
        return true;
    }

    /** Takes in a new velocity measurement, robot frame. */
    public void measure(double time, Twist measured) {
        measure(time, measured, null);
    }

    /** The same for a robot that knows where it was at that time. */
    public void measure(double time, Twist measured, Pose pose) {
        measure(time, measured, pose, 0);
    }

    /** @param blur by what share of itself that speed may be wrong, because nobody knows exactly when it was measured */
    void measure(double time, Twist measured, Pose pose, double blur) {
        if (time == lastTime) return; // the sensors had nothing new to say
        double measuredX = measured.vx - measured.omega * model.pivotLeft;
        double measuredY = measured.vy + measured.omega * model.pivotForward;
        double wasX = atX, wasY = atY;
        atX = pose == null ? Double.NaN : pose.x + pivotX(pose.heading);
        atY = pose == null ? Double.NaN : pose.y + pivotY(pose.heading);
        if (Double.isNaN(lastTime) || time - lastTime > 0.25 || time <= lastTime) {
            vx = measuredX;
            vy = measuredY;
            w = measured.omega;
            fx.reset(vx);
            fy.reset(vy);
            fw.reset(w);
            finder.reset(vx, vy);
            floors.reset(vx, vy, w);
            bounces.reset();
            loadFinder.reset(vx, vy, w);
            motors.reset(vx, vy);
            hits.reset();
            leanX = leanY = offX = offY = wasDone = heldX = heldY = 0;
            slow = false;
            seenX = vx;
            seenY = vy;
            seenW = w;
            lastTime = time;
            return;
        }
        double dt = time - lastTime;
        boolean driven = push(lastTime, time, push);
        push(lastTime - LoadFinder.SHIFT, time - LoadFinder.SHIFT, earlier);
        loads.act(push, leanX, leanY, loads.uneven, accel);
        shakes.listen(time, dt, push.asked[0] / model.maxAccelX, push.asked[1] / model.maxAccelY, push.asked[2] / model.maxAccelW);
        // The robot turns under its own velocity vector, so robot-frame velocity rotates the other way. But plain wheels take it along.
        double turn = model.plain ? 0 : -w * dt;
        double c = Math.cos(turn), s = Math.sin(turn);
        double rx = vx * c - vy * s, ry = vx * s + vy * c;
        blurs[0] = fx.blur = blur * rx;
        blurs[1] = fy.blur = blur * ry;
        blurs[2] = fw.blur = blur * w;
        hits.listen(measuredX - (seenX * c - seenY * s) - accel[0] * dt, measuredY - (seenX * s + seenY * c) - accel[1] * dt,
                measured.omega - seenW - accel[2] * dt, c, s, dt, model.maxAccelX * dt + 3 * Math.hypot(blurs[0], blurs[1]),
                model.maxAccelW * dt + 3 * Math.abs(blurs[2]));
        finder.listen(measuredX, measuredY, accel, c, s, dt, blurs);
        fx.rocks = finder.rate(0);
        fy.rocks = finder.rate(1);
        loadFinder.listen(measuredX, measuredY, measured.omega, push, earlier, leanX, leanY, c, s, dt, fx.rocks, fy.rocks, blurs,
                driven && blockedFor + doubtful == 0 && hits.since() >= SHOVES);
        motors.listen(lastTime, time, measuredX, measuredY, measured.omega, driven ? push : null, leanX, leanY, c, s, fx.rocks, fy.rocks,
                blurs);
        fx.speed = rx;
        fy.speed = ry;
        fx.update(measuredX, accel[0], dt);
        fy.update(measuredY, accel[1], dt);
        fw.update(measured.omega, accel[2], dt);
        sinceHit = fx.hit || fy.hit || fw.hit ? 0 : sinceHit + dt;
        sinceStopped = fx.hit && fx.off * Math.signum(rx) < -AT_ONCE ? 0 : sinceStopped + dt;
        if (model.plain) aside.slides(fy.speed, sinceHit, loads.floor, dt);
        if (wasShoved(dt)) loadFinder.reset(measuredX, measuredY, measured.omega);
        leanX = WheelLoads.leans(leanX, accel[0], dt);
        leanY = WheelLoads.leans(leanY, model.plain ? vx * w : accel[1], dt);
        seenX = measuredX;
        seenY = measuredY;
        seenW = measured.omega;
        double movedX = measuredX * dt, movedY = measuredY * dt;
        if (!Double.isNaN(atX + wasX)) { // that is more exact
            double ch = Math.cos(pose.heading), sh = Math.sin(pose.heading);
            double x = (atX - wasX) * ch + (atY - wasY) * sh, y = (atY - wasY) * ch - (atX - wasX) * sh;
            // It didn't move when a camera or its program only said that it is somewhere else.
            if (Math.hypot(x - movedX, y - movedY) < JUMPS + JOLTS * dt) {
                movedX = x;
                movedY = y;
            }
        }
        boolean thrownBack = bounces.listen(movedX, movedY, push.asked[0], push.asked[1], c, s, dt);
        if (model.plain) {
            aside.turns(fx.speed, fy.speed, movedY, measured.omega, dt);
            if (aside.begins()) floors.remember(beforeTurn);
            if (aside.isPushed()) { // whatever it has learned from this turn was wrong
                floors.goBackTo(beforeTurn);
                blocked();
            }
        }
        if (feelsFloor && (seesSlides || !model.plain)) feelTheFloor(measuredX, measuredY, measured.omega, thrownBack, c, s, dt);
        boolean stands = slow;
        slow = Math.hypot(measuredX, measuredY) < STANDS && Math.abs(measured.omega) < STANDS_TURNED;
        double mostX = mostPush(), mostY = PUSHED * model.maxAccelY;
        if (stands && slow) {
            // Something can hold it harder than that. Then it would seem to move.
            if (Math.abs(fx.push) > mostX) fx.speed = measuredX;
            if (Math.abs(fy.push) > mostY) fy.speed = measuredY;
            floors.reset(measuredX, measuredY, measured.omega);
        }
        fx.push = driven ? limit(fx.push, mostX) : 0;
        fy.push = driven && !model.plain ? limit(fy.push, mostY) : 0;
        fw.push = driven ? limit(fw.push, mostTurn()) : 0;
        holds(stands && slow, c, s);
        vx = fx.speed;
        vy = fy.speed;
        w = fw.speed;
        dx = fx.push;
        dy = fy.push;
        dw = fw.push;
        lastTime = time;
    }

    /**
     * Works out how hard something holds the robot. While it stands, all that seems to push it only does that. From then on it is no more
     * than the robot pushes against it.
     *
     * @param c cosine and
     * @param s sine of how far the robot turned the other way since the last reading
     */
    private void holds(boolean stands, double c, double s) {
        double x = stands ? fx.push : heldX * c - heldY * s, y = stands ? fy.push : heldX * s + heldY * c, held = Math.hypot(x, y);
        double against = -pushes(x, y) / Math.max(1e-9, held), stays = Math.max(0, Math.min(1, against / Math.max(1e-9, held)));
        heldX = stays * x;
        heldY = stays * y;
        fx.push += heldX - x;
        fy.push += heldY - y;
    }

    /** Keeps in mind what the robot has learned about itself and the floor, because its speeds may be wrong from now on. */
    void remember(Memory memory) {
        floors.remember(memory);
        loadFinder.remember(memory);
    }

    /** Forgets what it has learned about the floor since then. */
    void forgetFloor(Memory memory) {
        floors.goBackTo(memory);
    }

    /** They were wrong. So it forgets all it has learned since then, and goes on from the next speed. */
    void goBackTo(Memory memory) {
        floors.goBackTo(memory);
        loadFinder.goBackTo(memory);
        dx = dy = dw = 0;
        lastTime = Double.NaN;
    }

    /**
     * Says whether the odometry sees how the robot slides over the floor. The encoders of its drive wheels don't: when those spin, it seems
     * to be faster, not slower. If a robot with plain wheels is slower than it should be then, it isn't the floor, but maybe a dead motor.
     */
    void seesSlides(boolean really) {
        seesSlides = really;
    }

    boolean seesSlides() {
        return seesSlides;
    }

    /** Says that something may be in the way now, so that what the robot does for the next moment says nothing about the floor. */
    void blocked() {
        doubtful = BLOCKED;
    }

    /** Says that the robot touches a wall. For a while, it doesn't take it for ice then when something pushes its wheels aside. */
    void touchesWall() {
        blocked();
        sinceWall = 0;
    }

    /**
     * Whether something shoved the robot just now. Then it really is as fast as it seems. Without this it would take a tenth of a second
     * to believe that, and it would take what the shove did for something about its wheels.
     */
    private boolean wasShoved(double dt) {
        double x = offX + fx.off, y = offY + fy.off, off = Math.hypot(x, y), done = Math.hypot(accel[0], accel[1]) * dt;
        double seems = Math.abs(fx.speed * x + fy.speed * y) / off * CLOCK / dt;
        boolean shoved = offX * fx.off + offY * fy.off > 0 && off > SHOVED + wasDone + done + seems;
        if (shoved) fx.noRocking(x / off, y / off, fy);
        offX = fx.off;
        offY = fy.off;
        wasDone = done;
        return shoved;
    }

    /**
     * Learns how much grip this floor has. The robot should speed up and brake as quickly as on the floor where it was tuned. What is
     * missing is grip, and it will be missing for everything else that it does, too.
     */
    private void feelTheFloor(double measuredX, double measuredY, double turns, boolean thrownBack, double c, double s, double dt) {
        double x = accel[0], y = accel[1], use = this.push.use, push = Math.hypot(x, y) + 1e-9;
        double along = (x * fx.speed + y * fy.speed) / push, across = Math.abs(x * fy.speed - y * fx.speed) / push;
        double speed = Math.hypot(fx.speed, fy.speed);
        boolean speedsUp = along > 0 && across < ACROSS + BENDS * along && use > PUSHES;
        // When its wheels slip, a robot is slower than it was thought to be. It didn't lose that speed, it never had it.
        shown += Math.min(1, dt / SHOWS) * (Math.hypot(measuredX, measuredY) - shown);
        fastest = speedsUp ? Math.max(fastest, Math.min(speed, shown)) : 0;
        doubtful = Math.max(0, doubtful - dt);
        sinceWall += dt;
        if (fx.hit || fy.hit || speed < fastest - LOST) blockedFor = BLOCKED;
        else if (use < HARD) blockedFor = Math.max(0, blockedFor - dt);
        if (thrownBack) speed = 0;
        double gets = thrownBack ? 0 : moves(x / push, y / push);
        boolean learns = blockedFor + doubtful == 0 && (along > 0 || use < SLIDES) && !(model.plain && Math.abs(w) > STRAIGHT);
        if (model.plain) feelTheTurn(turns, thrownBack);
        floors.listen(measuredX, measuredY, this.push, x, y, leanX, leanY, c, s, dt, fx.rocks, fy.rocks, blurs, gets, speed, learns);
    }

    /** What a robot with plain wheels learns about the floor from how it turns, and from sliding to the outside of a bend. */
    private void feelTheTurn(double turns, boolean thrownBack) {
        double rolls = Math.abs(fx.speed), outward = -fy.speed * Math.signum(fx.speed * w);
        boolean bends = rolls * Math.abs(w) > HARDLY_BENDS * model.maxAccelY * loads.floor || loads.floor == 1 && rolls > SPOT;
        boolean quicker = push.asked[2] * w > 0, clear = doubtful == 0 && !thrownBack;
        boolean learns = clear && !fw.hit && !bends && sinceWall > TURNS_AGAIN && (quicker || push.use < SLIDES);
        // Four rubber wheels slide to the outside on any floor.
        boolean slips = !model.scrapes && rolls > SPOT && doubtful == 0 && sinceHit > SHOVES && sinceWall > SLIDES_AGAIN
                && outward > OUTWARD + OUTWARD_TOO * rolls;
        floors.turns(turns, push.asked[2], learns, slips);
    }

    /**
     * How fast the robot moves in some direction, going by its last reading alone. The filter takes some of that for rocking. A robot that
     * pushes against a wall doesn't rock, though, however it looks to the filter. So what counts is the slower one of the two.
     *
     * @param ux the direction as the robot sees it: ahead, and {@code uy} to its left. Together they are 1 long.
     */
    double moves(double ux, double uy) {
        double all = seenX * ux + seenY * uy, drives = all - fx.rockSpeed * ux - fy.rockSpeed * uy;
        return Math.abs(all) < Math.abs(drives) ? all : drives;
    }

    /** How fast its wheels would make the robot speed up in some direction, in in/s^2, if nothing was in the way and none slipped. */
    double pushes(double ux, double uy) {
        return push.asked[0] * ux + push.asked[1] * uy;
    }

    /** Seconds since something hit the robot, or since it hit something. */
    double sinceHit() {
        return sinceHit;
    }

    /** How many seconds ago something has taken away some of its speed ahead or backward all at once, as a wall does. */
    double sinceStopped() {
        return sinceStopped;
    }

    /** What pushes a robot with plain wheels to the side. */
    PushFinder aside() {
        return aside;
    }

    /** How fast the robot turns, going by its last reading alone, in radians per second. */
    double turns() {
        return seenW;
    }

    /** How fast its wheels would make the robot turn faster, in rad/s^2, if nothing was in the way and none slipped. */
    double pushesToTurn() {
        return push.asked[2];
    }

    /** How much grip this floor has, compared with the one the robot was tuned on. 1 means the same. */
    public double floor() {
        return loads.floor;
    }

    /** How firmly the robot should correct itself, compared with the usual. Less than 1 once it has shaken. */
    double calm() {
        return shakes.calm();
    }

    /** The same robot, with its weight standing on its wheels as it has learned by now. */
    public DriveModel learned() {
        return model.withWeight(loads.uneven[WheelLoads.TWIST], loads.uneven[WheelLoads.AHEAD], loads.uneven[WheelLoads.LEFT]);
    }

    /** Plays the commands in flight forward from {@code from} to {@code to}. */
    public void predict(Pose pose, double from, double to) {
        predict(pose, from, to, to, Double.NaN);
    }

    /** The same, but what pushes the robot besides its motors only does so until some moment. */
    void coast(Pose pose, double from, double to, double pushedUntil) {
        predict(pose, from, to, pushedUntil, Double.NaN);
    }

    /**
     * The way of the robot between two moments, going by what its motors did. Afterwards {@link #pvx}, {@link #pvy} and {@link #pw} say how
     * fast it should be at the end.
     */
    GuessedWay guess(Pose pose, double from, double to, double pushedUntil) {
        GuessedWay way = new GuessedWay(pose);
        commands.recall(); // the robot may have given up in the meantime
        int parts = (int) Math.max(1, Math.ceil((to - from) / PART));
        for (int i = 1; i <= parts; i++) {
            coast(pose, from, from + (to - from) * i / parts, pushedUntil);
            way.goesTo(new Pose(px, py, pHeading));
        }
        return way;
    }

    /**
     * Looks ahead for the next command, to the middle of the time that it works. As nobody knows that command yet, the robot does until
     * then what it was told last. The speeds when the next command takes over are noted, too, because from there on they depend on it.
     *
     * @param next when the next command reaches the wheels
     */
    void foretell(Pose pose, double from, double next, double middle) {
        predict(pose, from, middle, middle, next);
    }

    private void predict(Pose pose, double from, double to, double pushedUntil, double next) {
        pHeading = pose.heading;
        double c0 = Math.cos(pHeading), s0 = Math.sin(pHeading);
        px = pose.x + pivotX(pHeading) - fx.rock * c0 + fy.rock * s0;
        py = pose.y + pivotY(pHeading) - fx.rock * s0 - fy.rock * c0;
        pvx = vx;
        pvy = vy;
        pw = w;
        double t = from;
        double dx = this.dx, dy = this.dy, dw = this.dw, leanX = this.leanX, leanY = this.leanY;
        int command = active(from);
        while (to - t > 1e-6) {
            if (next - t < 1e-6) {
                double c = Math.cos(pHeading), s = Math.sin(pHeading);
                double ahead = pvx + pw * model.pivotLeft, left = pvy - pw * model.pivotForward;
                nextVx = ahead * c - left * s;
                nextVy = ahead * s + left * c;
                nextW = pw;
                next = Double.NaN;
            }
            // The motors do the same until the next command reaches them.
            while (command + 1 < commands.count() && arrives(command + 1) < t + 1e-4) command++;
            double until = next < to ? next : to;
            double left = (command + 1 < commands.count() ? Math.min(until, arrives(command + 1)) : until) - t;
            double dt = left / Math.ceil(left / STEP);
            if (t > pushedUntil) dx = dy = dw = 0;
            push(command, pvx, pvy, pw, later);
            loads.act(later, leanX, leanY, loads.uneven, accel);
            if (model.plain) accel[1] = pw * pvx; // it takes the speed along into the bend
            leanX = WheelLoads.leans(leanX, accel[0], dt);
            leanY = WheelLoads.leans(leanY, accel[1], dt);
            double mvx = pvx + (accel[0] + dx + pw * pvy) * dt / 2;
            double mvy = pvy + (accel[1] + dy - pw * pvx) * dt / 2;
            double mw = pw + (accel[2] + dw) * dt / 2;
            double h = pHeading + pw * dt / 2;
            double c = Math.cos(h), s = Math.sin(h);
            px += (mvx * c - mvy * s) * dt;
            py += (mvx * s + mvy * c) * dt;
            pHeading += mw * dt;
            double nvx = pvx + (accel[0] + dx + pw * pvy) * dt;
            double nvy = pvy + (accel[1] + dy - pw * pvx) * dt;
            pw += (accel[2] + dw) * dt;
            pvx = nvx;
            pvy = nvy;
            t += dt;
        }
        px -= pivotX(pHeading);
        py -= pivotY(pHeading);
        pvx += pw * model.pivotLeft;
        pvy -= pw * model.pivotForward;
    }

    /** What the motors take from the battery with these powers at the present speed. */
    double load(double[] wheelPowers, double batteryVolts) {
        return WheelSolver.load(model, wheelPowers, batteryVolts, vx, vy, w, loads.dead);
    }

    /** From the robot's position to the point it turns around, in field directions. */
    private double pivotX(double heading) {
        return model.pivotForward * Math.cos(heading) - model.pivotLeft * Math.sin(heading);
    }

    private double pivotY(double heading) {
        return model.pivotForward * Math.sin(heading) + model.pivotLeft * Math.cos(heading);
    }

    public Twist velocity() {
        return new Twist(vx + w * model.pivotLeft, vy - w * model.pivotForward, w);
    }

    public double disturbanceX() {
        return dx;
    }

    public double disturbanceY() {
        return dy;
    }

    public double disturbanceTurn() {
        return dw;
    }

    /** {@link #disturbanceX} is never more than this, in in/s^2. */
    double mostPush() {
        return PUSHED * (model.plain ? loads.floor : 1) * model.maxAccelX;
    }

    /** {@link #disturbanceTurn} is never more than this, in rad/s^2. */
    double mostTurn() {
        return TURNED * (model.plain ? loads.floor : 1) * model.maxAccelW;
    }

    private static double limit(double v, double max) {
        return v > max ? max : v < -max ? -max : v;
    }
}
