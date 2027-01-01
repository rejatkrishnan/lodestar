# Mechanisms and commands

Add a mechanism to `Robot.java` with one line, [tune it](tuning.md#mechanisms), and use it in every OpMode.

```java
public final Roller intake = add(new Roller("intake"));
public final Flywheel launcher = add(new Flywheel("launcher").shot(28, 2600).shot(60, 3300));
public final PositionMotor lift = add(PositionMotor.lift("lift"));
public final Positions claw = add(new Positions("claw").at("open", 0.20).at("closed", 0.55));
```

## What each one can do

**Roller**: an intake, belt or feeder. Motors, or continuous servos with `.servo()`.

```java
robot.intake.in()          robot.intake.out()          robot.intake.spin(0.5)          robot.intake.off()
```

**Flywheel**: a launcher that holds its speed, whatever the battery.

```java
robot.launcher.spin(2600)          // keep spinning at 2600 RPM
robot.launcher.spinUp(2600)        // the same, and finish once it is up to speed
robot.launcher.trackDistance(() -> robot.drive.distanceTo(Biobuzz.hive(alliance, true)))
robot.launcher.ready()             // is it at speed?
robot.launcher.off()               // it turns for a while after that
robot.launcher.brake()             // stop it quickly, and finish once it hardly turns
```

**Don't you know yet how fast it has to be?** Then leave out the `.shot(...)`. It begins with half of its top speed, and you correct it while you
launch. The [ready-made driver control](teleport.md#how-fast-the-launcher-turns) has that on the second gamepad. In your own, it looks like this:

```java
when(() -> gamepad2.dpad_up).onPress(() -> {
    robot.launcher.correct(50);             // 50 RPM faster from now on, for shots from about here. -50 is slower
    robot.saveNumbers(robot.launcher);      // the robot remembers that, also after it has been switched off
});
```

It corrects speeds that come from `.shot(...)` or `trackDistance(...)`, and not the number in `spin(2600)`.

The speed is that of the motor. If a gearbox or a belt turns the wheel faster or slower, or if an encoder sits on the wheel's own axle,
say how many ticks that encoder makes while the wheel turns once:

```java
new Flywheel("launcher").ticksPerTurn(8192)       // a REV Through Bore Encoder on the wheel's axle. Plug it into port 0 or 3
new Flywheel("launcher").ticksPerTurn(28 * 1.5)   // the motor's own encoder, and the motor turns 1.5 times while the wheel turns once
```

How fast the wheel can turn at most, it finds out by itself while it speeds up for the first time.

It notices a launch within a tenth of a second after the ball has left. So when you launch one ball at a time, wait 0.1
seconds after each before you ask `ready()` again.

**Don't all balls fly the same way?** The [page of the run](runs.md#if-your-balls-dont-all-fly-the-same-way) lists them all, and how fast the wheel
was when each one left.

What if something jams the wheel, or the battery is too weak for that speed? `spinUp` ends when the wheel has not come closer to
its speed for 2 seconds, so that your autonomous goes on. A jammed wheel gets all of the power for 3 seconds. After that
`robot.launcher.isBlocked()` is true, and the motor only pushes gently, so that it does not burn out.

**PositionMotor**: a lift, arm or turret. It moves smoothly, stops exactly and holds.

```java
robot.lift.to(18)                                    // inches. For arms and turrets, degrees
robot.lift.manual(() -> -gamepad2.left_stick_y)      // by hand, as fast as you push. It holds where you let go
robot.lift.homeAgainstStop(-0.3, 0)                  // go down gently to the stop and call that 0
robot.turret.follow(() -> robot.drive.directionTo(Biobuzz.hive(alliance, true)))   // keeps pointing at the HIVE while the robot drives
```

A turret that gets to its end waits there until it can go on from the other side. For launching, you don't need that line: the
[teleport](teleport.md#a-launcher-on-a-turret) and the [smart autonomous](smart-auto.md) turn a turret to the HIVE by themselves.

Too fast for you? `PositionMotor.lift("lift").speed(0.5)` makes it half as fast.

Do servos move it, and not motors? Add `.servo()`. [More about that](#moved-by-servos)

What if something is in its way? `to()` ends when it could not move on for 1.5 seconds, so that your autonomous goes on. Then
`robot.lift.isBlocked()` is true, and the motor only leans gently on what blocks it. When the way is free, it moves on by itself. The
next `to()` tries again with all of its power.

**Positions**: a servo with named places. Several servos can move together.

```java
robot.claw.to("closed")
```

Do two servos need different numbers for the same place, because they face each other? Then write one for each:

```java
new Positions("clawLeft", "clawRight").at("open", 0.20, 0.80).at("closed", 0.55, 0.45)
```

## Moved by servos

Servos can move an arm, a lift or a turret, too. There are two kinds of them:

| | A normal servo | A continuous servo |
|---|---|---|
| Your code tells it | where to go. It gets there by itself, and holds it | how fast to turn. By itself, it doesn't know where it is |
| In the robot configuration | Servo | Continuous Rotation Servo |
| In `Robot.java` | `.servo()` | `.servo()`, and an [encoder](#an-encoder-of-its-own) |

```java
public final PositionMotor arm = add(PositionMotor.arm("armLeft", "armRight").servo());                      // two normal ones
public final PositionMotor turret = add(PositionMotor.turret("turret").servo().encoder("turretEncoder"));    // a continuous one
```

[Tune it](tuning.md#with-servos) once, which takes about a minute. Then it moves as smoothly as with a motor, and you use it in the same way:
`to(45)`, `manual(...)`, `follow(...)`, `atGoal()`.

- **Do you know where a normal servo goes?** Then nobody has to tune it. `PositionMotor.arm("wrist").servo(-60, 240)` says that the wrist is at -60
  degrees when its servo is at 0, and at 240 degrees when it is at 1. Does the second of two servos face the other way? Then add `.opposed(1)`.
- **Of normal servos, Lodestar only knows what it has told them.** It can't notice when something holds the arm back.
- **They are limp until their first command,** if the robot has just been switched on. Then they go to where your program begins with the arm, as fast
  as they can. So put it there before you press INIT.
- **Does it only need a few places, like a claw or a gate?** Then `Positions` is easier.

We have tried this in simulation only, not on a real servo yet. So keep your hands away at the first tries.

## An encoder of its own

Mostly, the encoder sits in the motor. Does it sit on the axle of the arm instead? Or do continuous servos move the arm? Then say its name:

```java
public final PositionMotor arm = add(PositionMotor.arm("arm").encoder("armEncoder"));
```

| The encoder | Plug it into | In the robot configuration |
|---|---|---|
| counts ticks, like a REV Through Bore Encoder | the encoder port of a motor port that is free, 0 or 3 if you can | a motor with this name, at that port |
| says with its voltage how it is turned, like the fourth wire of an Axon servo | an analog port | an Analog Input with this name |

**Take one with a voltage if you can choose,** above all for servos:

- It knows where the arm is as soon as the robot is switched on, wherever somebody has turned it.
- When its cable comes loose, Lodestar notices that at once. And when it makes contact again, the arm goes on by itself, at the right place.
- It should turn no more than about 5 times a second. Does it turn more than once on the way from one end of the arm to the other? Then several places
  look the same to it, and Lodestar takes the one closest to where the arm was last, or to where your programs begin with it. Could it just as well be
  another one, the Driver Station says so at INIT.

## Sensors

A switch, a break beam or a distance sensor is one line in `Robot.java`, too. The name is the one from the robot configuration:

```java
public final Sensor beam = add(new Sensor("beam"));             // sees something, or nothing
public final Sensor front = add(new Sensor("front").near(3));   // a distance sensor: it sees what is no further away than 3 inches
```

`robot.beam.sees()` is true while something is there, and `robot.front.inches()` says how far away it is. Some things to do with that:

```java
robot.intake.in().until(robot.beam::sees).timeout(3)            // stops the intake as soon as the ball is in
when(robot.beam::sees).onPress(() -> robot.buzz(1));            // tells the driver
robot.lift.homeAt(robot.bottom, -0.3, 0)                        // goes down gently until a switch sees the lift, and calls that 0
```

- **It takes** whatever the robot configuration calls a digital device or a touch sensor, and distance sensors such as the REV Color Sensor V3 and the
  REV 2m Distance Sensor.
- **Does it say the opposite?** Some beams say yes for as long as nothing breaks them. Then add `.reversed()`.
- **Does it see your balls?** Say so, and the robot counts them, stops when it is full, and knows how many it has to launch.
  [Where to put it, and what to write](teleport.md#count-them-with-a-sensor)
- **Each sensor has a tile on the [dashboard](dashboard.md)** that shows what it sees. `near` is a slider there. In the
  [simulator](dashboard.md#the-simulator), nobody can hold a hand in front of it, so the tile has a button for that: **Cover**.
- **It costs no time.** A hub sends what is at its digital ports together with all of the encoders. A distance sensor takes some milliseconds each
  time, so it is only read 20 times a second while your code asks, and otherwise twice.
- **A loose cable does no harm** to `homeAt`: if the switch never sees the lift, that finds its place at its end, as with `homeAgainstStop`.

We have tried this with pretended sensors on FIRST's own hub software, but not on a real robot yet. So look at the dashboard first, and hold something
in front of each sensor.

## One roller for both

Does the same roller pick up the balls and push them into the launcher? Then each new ball flies away at once if the launcher still turns. So stop
that before the roller runs. After `off()`, a heavy wheel goes on turning for seconds, but `brake()` stops it about as quickly as it has started:

```java
robot.launcher.brake().then(robot.intake.in())
```

[Driver control for BIOBUZZ](teleport.md) and the [smart autonomous](smart-auto.md) do that by themselves.

## From autonomous to driver control

Driver control knows where autonomous has left the lift, the arm and the turret, even if they sank in between or somebody moved them. It
only has to start within 3 minutes.

An autonomous always begins with them where the tuning or `startsAt(...)` says. If one of them is still up from the last run, the Driver
Station says so at INIT.

## When a cable comes off

Lodestar compares what each encoder says with what the motor does, and with the current that the motor draws. So it notices a loose
cable, mostly within a second. The Driver Station and the [page of the run](runs.md) name it, and the robot goes on as well as it can:

| What is wrong | What happens |
|---|---|
| The encoder of a flywheel does not count | The wheel goes on at about the right speed. In our simulations it was 6% off on average, so shots go a little too short or too far. |
| The encoder of a lift, an arm or a turret with motors does not count | It goes on by what it knows about its motor. If it has been tuned, it still stops close to its goals, usually within half an inch or 3 degrees. That gets worse with every move. When it could be a tenth of its range off, only the stick moves it from then on, and your autonomous goes on without it. |
| The encoder of one with continuous servos does not count | It stops within a moment, and only the stick moves it from then on. When the encoder counts again, it goes on by itself, or stays where a driver has left it. If the encoder counts ticks, nobody knows exactly how far it has moved meanwhile. The Driver Station says how far off it may be. |
| An encoder counts the wrong way | Lodestar turns it around, and everything works as usual. The Driver Station says what to change in `Robot.java`. |
| The motor itself gets no power | It cannot move, but the commands end after about 2 seconds, and your autonomous goes on. |
| One of two motors that turn the same mechanism gets no power | The other one goes on alone, only weaker. The Driver Station names the one that does nothing. |

## When a hub fails

An Expansion Hub hangs on two cables. The thick one brings its power, and the thin one its orders from the Control Hub. When a hit loosens
one of them for a moment, everything that is plugged into this hub stops. If it was the power, the hub then counts from zero again. A lift
that is up would think that it is down, and drive into its upper end.

Lodestar notices that. Once the hub is back, it tells every motor and every servo again what they should do, and your program goes on. The
Driver Station says which hub it was and which cable to check, and so does the [page of the run](runs.md).

| Plugged into that hub | What happens |
|---|---|
| Servos and rollers | They go on within 0.15 seconds after the hub is back. |
| A flywheel | It keeps turning by itself, and is ready again within about 0.2 seconds after the hub is back. |
| A lift, an arm or a turret | Lodestar works out [how far it has dropped or rolled on](how-it-works.md#mechanisms). If that is not certain, it comes close to its ends slowly, and the Driver Station says how far off it may be and what to do. Mostly that is: **send it to 0 once, and Lodestar knows its place again.** |
| Drive motors or odometry | The robot brakes, and drives on once the hub is back. It may be a few inches off. [How it finds its way](how-it-works.md#where-am-i) |

What you can do:

- Plug the four drive motors and the Pinpoint or the OTOS into the Control Hub. It runs your program, so it needs no thin cable for that.
- Hold the plugs of both cables with a zip tie or tape, at both ends.
- Give an Expansion Hub a second thin cable. Each hub has two ports for them, and when one cable comes loose, the other one is enough. That
  is [a tip from FIRST](https://ftc-docs.firstinspires.org/tech_tips/tech-tips/tech-tip-hub-tips/tech-tip-hub-tips.html).
- Run **Lodestar 5: Tune Mechanisms**. It measures weight and friction, so a lift then knows best how far it has dropped.

## Commands

A command is something the robot does. Build big ones out of small ones:

```java
sequence(a, b, c)            // one after another
together(a, b)               // at the same time, until all are done
race(a, b)                   // at the same time, until the first is done
a.with(b)                    // b runs for as long as a does
a.then(b)                    // a, then b
waitSeconds(0.5)             // or waitSeconds(() -> delay)
waitUntil(robot.launcher::ready).timeout(1.5)
either(() -> robot.hasPollen(), launch(), park())
run(() -> count++)           // any code that returns right away
a.timeout(2)   a.until(() -> sensor.isPressed())   a.onlyIf(...)   a.after(0.3)   a.repeatedly()
a.finallyDo(() -> ...)       // code that runs when a ends, however that happens
```

Give every `waitUntil` a `timeout`, so that a broken sensor cannot stop your autonomous.

**Two commands never fight over a motor.** Starting a command stops the one that was using the same mechanism.

**Nothing waits.** Commands run a little on every loop, so the robot keeps steering while the lift moves. Never use `sleep`
or a `while` loop in one. The robot would stay on its path, but no other command could begin or end meanwhile. The Driver Station names a
command that does that.

**Asking again changes nothing.** If you start a command that does the same as the one that is running, that one simply goes on. So your code may
ask for the same thing in every loop, for example for as long as a button is held.

### However it ends

A driver can take over in the middle of a command, and then the rest of it never happens. In `sequence(open, launch, close)`, the gate would stay
open. So put whatever has to be in its place afterwards into `finallyDo`:

```java
gate.to("open").then(intake.in().timeout(1.5)).finallyDo(() -> gate.set("closed"))
```

Its code has to return right away. Every mechanism can be told something without a command: `gate.set("closed")`, `intake.set(0)`,
`launcher.set(0)` or `lift.aim(0)`.

## Buttons

```java
when(() -> gamepad1.right_bumper).whileHeld(robot.intake.in());
when(() -> gamepad1.a).onPress(robot.claw.to("closed")).onRelease(robot.claw.to("open"));
when(() -> gamepad1.b).toggle(robot.launcher.spin(2600));
when(() -> robot.launcher.ready()).onPress(() -> robot.buzz(1));          // any condition works. The driver's gamepad buzzes once
```

This is for `LodestarTeleOp`. In an OpMode of your own, [write `if (gamepad1.right_bumper) ...`](own-opmodes.md#driver-control) as always.

## Choose something before START

Your partner is a different team in every match. So let the drivers choose what depends on it, such as how long to wait, with the
gamepad between INIT and START:

```java
private double delay;

@Override
protected void beforeStart(Telemetry telemetry) {
    if (gamepad1.dpadUpWasPressed()) delay++;
    if (gamepad1.dpadDownWasPressed() && delay > 0) delay--;
    telemetry.addData("Wait before driving, in seconds (dpad up, down)", delay);
}

@Override
protected Command plan() {
    return sequence(waitSeconds(() -> delay), robot.drive.follow(toLaunch), launch());
}
```

`plan()` runs at INIT, before anyone has chosen. So write `() -> delay`, which looks it up when its turn comes. For a yes or no it is
`robot.drive.follow(toPark).onlyIf(() -> parks)`.

## Actions of your own

Put them in `Robot.java`, so that every OpMode can use them:

```java
/** Waits for the launcher, then feeds everything into it. */
public Command launch() {
    return Commands.sequence(
            Commands.waitUntil(launcher::ready).timeout(1.2),
            intake.in().timeout(0.8));
}
```

## A mechanism of your own

```java
public class Hopper extends Mechanism {
    private ServoIO gate;

    public Hopper() { super("hopper"); }

    @Override protected void connect(Devices devices) { gate = devices.servo("gate"); }

    public Command release() {
        return Commands.sequence(
                Commands.run(() -> gate.setPosition(0.7)),
                Commands.waitSeconds(0.3),
                Commands.run(() -> gate.setPosition(0.2))).needs(this).named("release");
    }
}
```

Then `public final Hopper hopper = add(new Hopper());`. Override `update(dt)` for work on every loop, `panel(...)` for
buttons and sliders on the dashboard, and `status()` for a line on the Driver Station. When something is wrong with your mechanism, let
`problem()` return a sentence that says what to check, and `null` otherwise. The drivers see it for as long as you return it.
`resume(seconds)` is called when driver control starts, so that it can go on from where autonomous has left it. With `check(console)`, it gets its
part in the [check before a match](check.md#your-own-mechanisms).

For something that goes on for as long as the command runs, there is `whileRunning(...)`:

```java
/** Blows until somebody ends it. */
public Command blow(double power) {
    return whileRunning("blow", () -> fan.setPower(power), () -> fan.setPower(0)).doing(power);
}
```

`doing(power)` says what sets this command apart from others with the same label. So if your code asks for `blow(0.5)` in every loop, Lodestar
sees that the fan is doing that already, and lets it go on. Without it, the fan would stop and start each time.

You can also skip all of this and use the [normal FTC classes in your OpMode](own-opmodes.md#your-own-motors-servos-and-sensors). Lodestar does
not mind.

## Loop speed

Lodestar reads each hub once per loop and only writes to a motor when its power has changed. A flywheel that holds its speed does even that only now
and then. Cameras work on their own threads. To keep it fast:

- Read color, distance and other I2C sensors only when you need them. Each read costs 2 to 7 ms. A [`Sensor`](#sensors) in `Robot.java` sees to that
  by itself.
- Put your own Driver Station lines in `show(telemetry)`. It runs ten times a second, not on every loop.
- Watch **Loops** on the dashboard.
