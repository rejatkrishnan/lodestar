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
robot.intake.in()          robot.intake.out()          robot.intake.spin(0.5)
```

**Flywheel**: a launcher that holds its speed, whatever the battery.

```java
robot.launcher.spin(2600)          // keep spinning at 2600 RPM
robot.launcher.spinUp(2600)        // the same, and finish once it is up to speed
robot.launcher.trackDistance(() -> robot.drive.distanceTo(Biobuzz.hive(alliance, true)))
robot.launcher.ready()             // is it at speed?
robot.launcher.off()
```

It notices a launch about a twentieth of a second after the ball has left. So when you launch one ball at a time, wait 0.15
seconds after each before you ask `ready()` again.

**PositionMotor**: a lift, arm or turret. It moves smoothly, stops exactly and holds.

```java
robot.lift.to(18)                                    // inches. For arms and turrets, degrees
robot.turret.follow(() -> angleToTheHive())          // keep following something that moves
robot.lift.manual(() -> -gamepad2.left_stick_y)      // by hand, as fast as you push. It holds where you let go
robot.lift.homeAgainstStop(-0.3, 0)                  // go down gently to the stop and call that 0
```

**Positions**: a servo with named places. Several servos can move together.

```java
robot.claw.to("closed")
```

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
```

Give every `waitUntil` a `timeout`, so that a broken sensor cannot stop your autonomous.

**Two commands never fight over a motor.** Starting a command stops the one that was using the same mechanism.

**Nothing waits.** Commands run a little on every loop, so the robot keeps steering while the lift moves. Never use `sleep`
or a `while` loop in one.

## Buttons

```java
when(() -> gamepad1.right_bumper).whileHeld(robot.intake.in());
when(() -> gamepad1.a).onPress(robot.claw.to("closed")).onRelease(robot.claw.to("open"));
when(() -> gamepad1.b).toggle(robot.launcher.spin(2600));
when(() -> robot.launcher.ready()).onPress(() -> gamepad1.rumble(200));   // any condition works
```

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
buttons and sliders on the dashboard, and `status()` for a line on the Driver Station.

You can also skip all of this and use the normal FTC classes in your OpMode. Lodestar does not mind.

## Loop speed

Lodestar reads each hub once per loop and only writes to a motor when its power has changed. Cameras work on
their own threads. To keep it fast:

- Read color, distance and other I2C sensors only when you need them. Each read costs 2 to 7 ms.
- Put your own Driver Station lines in `show(telemetry)`. It runs ten times a second, not on every loop.
- Watch **Loops** on the dashboard.
