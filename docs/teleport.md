# Teleport: one button to collect, one to launch

In driver control, two buttons do most of the work:

- **Hold the right bumper,** and the robot drives over the balls that its webcam sees, until 4 are in. Without a webcam, you drive and only the
  intake runs.
- **Press X,** and the robot drives by itself to where it can launch soonest, gets the launcher up to speed on the way, and launches. It picks the
  opening of the HIVE that is up. When the last ball is gone, the gamepad gives one long buzz, and the robot is yours again.

It is all in [`DriverControl.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriverControl.java) already, as **Drive RED** and
**Drive BLUE**.

> It has only run in simulation so far. Do [the first robot test](first-test.md) and tune the drivetrain before you use it, and try every
> button at home before a match.

## The buttons

| Button | What the robot does |
|---|---|
| **Hold the right bumper** | [Collects balls](#picking-up-balls) until 4 are in |
| **Hold the right trigger** | Collects and launches, again and again, and parks at the end |
| **X** | **Safe:** drives to the opening that is up, and launches. It stops for other robots that its camera sees, or goes around them |
| **B** | **Aggressive:** the same at full speed, and it pushes other robots aside |
| **A** | Drives back to where you pressed X or B, for the next balls |
| **Left trigger** | [The last thing in a match](#the-end-of-a-match): launches the balls that it has, and parks in the LOADING ZONE |
| **Hold Y** | You drive, and the robot always points at the opening that is up |
| **D-pad left or right** | "The opening on your left (or right) is up now." You need this if no camera sees the HIVE |
| **Hold D-pad up for a second** | "Launch from here from now on" |
| **Hold BACK for a second** | "You are in the corner at my left hand" |
| **D-pad up or down, on the second gamepad** | "The balls fall short" or "They fly too far." The launcher turns 50 RPM faster or slower from now on |

**A stick always wins.** Move one, and you drive.

While you drive by hand, the robot [slows down right before the HIVE's frame and the FLOWERs](paths.md#driver-control), so that nobody rams them by
mistake.

Do you want it to come back by itself? Then write `when(() -> gamepad1.x).onPress(teleport.safe().then(teleport.back()));`

## Set it up

1. **`Robot.java` needs your intake and your launcher.** Take away the `//` in front of their lines, and put your names in. If a second roller
   pushes the balls into the flywheel, add that one, too. Without a launcher, the robot only drives to the place.
2. **Measure your robot** for `size(length, width)`, with everything that sticks out.
3. **Find the speed of your launcher.** Press X and look where the balls go. The second driver presses up or down on the D-pad until they go in.
4. **Do you want it to pick up balls by itself, too?** Then give it [a webcam that sees the floor](#picking-up-balls).

That is all. The robot remembers the speed, also after it has been switched off, and the [smart autonomous](smart-auto.md) launches with it, too.

### How fast the launcher turns

Without any number in `Robot.java`, the robot begins with half of the launcher's top speed. That is only a guess, and the Driver Station says so
until somebody has corrected it. The robot launches from 27.5 inches away from the opening.

If you already know a distance and a speed that go in, write them down as `.shot(inches, rpm)`, one or more. The inches are from the middle of the
HIVE's opening to the middle of the robot. Then the robot launches from as far away as the nearest one says. The D-pad corrects these, too.

Whatever was changed last counts: change a speed in `Robot.java`, and the robot forgets the correction. All speeds are also on the
[dashboard](dashboard.md#change-numbers-while-the-robot-runs).

After a launch, the launcher keeps turning, so that the next one can begin sooner. If you don't want that, put `robot.launcher.off()` on a button.

**Does the same roller pick up the balls and push them into the launcher?** Then each new ball would fly away at once. So the launcher of such a robot
stops while it [picks up balls by itself](#picking-up-balls), and you don't have to do anything for that. On a button of your own, that is
[one line more](mechanisms.md#one-roller-for-both).

### A launcher on a turret

Add the turret to `Robot.java`, and tune it with "Lodestar 5: Tune Mechanisms":

```java
public final PositionMotor turret = add(PositionMotor.turret("turret"));   // 0 degrees is straight ahead
```

Is it a servo that turns it? Then write `PositionMotor.turret("turret").servo()`. [What a continuous servo needs](mechanisms.md#moved-by-servos)

On its way to the HIVE, the robot already turns it to where it has to point at the launch place. While the robot launches, the turret stays on the
opening, also if somebody pushes the robot. The robot itself turns to the HIVE, too, so that the turret only has to do the rest. We have also tried to
leave all of the turning to the turret, but in our simulation that didn't bring one more ball.

### Where it launches from

The robot launches from wherever it is soonest: right in front of the opening, or up to 30 degrees further around it. It is always as far away from
the opening, and points at its middle. So try your shots from the side, too. Do they only go in from the front? Then write this into `Robot.java`:

```java
game(new Biobuzz().launchesAround(0));   // degrees
```

**Do you have a place of your own? Show it to the robot.** Drive to a place from which your shots go in, and hold up on the D-pad for a second. The
gamepad buzzes twice. The robot works out the same place at the other opening and for the other alliance, and still knows it after it has been
switched off. From then on, it launches exactly from there. Only if another robot stands in the way, it goes further around.

Or write it into `Robot.java`, as you would stand for red at the opening on the side of the audience:

```java
game(new Biobuzz().launchesFrom(44, -12.75, 180));   // x, y, and where the front points
```

Both together? The one that came last counts. With `.launchesAround(30)` behind it, the robot may launch from up to 30 degrees further around that
place, too. The [smart autonomous](smart-auto.md) always launches from the place itself.

### If your robot works differently

Say in `Robot.java` what it does with the balls. This one has a gate in front of its flywheel:

```java
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.season.BiobuzzRobot;
import java.util.function.DoubleSupplier;

public class Robot extends LodestarRobot implements BiobuzzRobot {
    // ... your mechanisms, as always

    @Override public Command collect() {            // runs until it is stopped
        return intake.in();
    }

    @Override public Command getReady(DoubleSupplier inchesToHive) {   // while the robot drives there, and while it launches
        return launcher.trackDistance(inchesToHive);
    }

    @Override public Command launch(int balls) {    // the robot stands still by then
        return Commands.sequence(
                Commands.waitUntil(launcher::ready).timeout(1),
                gate.to("open"),
                intake.in().timeout(0.4 * balls))
                .finallyDo(() -> gate.set("closed"));   // also when you take over in the middle
    }
}
```

If [a sensor counts your balls](#count-them-with-a-sensor), the robot knows how many it has to launch, and takes the rest to the other opening when
the HIVE tips. Do you count them in your own way? Then override `held()`. If your robot can take the large balls, too, override `takesNectar()`, so
that it returns `true`.

Is the launcher on a turret? Then `getReady` can also have a second number, `DoubleSupplier degreesToHive`. It says how far the opening is to the
left of the robot's front, and `turret.follow(degreesToHive)` points at it.

You may use the intake until the robot arrives. It only takes the mechanisms of `launch` when it begins to launch.

## Which opening is up?

- **With a camera that looks up at the HIVE,** the robot sees it. [One webcam, tilted up by 40 degrees](smart-auto.md#cameras), is enough.
- **Without one, you tell it** with the D-pad when a HIVE tips, as you see it from where you stand. A match begins with the opening at your right hand
  up, for red and for blue. The robot also remembers what the autonomous knew.

Balls may only go into the opening that is up (rule G417):

- **Does the HIVE tip while the robot is on its way?** Then it turns to the other side.
- **Does it tip while the robot launches?** Then it stops at once. If you have [a sensor that counts your balls](#count-them-with-a-sensor), it takes
  the rest to the other opening. Without one, press the button again if some are left.
- **Does the camera see only at the launch place that this opening is down?** Then the robot goes on to the other one by itself.

The Driver Station always shows what the robot believes.

## Picking up balls

Let go of the sticks and **hold the right bumper**. The robot drives over the balls that its webcam sees, intake first, and around the HIVE, the
FLOWERs and other robots. If it sees no ball, it goes where it hasn't looked for a while. Once 4 are in, the gamepad gives a long buzz. With 2 or 3 it
does that, too, if the next one is far away. Now press X.

![In the simulator, while the driver only holds the right trigger: the robot drives over four balls that its webcam sees, goes to its launch place, launches them, and gets the next four](images/collect.gif)

- **Let go of the button,** and it stops. **Push a stick,** and you drive. The intake goes on until you let go of the button.
- **Balls in a corner, beside a FLOWER, or beside one that it must not take** get into one side of its intake, if the robot can't aim at them.
- **It only takes what it may:** no more than 4 (rule G407), and no NECTAR of the other alliance (G408). If it has 4 already, the gamepad buzzes
  once instead. Has it miscounted? Then press again within 3 seconds, and it gets one more.
- **It keeps count when you let go of the button,** also in the middle of a launch. And if your intake is a `Roller`, balls that you push out again
  with it don't count any more.
- **Hold the right trigger,** and it does everything: 4 balls, launch, the next 4.
- **If the webcam fails,** for example because its cable is loose, the gamepad buzzes once, and you drive. With the right trigger, the robot first
  launches what it has.

You need two lines in `Robot.java`. The webcam is the same that [safe mode](#safe-or-aggressive) uses:

```java
webcam("Webcam 2", CameraMount.at(7, 3, 9).pitchUp(-10));   // at the front, 9 inches high, and it looks a little down
intakeWidth(12);                                            // so many inches wide is the opening that balls go into
```

Say a little less for the intake than too much. Is it at the back? Then write `intakeWidth(12, 180)`, and let the webcam look there, too, with
`.yawLeft(180)`.

**Does the roller of your intake sit further back?** The robot goes on until its front edge is 1.5 inches past a ball. That is enough for a roller
right behind that edge, and for all that reach further out. Otherwise, tell it where the roller is: switch the robot off, and push a small ball
straight into the intake until the roller touches it. How many inches is the middle of the ball behind the front edge of the robot now? For 1 inch,
write `intakeReaches(-1)`. In simulated matches, a robot with such a roller launched 45 balls with this line, and 42 without it.

A number above 0 is for an intake that touches the ball in front of the robot, for example one with long flaps. With `intakeReaches(1.5)`, the robot
also picks up balls in places where it can't go itself, such as right beside a FLOWER.

**Before a match,** look at the camera's picture on the Driver Station: [each ball that it knows has a green circle](cameras.md#see-what-it-sees).

### What it doesn't know

- **It counts the balls that it drives over.** It misses one that the webcam has never seen, such as one right in front of the robot, or behind
  another ball. Your intake may also lose one, and then the robot thinks that it has one more than it really has. Press the button twice, and it gets
  another one. [One sensor](#count-them-with-a-sensor) counts better.
- **Build your robot so that no more than 4 fit in,** or [count them with a sensor](#count-them-with-a-sensor). Without that, a robot with more room
  took a fifth one in about every 6th round of the simulated matches. If that happens again and again, it may count as on purpose. Then G407 costs
  a major foul and a yellow card.
- **It only sees robots in front of the webcam.** Watch the others, and push a stick when one comes from the side.
- **Nobody has tried it with a real webcam on a real robot yet.** In simulated matches with the right trigger held for all two minutes, a robot
  launched 47 balls when it was alone on the field, and 28 among three other robots. How balls roll there, and how well an intake works,
  are guesses. So count your own.
- **Among others it touches the HIVE or a FLOWER now and then,** slowly as a rule. In the simulation, that was in every 7th match. Rule G417 gives a
  warning for it. A major foul and a yellow card are for ramming the HIVE at high speed, several times in a short time, or again after a warning. A
  robot that bumps the frame by accident while it picks up POLLEN is the rule's own example of what doesn't count as that.

**Try it on your laptop:** in the [simulator](dashboard.md#the-simulator), the button **Balls** puts 28 of them on the field.

### Count them with a sensor

A webcam loses sight of the balls right in front of the robot, so about 1 of 8 gets in without being counted. A break beam right behind the intake
sees each of them. That is one line in `Robot.java`, and the robot stops after the fourth ball, with or without a webcam:

```java
public final Sensor beam = add(new Sensor("beam").countsBalls());   // each ball passes it on its way in
```

We simulated 64 matches each with a robot that has room for 9 balls:

| | More than 4 balls in it | Launched per match |
|---|---|---|
| No sensor | in 18% of the rounds | 46 |
| One at the place of the fourth ball: `.atBall(4)` | in 11% | 48 |
| The same, and the intake is a `Roller` | in 0.7% | 48 |
| One that each ball passes: `.countsBalls()` | in 4% | 48 |
| The same, and the intake is a `Roller` | in 0.2% | 48 |

The last one is the best, because the robot can turn a `Roller` around by itself. Once it has four, the intake stops, and then it turns around for a
moment, while the robot is already on its way to the HIVE. So a fifth ball that has got in with the fourth one is out again at once, and one that only
touches the intake gets pushed away. It does that after you have let go of the button, too. Heavy rollers, that need longer to stop, do it as well.

- **Put it a little above or below the middle of the balls.** When two of them touch, there is a gap between them there, but none in the middle.
- **Try it at home.** Hold the right bumper, push in some balls by hand, and look at the Driver Station. "Balls: 3 in the robot" has to count each of
  them once. The balls have holes. If the beam shines through one and counts a ball twice, move it a little.
- **A distance sensor is too slow for `.countsBalls()`,** because it only measures 10 to 30 times a second. But it can look at the place where the
  fourth ball lies: `.near(2).atBall(4)`. With one sensor for each place, `.atBall(1)` to `.atBall(4)`, the robot always knows how many it has.
- **Does the sensor fail in the middle of a match?** After three balls that it hasn't seen, the robot goes by its webcam again, and the Driver Station
  says which sensor it is. It also notices one that sees something all the time, because a hit has moved it.
- **Do you pick up balls with a button of your own?** Stop there, too: `robot.intake.in().until(() -> robot.ballsInside().size() >= 4)`.

Like everything about picking up balls, this has only been simulated so far. [More about sensors](mechanisms.md#sensors)

## Safe or aggressive?

**Safe (X).** When another robot is in the way, yours goes around it, or stops in front of it and waits. The gamepad buzzes twice then. If somebody
stands on your launch place, it launches from beside that one, as far from the opening as always. If somebody pushes it away, it doesn't push back.

This needs a camera that sees the floor in front of the robot, a second one besides the one for the HIVE. It is the same that
[sees the balls](#picking-up-balls).

- **It looks where it will drive next.** So it turns on the way, although it could go straight. It goes slowly over floor that the camera saw a few
  seconds ago, and where no camera has looked for longer, it stops and looks first.
- **That takes time:** in simulation 4.1 seconds for a drive among three parked robots, instead of 2.5, and 5.1 when they drive around. A second
  webcam that looks back, or one with a wide-angle lens, saves about 0.5 seconds of that.
- **Without a camera,** it drives at half speed everywhere, and only notices another robot when it runs into it. Then it goes around that one.
- **It is no promise.** With three robots parked on the field, almost every second simulated drive ran into one of them without safe mode. In safe
  mode, 6 of 1,200 did. But when the others drove around, too, it was every 14th. Most of them came in from the side, where the camera doesn't look: a
  webcam only sees about 53 degrees from left to right. [What else a camera can't see](smart-auto.md#seeing-other-robots)
- **Try it on your laptop first.** In the [simulator](dashboard.md#the-simulator), the button **Other robots** puts three of them on the field.

**Aggressive (B).** Full speed, whoever is in the way. The rules allow normal contact, and here is where they end:

- **It never pins anybody.** Whoever holds a robot in its place for more than 3 seconds gets a major foul (G421). Yours lets go after 2 seconds and
  goes around, or back. If that robot stands on your launch place, yours launches from beside it.
- **It never rams the HIVE** or a FLOWER (G417). It drives around them, or through underneath the HIVE.
- **Damage is on you.** Ramming that breaks or tips another robot can cost a major foul and a yellow card (G419, G420). Use it to push through, not
  to hit.

Both modes are for driver control only. In an autonomous, a robot must not disturb the other alliance (G402).

## The end of a match

**When the gamepad buzzes four times, pull the left trigger.** The robot launches the balls that it has, and then parks in the LOADING ZONE.

In the last 30 seconds, it works out all the time how long that will take. It buzzes about 3 seconds before the last moment.

- **Do you hold the right trigger?** Then just keep holding it. The robot sees by itself when the time for another round is over.
- **It launches the last balls on its way home,** from where it gets home soonest.
- **Is the time too short for both?** Then it does what brings more points: three balls or more are worth more than parking. If it can't be home in
  time any more, it launches as many as it still can.
- **Does somebody keep it from its launch place?** Then it turns around in time, and parks.
- **Does somebody stand in the LOADING ZONE already?** Then it takes the other half, or a place at the edge. A part of the robot inside is enough.
- **It has to know that there are balls in it.** Without a webcam or a sensor that counts them, it launches if the intake has run since the last time.

Do you only want to park? Then write `teleport.park()` instead of `teleport.finish()`.

The robot counts the 2 minutes from START. The clock on the field is the one that counts. After 0:00, no robot may move any more (rule G404), so
whatever it still does with the left or the right trigger ends then. Press STOP all the same. In practice, press the trigger again to go on.

## Get quicker

After a practice, open [the page of the run](runs.md). Under **Rounds**, it shows for each round how many seconds went into picking up balls, driving
to the launch place, and launching. Without a laptop, press INIT again: the Driver Station says how long they took on average. Begin with whatever
takes the longest:

- **Picking up balls:** go where several of them lie close together. As soon as the last ball is in, press the button. The intake may still run until
  the robot is there.
- **Driving there:** do you see that nobody is in the way? Then press B instead of X. The robot drives at full speed then, and doesn't stop to look.
  Have you shown it a place of your own? With [`launchesAround(30)`](#where-it-launches-from) its ways are shorter.
- **Launching:** the launcher should have its speed by the time the robot is there. [Tune it](tuning.md#flywheel) for that, and look at its chart on
  the same page. Each ball gets 0.35 seconds. If your robot needs less, [write your own `launch`](#if-your-robot-works-differently).

## It has to know where it is

After an autonomous it does. Driver control goes on from there. Before a practice without one, **put the robot into the corner at your left hand, its
back against your wall and its left side against the other one, and hold BACK for a second.** With a camera that looks up at the HIVE, it is enough
that it sees the HIVE once. Only a new camera needs [a few seconds of driving around](cameras.md#it-finds-its-camera-by-itself) first.

As long as the robot doesn't know its place, it only follows the sticks. The other buttons make the gamepad buzz once, and nothing else happens. The
first line on the Driver Station says so, already before START: **THE ROBOT DOESN'T KNOW WHERE IT IS**. Has somebody carried the robot since the last
program? Then it may think that it is outside of the field, and says that instead. Either way, put it into the corner and hold BACK.

After a hard match, a [wall](paths.md#take-the-exact-place-from-a-wall) or a [camera](cameras.md) makes the place exact again.

## What the gamepad says

| Buzzes | |
|---|---|
| Once, long | The robot is full, all balls are launched, or it is there. Your turn |
| Once | It can't do that. The Driver Station says why |
| Twice | Another robot is in the way, or the new launch place is saved |
| Three times | The odometry has failed. The sticks still work |
| Four times | Time for the [left trigger](#the-end-of-a-match) |

In your own programs, `robot.buzz(2)` and `robot.longBuzz()` do that.

## In your own driver control

```java
private Teleport teleport;

@Override protected void bindings() {
    teleport = new Teleport(robot, alliance);
    when(() -> gamepad1.right_bumper).whileHeld(teleport.collect());
    when(() -> gamepad1.right_trigger > 0.5).whileHeld(teleport.cycles());   // collects and launches, again and again
    when(() -> gamepad1.x).onPress(teleport.safe());
    when(() -> gamepad1.b).onPress(teleport.aggressive());
    when(() -> gamepad1.a).onPress(teleport.back());
    when(() -> gamepad1.left_trigger > 0.5).onPress(teleport.finish());      // launches what is left, and parks
}

@Override protected void show(Telemetry telemetry) {
    telemetry.addLine(teleport.status());
}
```

| | |
|---|---|
| `new Teleport(robot, alliance).onlyDrives()` | It only drives there, and you launch with a button of your own |
| `teleport.leftIsUp()`, `teleport.rightIsUp()` | A driver says which opening is up, as seen from where the drivers stand |
| `teleport.launchFaster()`, `teleport.launchSlower()` | 50 RPM each. The robot remembers it |
| `teleport.launchPlace()`, `teleport.opening()` | The place right in front of the opening that is up, or the one that you have shown, and the middle of that opening |
| `teleport.park()` | It only parks, and the gamepad buzzes when it is time for that |
| `teleport.secondsLeft()`, `teleport.isTimeToFinish()`, `teleport.isTimeToPark()` | For a light or a sound of your own |
| `robot.ballsInside()`, `robot.seenBalls()` | The balls in the robot, and those that it knows of on the floor |
| `robot.drive.findWayTo(...).safe()`, `.aggressive()` | The two modes for any other place on the field |
| `robot.drive.overBalls(...)` | Drives over balls [in a program of your own](paths.md#drive-over-balls) |
| `robot.drive.secondsTo(place)` | How long the drive to a place would take from here |

In [an OpMode of your own](own-opmodes.md), use `robot.run(teleport.safe())` when a button is pressed.
