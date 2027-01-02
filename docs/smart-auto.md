# The smart autonomous

A BIOBUZZ autonomous that plans for itself, for a robot that picks up and launches POLLEN (the small balls). It decides what is worth the
most, drives there around the HIVE and the FLOWERs, does it, and decides again. After a miss, a delay or a blocked way it changes the plan.
If a camera sees the HIVE, it launches on the side that is really up.

It is in [`SmartAuto.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autos/SmartAuto.java), as four programs: **SMART RED
audience side**, **SMART RED far side**, **SMART BLUE far side** and **SMART BLUE audience side**.

> It has only run in simulation so far. Do [the first robot test](first-test.md) and tune the drivetrain before you use it.

## Set it up

There is no autonomous to write.

1. **Take away the `//` in front of your intake and your launcher in `Robot.java`.** If you have a second roller, which pushes the balls into the
   flywheel, add that one, too. If the intake does that itself, the launcher stops while the robot collects. Then find the speed at which the balls
   go in, once, [in driver control](teleport.md#how-fast-the-launcher-turns).
2. **Say what only you know,** in `settings()` at the top of `SmartAuto.java`:

| Setting | What it is |
|---|---|
| `accuracy` | Share of launched balls that go in. Launch 20 and count |
| `gardenBalls` | 4, or 0 if your partner takes the POLLEN in the corner |
| `firstFlowerBalls`, `secondFlowerBalls` | 4 if your robot can take POLLEN from a FLOWER. Few intakes can |
| `gardenAlongTheWall` | `true` if the balls in the corner jam when all 4 come in side by side. Then the robot drives along the wall and takes one after the other, which costs 2 seconds |
| `launcherAtBack`, `intakeAtBack` | `true` when that mechanism is at the back |

3. **Add a camera if you have one.** It is one line in `Robot.java`, and the autonomous finds it by itself. [Which one, and where](#cameras).

Without an intake and a launcher in `Robot.java`, the robot drives everywhere and only waits where it would collect and launch. Try that
first. The length and the width in `size(...)` have to be right, because the robot leaves only 3 inches of room.

### If your robot works differently

Say in `Robot.java` how it collects and launches. [Teleport](teleport.md) in driver control uses the same:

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

    @Override public Command getReady(DoubleSupplier inchesToHive) {   // while it drives to the HIVE, and while it launches
        return launcher.trackDistance(inchesToHive);
    }

    @Override public Command launch(int balls) {    // finishes when they are gone
        return Commands.sequence(Commands.waitUntil(launcher::ready).timeout(1), feeder.in().timeout(0.35 * balls));
    }
}
```

If [a sensor counts the balls](teleport.md#count-them-with-a-sensor) in the robot, the plan uses the real number. If you count them in your own way,
override `held()`. `launchFrom()` says how far from the opening it launches. `Settings` has more numbers, such as `gardenSeconds` and `flowerSeconds`,
for how long it takes to pick up 4 balls. How long launching takes, the robot measures by itself. If `launch(4)` goes on for more than 10 seconds, the
robot stops it, because it seems to have no end. Does yours really take that long? Then say so with `secondsPerBall`. Near the end, it stops launching
as soon as it has to leave to park.

Something can end `launch` in the middle, for example when the HIVE tips. Is there a gate that has to be closed then? Close it
[with `finallyDo`](mechanisms.md#however-it-ends).

It launches from right in front of the opening, or from [the place that a driver has shown it](teleport.md#where-it-launches-from). It also points
[a launcher on a turret](teleport.md#a-launcher-on-a-turret) at the opening.

## Cameras

| What you have | What the robot does with it |
|---|---|
| No camera | Everything. It counts its balls to guess when the HIVE has tipped. After a miss it can be wrong, and then it launches into the opening that is down |
| **One webcam or Limelight that looks up at the HIVE** | It sees which opening is up, launches only there, and knows better where it is. **Begin with this one** |
| One webcam that is level | It sees other robots, and drives around them or waits. It doesn't see the HIVE's tags from where it launches |
| Two cameras | Both |
| One webcam with a wide-angle lens | Both, but each a little worse. Only simulated |

An ordinary webcam sees about 40 degrees from top to bottom. In front of the HIVE, the tags are 38 and 52 degrees above it, and the floor is
below it. So one ordinary camera can't look at both.

```java
webcam("Webcam 1");                                         // the HIVE. The robot finds out by itself where it sits
webcam("Webcam 2", CameraMount.at(7, 3, 9).pitchUp(-10));   // other robots, and in driver control also balls
```

A wide-angle lens has to see at least 70 degrees from top to bottom. Tilt it up by 20 degrees.

**Drive around in front of the HIVE once** before the first match, so that the robot [finds its new camera](cameras.md#it-finds-its-camera-by-itself).
An autonomous only uses one that the robot already knows. Otherwise there is nothing to switch on for either job. The program shows after INIT whether
a camera sees the HIVE, and whether one looks for robots.

### Seeing other robots

The robot looks at the floor in the picture, and finds things that stand on it and are taller than a ball.
[How to set up and check that camera](cameras.md#a-camera-that-sees-the-floor). **It cannot promise that you never collide.** It does not see:

- behind or beside the robot, unless there is a camera there too
- a robot behind the HIVE's frame or a FLOWER
- a robot that drives into yours
- well in the dark, or if a robot is both as gray and as smooth as the floor

A Limelight only sends what it has found in its pictures, so it can't do this. If you have a distance sensor instead of a camera, write a
`RobotWatcher` for it.

When the robot runs into something that it did not see, it looks for a way around that. By rule it also stays on its own side of the field.

## What it can score

| | Points |
|---|---|
| Each HIVE TIP | 20 |
| LEAVE and PARK | 3 + 5 |

The first tip takes 3 POLLEN, because the HIVE starts with 3 NECTAR in it. Every tip after that takes 8.

- With the 4 POLLEN it starts with and the 4 in the corner, a robot makes one tip: **28 points**. The other balls count for the next tip, which your
  partner may finish.
- With both FLOWERs it reaches 16 POLLEN, which is enough for two tips: **48 points**. That is the most to expect from one robot.
- A third tip needs 19 POLLEN that go in, so it needs your partner.

Humans put only NECTAR in the LOADING ZONE. A robot that cannot pick up NECTAR gains nothing by collecting there.

**Which side to start on:** the one where your HIVE begins with its opening **up**: audience side for red, far side for blue. From the other side
the robot first drives around the HIVE.

`partnerTipsAt` and `partnerTipChance` in the settings leave the first tip to your partner. Use them only for a partner that does it in almost every
match.

## Results in simulation

300 simulated matches for each line, started on the open side, with a robot of 18 by 18 inches that also takes POLLEN from both FLOWERs. The points
are this robot's tips, LEAVE and PARK, plus any tip its partner makes. 85% of the shots go in unless the table says otherwise. "Wrong side" is how
many balls the robot launched into an opening that was down. The time that a Control Hub takes to plan is not in it.

| Alone on its side | Points on average | Two tips | Wrong side, balls per match |
|---|---|---|---|
| No camera | 43.0 | 79% | 1.3 |
| One webcam, looks up at the HIVE | 45.6 | 88% | 0 |
| One webcam, wide-angle | 43.2 | 76% | 0 |
| Two webcams | 45.6 | 88% | 0 |
| No camera, 75% of the shots go in | 35.3 | 50% | 3.1 |
| One webcam at the HIVE, 75% | 40.2 | 61% | 0 |
| No camera, 60% | 26.7 | 5% | 1.9 |
| One webcam at the HIVE, 60% | 32.1 | 21% | 0 |
| One webcam at the HIVE, 95% | 47.8 | 99% | 0 |
| One webcam at the HIVE, and shoved every few seconds | 45.0 | 85% | 0 |

It parked in all of them. A robot that only collects in the corner made 25.8 points without a camera and 28.0 with one.

With another robot, "contacts" is how often this one drove into it in a match:

| The other robot | Cameras | Points on average | Parked | Contacts |
|---|---|---|---|---|
| Stands in the way | none | 42.7 | 100% | 3.2 |
| | HIVE | 45.6 | 100% | 2.7 |
| | HIVE and robots | 45.5 | 100% | 0.4 |
| | wide-angle | 42.9 | 98% | 0.4 |
| Tips the HIVE once, then parks | none | 45.8 | 100% | 2.4 |
| | HIVE | 47.1 | 100% | 2.1 |
| | HIVE and robots | 47.0 | 99% | 0.6 |
| | wide-angle | 44.9 | 100% | 0.5 |
| Drives through the whole area all the time | none | 41.8 | 99% | 2.6 |
| | HIVE | 45.0 | 98% | 2.3 |
| | HIVE and robots | 39.3 | 90% | 1.8 |
| | wide-angle | 35.2 | 93% | 1.6 |

So a camera for robots avoids 7 of 8 contacts with a partner that stands in the way, and 3 of 4 with one that tips the HIVE and then parks. With one
that never stops it helps little and costs points, because the robot keeps waiting: agree on who drives where instead. Accuracy still matters most.

These numbers compare choices. They are not a forecast for a real match: how balls bounce, how a real intake empties a FLOWER, and what a real camera
sees are not simulated. Repeat them with [`AutoTrial`](../lodestar/src/test/java/io/github/rejatkrishnan/lodestar/plan/AutoTrial.java).

## Use the same in your own programs

```java
Hives hives = Hives.of(robot);
Vec2 opening = hives.opening(alliance);                 // the one that is up now
boolean sure = hives.hasSeen(alliance);                 // a camera has seen it, and it isn't only a guess
hives.leans(alliance, !hives.audienceIsOpen(alliance)); // for a robot without a camera: a driver says that it has tipped

robot.drive.avoid(robot.traffic().soon(0.6));           // stay away from where the others will be in 0.6 seconds
```

Driver control goes on with what the autonomous knew about the HIVEs at its end.

## How it works

- `BiobuzzPlanner` plays out every sensible order of actions to the end of autonomous, with the chance of each number of balls going in, and takes
  the one worth the most points on average. It keeps time to park.
- `Hives` goes by the height of the tags: they hang about 14 inches higher on the side that is up. Four pictures in a row have to agree.
- [`findWayTo`](paths.md#let-the-robot-find-its-own-way) drives.
- `Traffic` remembers where robots were seen, and how they move.

Rules it follows: at most 4 balls held (G407), launches only into the opening that it believes is up (G417), stays on its side (G402), and stops
before autonomous ends (G403). Check the current Competition Manual and Team Updates before every event.
