# The smart autonomous

A BIOBUZZ autonomous that plans for itself, for a robot that picks up and launches POLLEN (the small balls). It decides
what is worth the most, finds a way there around the HIVE, the FLOWERs and other robots, does it, and decides again.
After a miss, a delay or a blocked way it changes the plan.

It is in [`SmartAuto.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autos/SmartAuto.java), as four
programs: **SMART RED audience side**, **SMART RED far side**, **SMART BLUE far side** and **SMART BLUE audience side**.

> It has only run in simulation so far. Do [the first robot test](first-test.md) and tune the drivetrain before you use it.

## What it can score

| | Points |
|---|---|
| Each HIVE TIP | 20 |
| LEAVE and PARK | 3 + 5 |

The first tip takes 3 POLLEN, because the HIVE starts with 3 NECTAR in it. Every tip after that takes 8. A robot that
cannot pick up NECTAR reaches 16 POLLEN by itself: 4 preloaded, 4 in the GARDEN and 4 in each of two FLOWERs. That is
enough for two tips, so **48 points is the most to expect from one robot**. A third tip needs 19 POLLEN that go in, so it
needs your partner.

Humans put only NECTAR in the LOADING ZONE. A robot that cannot pick up NECTAR gains nothing by collecting there.

## Set it up

### 1. Fill in three mechanisms

Until you do, the robot drives the whole route and only waits where it should collect and launch. Try that first.

```java
public Command collect() {                          // runs until it is stopped
    return robot.intake.in();
}

public Command getReady(DoubleSupplier inchesToHive) {   // while driving to the HIVE
    return robot.launcher.trackDistance(inchesToHive);
}

public Command launch(int balls) {                  // finishes when they are gone
    return sequence(
            waitUntil(robot.launcher::ready).timeout(0.8),
            robot.feeder.in().timeout(0.35 * balls));
}
```

If the robot has a sensor that counts its balls, also override `held()`. The plan then uses the real number.

[`ExampleSmartAuto.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/examples/ExampleSmartAuto.java) is a
finished one. Watch it in the [simulator](dashboard.md#the-simulator) as "Example smart auto".

### 2. Set the numbers

They are in `settings(...)`. The plan is only as good as these.

| Setting | What it is |
|---|---|
| `accuracy` | Share of launched balls that go in. Launch 20 and count |
| `launchFrom` | Inches from the HIVE's opening to the middle of the robot when it launches |
| `secondsPerBall`, `aimSeconds` | Time for each ball, and before the first one |
| `gardenSeconds`, `flowerSeconds` | Time to take 4 balls once the robot is there |
| `launcherAtBack`, `intakeAtBack` | `true` when that mechanism is at the back |
| `gardenBalls`, `firstFlowerBalls`, `secondFlowerBalls` | Set to 0 what the robot cannot pick up, or what your partner takes |
| `parkBesidePartner` | Parks in the other half of the LOADING ZONE. Agree on it |
| `seesHive` | `true` when a camera reads the HIVE's tags from the launching spots |
| `margin` | Inches to stay away from everything on the way |

Give the robot's real length and width with `size(...)` in `Robot.java`. Routes are checked against them.

### 3. At the field

Press INIT and wait for **Routes ready** before START. The Driver Station then shows what the robot is doing and why.

## Which side to start on

Start on the side where your HIVE begins with its opening **up**: audience side for red, far side for blue. From the
other side the robot first drives around the HIVE, which takes about 3 seconds longer and leaves less time at the end.

`partnerTipsAt` and `partnerTipChance` leave the first tip to your partner. Use them only for a partner that does it in
almost every match. In simulation, a partner that failed cost about 14 points with a HIVE camera, and nearly all tips
without one.

## Seeing other robots

```java
robotWatcher("Webcam 1", CameraMount.at(7, 0, 9).pitchUp(-8), 70);   // the last number: degrees it sees across
```

The camera looks at the floor and finds things that stand on it and are taller than a ball. Routes then go around them,
or the robot waits, or it does something else first.

**It cannot promise that you never collide.** It does not see:

- behind or beside the robot, unless there is a camera there too
- a robot behind the HIVE frame or a FLOWER
- a robot that drives into yours
- well in bad light, or when a robot has the same color as the floor

When the robot runs into something that it did not see, it remembers the place and goes around it. By rule and by plan it
also stays in its own half of the field.

**One camera does one job.** AprilTags need a camera tilted up about 40 degrees. Seeing robots needs one that is nearly
level. In simulation (below), a tag camera was worth about 2 points. A robot camera cut contacts with a parked robot to
about a quarter, for 0 to 2 points less, because the robot goes around and waits more. It did not help with a partner
that never stops moving: contacts stayed about the same and it cost 4 points. Agree on who drives where instead.

## Results in simulation

100 simulated matches for each line, started on the open side. The points are this robot's tips, LEAVE and PARK, plus any
tip its partner makes. 85% of the shots go in unless the table says otherwise. Planning takes 0.25 seconds each time.

| Match | Camera | Points on average | Two tips | Parked | Contacts each match |
|---|---|---|---|---|---|
| Alone | none | 44.2 | 89% | 100% | 0 |
| Alone | HIVE tags | 46.2 | 91% | 100% | 0 |
| Alone, 60% of shots go in | none | 26.8 | 2% | 100% | 0 |
| Alone, 75% | none | 37.6 | 64% | 100% | 0 |
| Alone, 60% of shots go in | HIVE tags | 29.8 | 10% | 99% | 0 |
| Alone, 75% | HIVE tags | 41.0 | 65% | 100% | 0 |
| Alone, 95% | HIVE tags | 47.6 | 98% | 100% | 0 |
| Shoved every few seconds | HIVE tags | 44.9 | 85% | 98% | not counted |
| A robot stands in the way | none | 44.2 | 89% | 100% | 2.9 |
| A robot stands in the way | robots | 42.3 | 82% | 90% | 0.7 |
| Partner tips once, then parks | none | 47.2 | 96% | 100% | 3.0 |
| Partner tips once, then parks | robots | 47.2 | 96% | 99% | 0.8 |
| Partner drives through the whole area all the time | none | 40.1 | 72% | 86% | 2.5 |
| Partner drives through the whole area all the time | robots | 36.0 | 56% | 70% | 2.3 |

The two lines without a camera at 60% and 75% are from a slightly smaller robot, which made no difference at 85%.

Accuracy matters most. Going from 75% to 85% is worth more than any camera.

These numbers compare choices. They are not a forecast for a real match: how balls bounce, how a real intake empties a
FLOWER, and what a real camera sees are not simulated. Repeat them with
[`AutoTrial`](../lodestar/src/test/java/io/github/rejatkrishnan/lodestar/plan/AutoTrial.java).

## How it works

- `BiobuzzPlanner` plays out every sensible order of actions to the end of autonomous, with the chance of each number of
  balls going in, and takes the one worth the most points on average. It keeps time to park.
- `RouteFinder` searches a grid of the field for the shortest way, smooths it into curves, checks the robot's whole
  outline against every obstacle, and picks the fastest by simulating the speed along each one.
- `Traffic` remembers where robots were seen, how they move, and where the robot bumped into something.
- Thinking happens beside the control loop, so the robot keeps driving meanwhile.

Rules it follows: at most 4 balls held (G407), launches only into the opening that it believes is up (G417), stays out of
the other half (G402), and stops before autonomous ends (G403). Without a tag camera it can be wrong about which opening
is up after a miss. Check the current Competition Manual and Team Updates before every event.
