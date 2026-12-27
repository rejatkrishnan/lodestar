# Lodestar and Pedro Pathing compared

**In simulation, Lodestar stays 3 to 4 times closer to its path than Pedro Pathing 3.0.2, and stops closer to the end.**
On a normal day it arrives 3% sooner. On a rough day, with a heavy robot, a tired battery and a slippery floor, it arrives 13%
sooner. It slides 0.07 inches past the end there, and Pedro 1.4.

> **This is simulation.** Neither the numbers nor the ranking have been checked on a real robot yet. The simulator was written
> for Lodestar, too. Everything needed to repeat or challenge the test is in this repository, and two programs
> [race both on your own robot](race.md).

Pedro Pathing is a very good library, used on real robots by many teams. It is the one to beat, which is why it is here.

![Both on the same path in the simulator, at half speed](images/race.gif)

## Staying on the path

![How far the robot strays from its path](../benchmarks/results/off-the-path.svg)

Each bar is the furthest point of a drive, averaged over all drives. On a normal match day Lodestar was closer to the path in
96% of 360 drives.

![Share of drives that stayed this close to the path](../benchmarks/results/every-drive.svg)

The furthest any Lodestar drive strayed on a match day was 0.34 inches. For Pedro it was 1.18 inches.

![One BIOBUZZ drive](../benchmarks/results/along-one-route.svg)

The difference is made in the bends. On straight lines both stay within a fifth of an inch on average.

![The four BIOBUZZ routes from above](../benchmarks/results/biobuzz-routes.svg)

## Arriving

![How far the robot slides past the end](../benchmarks/results/past-the-end.svg)

![How far from the end the robot stops](../benchmarks/results/stopping-place.svg)

![Seconds to arrive and stay there](../benchmarks/results/time.svg)

On a normal day Lodestar is a little quicker, although it keeps a third of the tires' grip in reserve when it brakes. That reserve
pays off on a rough day: Pedro slides past the end and has to come back, and Lodestar does not. If you want to be quicker still, set
`tuning().grip = 0.8`. Lodestar then arrives 4% sooner than Pedro's best settings on a normal day, and stays just as close to the
path as before.

## A tall robot that rocks

A robot with a tall launcher rocks on its wheels every time the motors push, about ten times a second. We saw it on the first
real robot that Lodestar drove. Odometry wheels feel that rocking as speed, and a robot that corrects for it shakes. The last
group in the charts is such a robot, tuned from the start by each library's own tuner. Lodestar filters the rocking out, and
strays 0.13 inches from the path. Pedro strays 0.52.

## Being shoved

![Getting back on the path after a shove](../benchmarks/results/after-a-shove.svg)

Another robot adds 25 inches per second sideways, part way along: from the right on one day, and from the left on the next. No
controller can prevent the first inch and a half, because the tires are already slipping. Both come back equally fast: half a second
after the shove they are 0.3 inches from their path on average. Then Lodestar goes on until it is 0.1 inches from it, and Pedro stays
at 0.3.

## When the Pinpoint fails

The plug of a Pinpoint can come off in a crash, and static electricity can shut it down. A string or a bit of foam can jam one of its two
wheels. In 360 drives on normal match days for each of these, we let it happen half way along the path, for good. This is how many inches
from the end of its path the robot ended up, on average and at most:

| | Lodestar | Pedro Pathing |
|---|---|---|
| The Pinpoint stops answering, firmware 1 or 2 | 0.7, at most 1.3 | 51, at most 110 |
| The same with newer firmware | 0.7, at most 1.3 | 44, at most 122 |
| The forward odometry wheel jams | 0.7, at most 3.1 | 34, at most 106 |
| The strafe odometry wheel jams | 0.5, at most 3.9 | 42, at most 99 |

Lodestar notices that the readings fail, or that a wheel no longer rolls along with the robot. Then it lets the encoders of the drive motors
and the Control Hub's gyro [stand in](how-it-works.md#where-am-i). So their cables have to be plugged in. Without them it stops on the way
when the Pinpoint does not answer, and it does not notice a jammed wheel.

Pedro's class for the Pinpoint takes every value as it comes. When a Pinpoint does not answer, the FTC SDK hands over the last values again
and again, or zeros if the firmware is newer. So Pedro's robot thinks that it does not move, or that it is somewhere else, and mostly only
a wall stops it. The same happens when a wheel jams. A team can prevent some of that: look at the status of the Pinpoint in your own code,
and stop the robot yourself. But the Pinpoint cannot tell you about a jammed wheel.

## When a drive motor fails

Here the power cable of a drive motor comes off half way, each day that of another one. Both robots still got to the end of all 360 paths,
because the odometry shows them how far they are off. With all their motors, Lodestar takes 1.8 seconds and Pedro 1.9.

| | Lodestar | Pedro, best settings | Pedro, as its tuner leaves it |
|---|---|---|---|
| Seconds to arrive | 2.2 | 2.9 | 2.8 |
| Furthest from the path, in | 0.4 | 1.0 | 1.4 |

Lodestar finds out [which motor is dead](how-it-works.md#what-must-each-wheel-do), lets the other three do its work, and names the motor on
the Driver Station. Pedro drives as if all four worked, and corrects what comes of it.

## When two motor cables are mixed up

Somebody repairs the robot between two matches, and afterwards two of its drive motors have each other's cables. Here that was so from the
start, in 378 drives on normal match days, seven for each two of the four motors on each of the nine routes.

| | Lodestar | Pedro, best settings | Pedro, as its tuner leaves it |
|---|---|---|---|
| Arrived | 378 of 378 | 60 of 378 | 61 of 378 |
| Ended this far from the end of the path, in | 0.1, at most 1.3 | 58, at most 137 | 57, at most 146 |
| Furthest from the path, in | 1.6 | 14.2 | 18.5 |

Lodestar notices within a few inches that it goes somewhere else than its motors push it. It stops, tries its wheels for about a second,
[finds out which cables are mixed up](how-it-works.md#when-cables-are-mixed-up), and drives on. So it took 3.1 seconds instead of 1.8. In
ten times as many drives, 13 robots could not find out what was wrong. They stopped and said so.

Pedro's path follower does not look for this, so in five of six drives the robot ran away. But its tuner does look: it spins each motor once
and asks you whether that was the right one. So go through that part of it again after each repair. Lodestar's Auto Tune also stops when two
motors have each other's names.

## When a hub has no power for a moment

Many robots have an Expansion Hub, too. If a hit loosens its power cable for a moment, it starts again and counts from zero. Here that
happened half way along the path, for 0.3 seconds, and the odometry was plugged into that hub. The drive motors were not. 360 drives each on
normal match days. This is how many inches from the end of its path the robot ended up, on average and at most:

| Plugged into the Expansion Hub | Lodestar | Pedro Pathing |
|---|---|---|
| A Pinpoint | 0.7, at most 2.1 | 41, at most 75 |
| Two odometry wheels | 0.4, at most 1.3 | 25, at most 39 |

Lodestar notices that the hub [has started again](how-it-works.md#where-am-i), works out how far the robot has rolled in the meantime, and
drives on. With the Pinpoint, 103 of the 360 robots didn't get within an inch, because its gyro has to calibrate again.

Pedro's classes for these wheels take the count as it comes. So the robot thinks that it is back where it began, or at (0, 0), and drives on
from there. We were kind to it here: a real Pinpoint without power also forgets where its wheels sit.

You can rule this out with both libraries: **plug your odometry into the Control Hub.**

## Why Lodestar follows more closely

| | Lodestar 0.28.0 | Pedro Pathing 3.0.2 |
|---|---|---|
| In a bend | Calculates the sideways push the bend needs and gives it to the wheels first | Corrects once the robot is already off the line |
| Speed in a bend | Slows down exactly as much as the tires need | Full power, unless you set a limit |
| Braking | Planned from the measured grip of each wheel, and adjusted to the floor | Planned from the braking distance measured during tuning |
| Weight on the wheels | Knows how the robot leans when it speeds up or brakes, and which wheels stand on the floor more lightly, as in a twisted frame. Each wheel pushes as hard as it can hold. | All four wheels push by the same rule |
| Battery | Every command is corrected for the battery voltage | Its mecanum drive sends the same power whatever the battery |
| A robot that rocks | Finds out how quickly it rocks, and leaves that out of the measured speed | Its follower uses the speed from the odometry as it comes |
| A Pinpoint or an OTOS that fails | The encoders of the drive motors stand in for it | Its classes for these two do not look at their status |
| An odometry wheel that jams | Compares the odometry with the drive wheels and what their motors do, and goes on without that wheel | Believes the odometry |
| A drive motor that does nothing | Finds out which one it is, and drives with the other three | Drives as if all four worked, and corrects the error |
| Drive motors with each other's cables | Finds out which motor turns which wheel, and goes by that | Its tuner asks you about each motor. After that, it drives as if nothing had changed |
| An Expansion Hub that loses its power for a moment | Works out where the robot is by then, and tells its motors everything again | Goes on from what the hub counts, which begins at zero |
| Your code sleeps while the robot drives | [Goes on along the path](how-it-works.md#what-if-your-code-takes-its-time) | The motors keep the power that they have just then, until your code calls `follower.update()` again |
| Camera | Webcam and Limelight built in. It learns how the camera really sits, how late its pictures are and where each tag really hangs, and throws out bad sightings. | A filter that blends in positions you supply. Reading the camera and sorting out bad sightings is up to you. |
| No odometry wheels | Counts how far the drive motors turn, which is [less exact](setup.md#no-odometry-wheels) | Version 3.0.2 has nothing for that |
| Tuning | One program, 54 seconds of driving | One guided tuner, 91 seconds of driving in the same simulator |
| Flywheels, lifts, arms, claws | Built in, with guided tuning | Not part of the path follower |

The Pedro column describes the source code of version 3.0.2 and its Quickstart, as of December 2026.

## Where Pedro Pathing is as good or better

- **It is proven.** Teams have won matches with it. Lodestar is new.
- **It is a little faster on short straight routes**: 1.23 seconds for 48 inches on a normal day, and 1.26 for Lodestar.
- **After a shove** it is as good: its best settings stray 1.9 inches and Lodestar 1.8, and it arrives 2% later. The worst single drive
  was 3.2 inches, and 3.7 for Lodestar.
- **Heading at the end** is as exact on a rough day, 0.07 degrees for both.
- **More hardware.** It also drives swerve, and reads an OctoQuad. Lodestar only drives mecanum, with the odometry listed in
  [Setup](setup.md#describe-your-robot).
- **More help.** It has a large community and years of examples. There is a website for drawing its paths, and other teams have
  built apps with more extras than [Lodestar's path maker](paths.md#draw-it-in-your-browser), such as obstacles you draw yourself.
  What Lodestar's does differently: it works on your own Java file, instead of exporting new code.

## All the numbers

Averages over nine routes. "Best settings" are the best of 35 combinations we tried for Pedro: `maxBrakingPower` 0.7 and
`brakeAggression` 0.7. For the tall robot we tried all 35 again, and 1.0 and 0.4 were best there. Several are nearly as good. So we let the
best six drive on the very days of the normal match day here, all 360 drives, and took the one that arrived soonest.

| | Lodestar, as its tuner leaves it | Lodestar with `grip` 0.8 | Pedro, as its tuner leaves it | Pedro, best settings we found |
|---|---|---|---|---|
| **As it was tuned** | | | | |
| Seconds to arrive | 1.75 | 1.73 | 1.79 | 1.79 |
| Furthest from the path, in | 0.11 | 0.11 | 0.43 | 0.45 |
| Past the end, in | 0.06 | 0.07 | 0.26 | 0.19 |
| Stops this far from the end, in | 0.12 | 0.12 | 0.23 | 0.23 |
| **Normal match day** | | | | |
| Seconds to arrive | 1.79 | 1.76 | 1.87 | 1.85 |
| Furthest from the path, in | 0.12 | 0.13 | 0.43 | 0.45 |
| Past the end, in | 0.07 | 0.07 | 0.51 | 0.35 |
| Stops this far from the end, in | 0.14 | 0.14 | 0.28 | 0.27 |
| **Shoved on the way** | | | | |
| Seconds to arrive | 1.84 | 1.83 | 2.04 | 1.89 |
| Furthest from the path, in | 1.78 | 1.78 | 2.42 | 1.86 |
| Past the end, in | 0.09 | 0.11 | 1.46 | 0.40 |
| Stops this far from the end, in | 0.13 | 0.13 | 0.27 | 0.28 |
| **Rough day** | | | | |
| Seconds to arrive | 1.99 | 1.96 | 2.42 | 2.30 |
| Furthest from the path, in | 0.14 | 0.15 | 0.45 | 0.47 |
| Past the end, in | 0.07 | 0.09 | 1.99 | 1.43 |
| Stops this far from the end, in | 0.13 | 0.13 | 0.28 | 0.32 |
| **Tall robot that rocks** | | | | |
| Seconds to arrive | 1.80 | 1.80 | 1.96 | 1.89 |
| Furthest from the path, in | 0.13 | 0.15 | 0.45 | 0.52 |
| Past the end, in | 0.06 | 0.10 | 0.69 | 0.33 |
| Stops this far from the end, in | 0.13 | 0.13 | 0.32 | 0.31 |

On a normal match day, route by route:

| Route | Seconds: Lodestar | Pedro, best | Furthest off, in: Lodestar | Pedro, best |
|---|---|---|---|---|
| BIOBUZZ: start to launching spot | 0.72 | 0.72 | 0.04 | 0.10 |
| BIOBUZZ: launching spot to LOADING ZONE | 2.85 | 3.07 | 0.17 | 0.75 |
| BIOBUZZ: LOADING ZONE to far launching spot | 1.58 | 1.63 | 0.17 | 0.54 |
| BIOBUZZ: launching spot to parking | 1.57 | 1.66 | 0.20 | 0.38 |
| 48 inches straight | 1.26 | 1.23 | 0.05 | 0.15 |
| 48 inches sideways | 1.31 | 1.29 | 0.06 | 0.18 |
| S-curve | 2.43 | 2.43 | 0.10 | 0.62 |
| Tight curve | 1.64 | 1.75 | 0.09 | 0.90 |
| S-curve while turning half way around | 2.73 | 2.85 | 0.24 | 0.47 |

Every drive, 1,485 for each of the four columns, is in [`runs.csv`](../benchmarks/results/runs.csv).

## How it was tested

- **Both libraries run their own real code.** Pedro is `com.pedropathing:core:3.0.2` from Maven Central, with its Foresight
  follower and its mecanum mixing. Its motors get their commands by the same rule as in its code for REV hubs.
- **Each is tuned by its own tuner** on the same simulated robot. For Pedro that is the Foresight Tuner from its Quickstart.
  The tall robot is tuned separately, by the same two tuners.
- **Both get the same robot, the same Pinpoint readings and the same routes.** Day 17 has the same battery, weight, floor and
  loop times for both.
- **A referee outside both of them** measures where the robot really is, not where it thinks it is. A robot has arrived when it is
  within 1 inch and 2 degrees, slower than 2 in/s, and stays there for a quarter of a second.
- **The simulated robot** has motor currents, a sagging battery, wheels that slip, roller drag, weight shifting, a center of mass
  off to one side, gears that lose 15% of the motors' force, and commands that arrive late. Its readings are as noisy as those
  of a real Pinpoint, and come as quickly. Neither library is told any of those numbers.
- **Its motors coast at low power, as on a real REV hub.** Earlier versions of this page showed bigger differences, from a
  simulator in which they braked. The first test on a real robot showed the mistake, so the simulator, Lodestar and all the
  numbers here were corrected.
- **Its wheels are like those of that real robot, too,** since version 0.10.0. It needs as many volts to roll, strafe and turn, within
  8%. With the wheels that the simulator had before, Lodestar 0.9.0 strayed 0.11 inches from the path on a match day and Pedro 0.46,
  and both were equally fast.

| Conditions | Battery | Weight | Floor grip | Loop time | Drives |
|---|---|---|---|---|---|
| As it was tuned | Full | As tuned | As tuned | 10 ms | 45 |
| Normal match day | 12.0 to 13.6 V | -3% to +15% | 0.72 to 0.95 | 8 to 20 ms | 360 |
| Shoved on the way | The same, and a shove of 25 in/s, every other day from the other side | | | | 360 |
| Rough day | 11.4 to 12.4 V | +15% to +35% | 0.58 to 0.75 | 20 to 40 ms | 360 |
| Tall robot that rocks | The same as a normal match day. The weight sits 6.7 inches above the floor instead of 5.1, it rocks 9 to 12 times a second, and its motors react 12 ms later. | | | | 360 |

## Repeat it

```
git clone https://github.com/rejatkrishnan/lodestar
cd lodestar
./gradlew -p benchmarks run
```

On Windows, write `.\gradlew` instead. It takes about a minute and needs Java 17 or newer. It writes the charts and tables on this page to `benchmarks/results`.

`./gradlew -p benchmarks lostPinpoint` repeats the drives in which the Pinpoint, one of its wheels or a drive motor fails, two motors have
each other's cables, or a hub has no power for a moment. That takes about a minute, too.

The numbers here were measured with version 0.28.0. Those of 0.13.0 to 0.27.0 were the same to within two hundredths. Version 0.9.0 strays a little
further in the same simulator: 0.13 inches on a match day instead of 0.12, 0.18 on a rough day instead of 0.14, and 0.15 with the tall robot
instead of 0.13.

The code is in [`benchmarks/`](../benchmarks). If you know a fairer way to set up Pedro, please
[open an issue](https://github.com/rejatkrishnan/lodestar/issues).

Pedro Pathing is open source under the BSD 3-Clause license, © 2026 Pedro Pathing. Lodestar is not affiliated with it.
