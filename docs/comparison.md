# Lodestar, Pedro Pathing and Road Runner compared

**In simulation, Lodestar stays at least 3 times closer to its path than Pedro Pathing 3.0.2 and Road Runner 1.0.1, and stops closer to
the end.** On a normal day it arrives 3% sooner than both, with the best settings that we could find for them. On a rough day, with a heavy
robot, a tired battery and a slippery floor, it arrives 13% sooner than Pedro and 4% sooner than Road Runner. It slides 0.07 inches past the
end there, Road Runner 0.7, and Pedro 1.4.

> **This is simulation.** Neither the numbers nor the ranking have been checked on a real robot yet. The simulator was written
> for Lodestar, too. Everything needed to repeat or challenge the test is in this repository, and two programs
> [race Lodestar against Pedro on your own robot](race.md). What a real robot has done so far is in
> [Performance](../PERFORMANCE.md#on-a-real-robot).

Pedro Pathing and Road Runner are the two best-known path libraries in FTC. Both are very good, and have driven real robots for years.
They are the ones to beat, which is why they are here.

![Lodestar and Pedro Pathing on the same path in the simulator, at half speed](images/race.gif)

## Staying on the path

![How far the robot strays from its path](../benchmarks/results/off-the-path.svg)

Each bar is the furthest point of a drive, averaged over all drives. On a normal match day Lodestar was closer to the path than Pedro in
96% of 360 drives, and closer than Road Runner in 97%.

![Share of drives that stayed this close to the path](../benchmarks/results/every-drive.svg)

The furthest any Lodestar drive strayed on a match day was 0.34 inches. For Pedro it was 1.18 inches, and for Road Runner 1.99.

![One BIOBUZZ drive](../benchmarks/results/along-one-route.svg)

The difference is made in the bends. On straight lines all three stay within a third of an inch on average.

![The four BIOBUZZ routes from above](../benchmarks/results/biobuzz-routes.svg)

## Arriving

![How far the robot slides past the end](../benchmarks/results/past-the-end.svg)

![How far from the end the robot stops](../benchmarks/results/stopping-place.svg)

![Seconds to arrive and stay there](../benchmarks/results/time.svg)

On a normal day Lodestar is a little quicker, although it keeps a third of the tires' grip in reserve when it brakes. That reserve
pays off on a rough day: Pedro slides past the end and has to come back, and Lodestar does not. If you want to be quicker still, set
`tuning().grip = 0.8`. Lodestar then arrives 4 to 5% sooner than the best settings of the other two on a normal day, and stays just as close
to the path as before.

Road Runner's plan goes by the clock. A robot that can't keep up, because it is heavy or the floor is slippery, finds its place in the plan
further and further ahead, and cuts across to it. So on a rough day it strays 1.2 inches from its path on average, and 4.5 in the worst
drive.

**Without any search for better settings** the difference is larger. As its own tuner leaves it, Pedro takes 1.87 seconds for a drive on a
normal day and Lodestar 1.79. Road Runner takes 2.80 with the limits that its quickstart begins with. They are gentle, and its guide leaves
it to the team to raise them.

## A tall robot that rocks

A robot with a tall launcher rocks on its wheels every time the motors push, about ten times a second. We saw it on the first
real robot that Lodestar drove. Odometry wheels feel that rocking as speed, and a robot that corrects for it shakes. The last
group in the charts is such a robot, tuned from the start in the way of each library. Lodestar filters the rocking out, and
strays 0.13 inches from the path. Pedro strays 0.52, and Road Runner 0.48.

## Being shoved

![Getting back on the path after a shove](../benchmarks/results/after-a-shove.svg)

Another robot adds 25 inches per second sideways, part way along: from the right on one day, and from the left on the next. No
controller can prevent the first inch and a half, because the tires are already slipping. Lodestar and Pedro come back equally fast: half a
second after the shove they are 0.3 inches from their path on average. Then Lodestar goes on until it is 0.1 inches from it, and Pedro stays
at 0.3. Road Runner takes a little longer to come back. In the end all three arrive about equally soon.

## When the Pinpoint fails

The plug of a Pinpoint can come off in a crash, and static electricity can shut it down. A string or a bit of foam can jam one of its two
wheels. In 360 drives on normal match days for each of these, we let it happen half way along the path, for good. This is how many inches
from the end of its path the robot ended up, on average and at most:

| | Lodestar | Pedro Pathing | Road Runner |
|---|---|---|---|
| The Pinpoint stops answering, firmware 1 or 2 | 0.7, at most 1.3 | 51, at most 110 | 30, at most 62 |
| The same with newer firmware | 0.7, at most 1.3 | 44, at most 122 | 30, at most 62 |
| The forward odometry wheel jams | 0.7, at most 3.1 | 34, at most 106 | 23, at most 45 |
| The strafe odometry wheel jams | 0.5, at most 3.4 | 42, at most 99 | 35, at most 82 |

We tried the other two with both of their settings, and show the better one: the best ones for Pedro, and those of its guide for Road
Runner, because it drives more gently with them.

Lodestar notices that the readings fail, or that a wheel no longer rolls along with the robot. Then it lets the encoders of the drive motors
and the Control Hub's gyro [stand in](how-it-works.md#where-am-i). So their cables have to be plugged in. Without them it stops on the way
when the Pinpoint does not answer, and it does not notice a jammed wheel.

Pedro's class for the Pinpoint takes every value as it comes. When a Pinpoint does not answer, the FTC SDK hands over the last values again
and again, or zeros if the firmware is newer. So Pedro's robot thinks that it does not move, or that it is somewhere else, and mostly only
a wall stops it. The class in Road Runner's quickstart does look at the status of the Pinpoint. But then it says that the robot stands still
where it was, so the robot pushes harder and harder toward its plan, until the time of the plan is up. A team can prevent some of that:
look at the status of the Pinpoint in your own code, and stop the robot yourself. But the Pinpoint cannot tell you about a jammed wheel.

## When a drive motor fails

Here the power cable of a drive motor comes off half way, each day that of another one. The odometry shows all of them how far they are off.
With all their motors, Lodestar takes 1.8 seconds, Pedro 1.9, and Road Runner 1.8 with its best settings and 2.8 with those of its guide.

| | Lodestar | Pedro, best settings | Pedro, as its tuner leaves it | Road Runner, best settings | Road Runner, as its guide leaves it |
|---|---|---|---|---|---|
| Arrived | 360 of 360 | 360 of 360 | 360 of 360 | 301 of 360 | 272 of 360 |
| Seconds of those that arrived | 2.2 | 2.9 | 2.8 | 2.5 | 2.7 |
| Furthest from the path, in | 0.4 | 1.0 | 1.4 | 1.0 | 0.9 |
| Ended this far from the end, in | 0.1, at most 0.5 | 0.7, at most 1.0 | 0.6, at most 1.0 | 0.5, at most 1.4 | 0.3, at most 1.5 |

Lodestar finds out [which motor is dead](how-it-works.md#what-must-each-wheel-do), lets the other three do its work, and names the motor on
the Driver Station. The other two drive as if all four worked, and correct what comes of it. Road Runner's robot is often not quite there
when the time of its plan is up.

## When two motor cables are mixed up

Somebody repairs the robot between two matches, and afterwards two of its drive motors have each other's cables. Here that was so from the
start, in 378 drives on normal match days, seven for each two of the four motors on each of the nine routes.

| | Lodestar | Pedro, best settings | Pedro, as its tuner leaves it | Road Runner, best settings | Road Runner, as its guide leaves it |
|---|---|---|---|---|---|
| Arrived | 378 of 378 | 60 of 378 | 61 of 378 | 41 of 378 | 44 of 378 |
| Ended this far from the end of the path, in | 0.1, at most 1.3 | 58, at most 137 | 57, at most 146 | 52, at most 153 | 54, at most 152 |
| Furthest from the path, in | 1.6 | 14.2 | 18.5 | 26.9 | 27.0 |

Lodestar notices within a few inches that it goes somewhere else than its motors push it. It stops, tries its wheels for about a second,
[finds out which cables are mixed up](how-it-works.md#when-cables-are-mixed-up), and drives on. So it took 3.1 seconds instead of 1.8. In
ten times as many drives, 13 robots could not find out what was wrong. They stopped and said so.

The other two don't look for this while they drive, so in five of six drives and more the robot ran away. But both can show you the mistake:
Pedro's tuner spins each motor once and asks you whether that was the right one, and Road Runner's guide has a program that spins the motors
one by one. So go through that part again after each repair.

## When a hub has no power for a moment

Many robots have an Expansion Hub, too. If a hit loosens its power cable for a moment, it starts again and counts from zero. Here that
happened half way along the path, for 0.3 seconds, and the odometry was plugged into that hub. The drive motors were not. 360 drives each on
normal match days. This is how many inches from the end of its path the robot ended up, on average and at most:

| Plugged into the Expansion Hub | Lodestar | Pedro Pathing | Road Runner |
|---|---|---|---|
| A Pinpoint | 0.7, at most 2.1 | 41, at most 75 | 35, at most 106 |
| Two odometry wheels | 0.4, at most 1.3 | 25, at most 39 | Not tried |

Lodestar notices that the hub [has started again](how-it-works.md#where-am-i), works out how far the robot has rolled in the meantime, and
drives on. With the Pinpoint, 103 of the 360 robots didn't get within an inch, because its gyro has to calibrate again.

The classes of the other two take the count as it comes. So the robot thinks that it is back where it began, or at (0, 0), and drives on
from there. We were kind to them here: a real Pinpoint without power also forgets where its wheels sit.

You can rule this out with all three libraries: **plug your odometry into the Control Hub.**

## Why Lodestar follows more closely

| | Lodestar 0.41.0 | Pedro Pathing 3.0.2 | Road Runner 1.0.1 |
|---|---|---|---|
| In a bend | Calculates the sideways push the bend needs and gives it to the wheels first | Corrects once the robot is already off the line | Gives the wheels the speed and the push that its plan needs at this moment |
| Speed in a bend | Slows down exactly as much as the tires need | Full power, unless you set a limit | Limits for the speed of the wheels and of turning. It has none for the grip of the tires, but you can write your own |
| Braking | Planned from the measured grip of each wheel, and adjusted to the floor | Planned from the braking distance measured during tuning | Planned with a limit that you set |
| A robot that falls behind | Goes on from where it is | Goes on from where it is | Its plan goes by the clock, so it hurries after it and cuts corners |
| At the end | Brakes until it is there, and holds its place | Brakes until it is there, and holds its place | Switches the motors off when the time is up. [Its guide](https://rr.brott.dev/docs/v1-0/guides/extra-correction/) shows how to change that |
| Weight on the wheels | Knows how the robot leans when it speeds up or brakes, and which wheels stand on the floor more lightly, as in a twisted frame. Each wheel pushes as hard as it can hold. | All four wheels push by the same rule | All four wheels push by the same rule |
| Battery | Every command is corrected for the battery voltage | Its mecanum drive sends the same power whatever the battery | Every command is corrected for the battery voltage |
| A robot that rocks | Finds out how quickly it rocks, and leaves that out of the measured speed | Its follower uses the speed from the odometry as it comes | The same, once you give it gains for the speed |
| A Pinpoint or an OTOS that fails | The encoders of the drive motors stand in for it | Its classes for these two do not look at their status | Its class for the Pinpoint says that the robot stands still. The one for the OTOS does not look at its status |
| An odometry wheel that jams | Compares the odometry with the drive wheels and what their motors do, and goes on without that wheel | Believes the odometry | Believes the odometry |
| A drive motor that does nothing | Finds out which one it is, and drives with the other three | Drives as if all four worked, and corrects the error | Drives as if all four worked, and corrects the error |
| Drive motors with each other's cables | Finds out which motor turns which wheel, and goes by that | Its tuner asks you about each motor. After that, it drives as if nothing had changed | Its guide has a program to check each motor. After that, it drives as if nothing had changed |
| An Expansion Hub that loses its power for a moment | Works out where the robot is by then, and tells its motors everything again | Goes on from what the hub counts, which begins at zero | Goes on from what the hub counts, which begins at zero |
| Your code sleeps while the robot drives | [Goes on along the path](how-it-works.md#what-if-your-code-takes-its-time) | The motors keep the power that they have just then, until your code calls `follower.update()` again | The motors keep the power that they have just then, until its action runs again |
| Things that stand on the field | [Finds its own way around them](paths.md#let-the-robot-find-its-own-way) | You draw a path around them | You draw a path around them |
| Camera | Webcam and Limelight built in. It learns how the camera really sits, how late its pictures are and where each tag really hangs, and throws out bad sightings. | A filter that blends in positions you supply. Reading the camera and sorting out bad sightings is up to you. | You can tell it where the robot is. Reading the camera is up to you. |
| No odometry wheels | Counts how far the drive motors turn, which is [less exact](setup.md#no-odometry-wheels) | Version 3.0.2 has nothing for that | Counts how far the drive motors turn |
| Tuning | One program, 54 seconds of driving | One guided tuner, 91 seconds of driving in the same simulator | Seven programs, some with numbers that you find by trying. Our stand-in for that person drove for 466 seconds |
| Flywheels, lifts, arms, claws | Built in, with guided tuning | Not part of the path follower | Not part of it. Its actions run what you write yourself |

The columns of the other two describe the source code of these versions and of their Quickstarts, as of December 2026.

## Where the others are as good or better

**Both:**

- **They are proven.** Teams have won matches with them. Lodestar is new.
- **They are a little faster on short straight routes**: 1.23 seconds for 48 inches on a normal day, and 1.26 for Lodestar.
- **After a shove** they are as good: with their best settings Pedro strays 1.9 inches, Road Runner 2.0 and Lodestar 1.8, and they arrive 2%
  later. The worst single drive was 3.2 inches with Pedro, 4.0 with Road Runner, and 3.7 with Lodestar.
- **More help.** They have a large community and years of examples. There are websites and programs for drawing their paths, and some have
  more extras than [Lodestar's path maker](paths.md#draw-it-in-your-browser), such as obstacles you draw yourself. What Lodestar's does
  differently: it works on your own Java file, instead of exporting new code. And it [opens what you drew](switching.md#bring-your-paths-along) with
  Pedro Pathing's visualizer.
- **More hardware.** Both read an OctoQuad. Pedro also drives swerve, and Road Runner a robot with plain wheels (tank drive). Lodestar only
  drives mecanum, with the odometry listed in [Setup](setup.md#describe-your-robot).

**Pedro Pathing** points as exactly as Lodestar at the end of a drive on a rough day, 0.07 degrees off for both.

**Road Runner**

- **tells you when it arrives.** Its plan goes by the clock, so a drive takes exactly as long as planned, if the robot can keep up.
- **is a little quicker around our tight curve**, 1.61 seconds against 1.64, although an inch beside its path.

## All the numbers

Averages over nine routes.

**"Best settings" for Pedro** are the best of 35 combinations we tried: `maxBrakingPower` 0.7 and `brakeAggression` 0.7. For the tall robot we
tried all 35 again, and 1.0 and 0.4 were best there. Several are nearly as good. So we let the best six drive on the very days of the normal
match day here, all 360 drives, and took the one that arrived soonest.

**"Best settings" for Road Runner** come from a search through more than 300 combinations of its limits and gains. The best twenty drove on
the very days of the normal match day, too. For the usual robot they are `maxWheelVel` 63, `minProfileAccel` -148, `maxProfileAccel` 130, gains
of 18.5, 25.0 and 18.9, and 5 for all three velocity gains. We also let it correct for up to a second longer at the end, as its guide shows.
Two things to know about them:

- They had to stay within half an inch of their path on average, as Pedro does. Without that rule, the quickest settings arrive 0.2 seconds
  sooner, but the robot can't keep up with them and cuts every corner, by 4 inches on average and up to 15. On a BIOBUZZ field, the HIVE
  stands there.
- Its guide says to begin with gains of about 1. We don't know whether a real robot can bear gains as high as these without shaking.

| | Lodestar, as its tuner leaves it | Lodestar with `grip` 0.8 | Pedro, as its tuner leaves it | Pedro, best settings we found | Road Runner, as its guide leaves it | Road Runner, best settings we found |
|---|---|---|---|---|---|---|
| **As it was tuned** | | | | | | |
| Seconds to arrive | 1.75 | 1.73 | 1.79 | 1.79 | 2.76 | 1.83 |
| Furthest from the path, in | 0.11 | 0.11 | 0.43 | 0.45 | 0.41 | 0.35 |
| Past the end, in | 0.06 | 0.07 | 0.26 | 0.19 | 0.14 | 0.15 |
| Stops this far from the end, in | 0.12 | 0.12 | 0.23 | 0.23 | 0.23 | 0.14 |
| **Normal match day** | | | | | | |
| Seconds to arrive | 1.79 | 1.76 | 1.87 | 1.85 | 2.80 | 1.84 |
| Furthest from the path, in | 0.12 | 0.13 | 0.43 | 0.45 | 0.44 | 0.47 |
| Past the end, in | 0.07 | 0.07 | 0.51 | 0.35 | 0.19 | 0.19 |
| Stops this far from the end, in | 0.14 | 0.14 | 0.28 | 0.27 | 0.26 | 0.22 |
| **Shoved on the way** | | | | | | |
| Seconds to arrive | 1.84 | 1.83 | 2.04 | 1.89 | 2.81 | 1.88 |
| Furthest from the path, in | 1.78 | 1.78 | 2.42 | 1.86 | 2.14 | 1.98 |
| Past the end, in | 0.09 | 0.11 | 1.46 | 0.40 | 0.14 | 0.17 |
| Stops this far from the end, in | 0.13 | 0.13 | 0.27 | 0.28 | 0.23 | 0.29 |
| **Rough day** | | | | | | |
| Seconds to arrive | 1.99 | 1.96 | 2.42 | 2.30 | 2.92 | 2.07 |
| Furthest from the path, in | 0.14 | 0.15 | 0.45 | 0.47 | 0.55 | 1.22 |
| Past the end, in | 0.07 | 0.09 | 1.99 | 1.43 | 0.33 | 0.68 |
| Stops this far from the end, in | 0.13 | 0.13 | 0.28 | 0.32 | 0.39 | 0.30 |
| **Tall robot that rocks** | | | | | | |
| Seconds to arrive | 1.80 | 1.80 | 1.96 | 1.89 | 2.83 | 1.94 |
| Furthest from the path, in | 0.13 | 0.14 | 0.45 | 0.52 | 0.58 | 0.48 |
| Past the end, in | 0.06 | 0.10 | 0.69 | 0.33 | 0.24 | 0.10 |
| Stops this far from the end, in | 0.13 | 0.13 | 0.32 | 0.31 | 0.29 | 0.15 |

On a normal match day, route by route, with the best settings of the other two:

| Route | Seconds: Lodestar | Pedro | Road Runner | Furthest off, in: Lodestar | Pedro | Road Runner |
|---|---|---|---|---|---|---|
| BIOBUZZ: start to launching spot | 0.72 | 0.72 | 0.74 | 0.04 | 0.10 | 0.10 |
| BIOBUZZ: launching spot to LOADING ZONE | 2.85 | 3.07 | 3.01 | 0.17 | 0.75 | 0.58 |
| BIOBUZZ: LOADING ZONE to far launching spot | 1.58 | 1.63 | 1.58 | 0.17 | 0.54 | 0.28 |
| BIOBUZZ: launching spot to parking | 1.57 | 1.66 | 1.63 | 0.20 | 0.38 | 0.27 |
| 48 inches straight | 1.26 | 1.23 | 1.23 | 0.05 | 0.15 | 0.31 |
| 48 inches sideways | 1.31 | 1.29 | 1.29 | 0.06 | 0.18 | 0.34 |
| S-curve | 2.43 | 2.43 | 2.47 | 0.10 | 0.62 | 0.88 |
| Tight curve | 1.64 | 1.75 | 1.61 | 0.09 | 0.90 | 1.03 |
| S-curve while turning half way around | 2.73 | 2.85 | 2.98 | 0.24 | 0.47 | 0.45 |

Every drive, 1,485 for each of the six columns, is in [`runs.csv`](../benchmarks/results/runs.csv). Of all 8,910 drives, three did not arrive:
Road Runner as its guide leaves it, on a rough day.

## How it was tested

- **All three libraries run their own real code.** Pedro is `com.pedropathing:core:3.0.2`, with its Foresight follower and its mecanum
  mixing. Its motors get their commands by the same rule as in its code for REV hubs. Road Runner is
  `com.acmerobotics.roadrunner:core:1.0.1`, with its motion profile, its controller, its kinematics and its feedforward. They drive the robot by
  the same lines as the class `MecanumDrive` in its quickstart. For the numbers here we compiled its public source.
- **Each is tuned in its own way** on the same simulated robot. For Lodestar and Pedro that is their own tuner. For Road Runner we wrote a
  stand-in for the person who goes through [its guide](https://rr.brott.dev/docs/v1-0/tuning/): the three ramps, `kA` by driving ahead and
  back, and each gain by nudging the robot. The tall robot is tuned separately, in the same three ways.
- **All get the same robot, the same Pinpoint readings and the same routes.** Day 17 has the same battery, weight, floor and
  loop times for all. Road Runner's curves are splines of its own kind that run exactly along the curves of the other two.
- **A referee outside all of them** measures where the robot really is, not where it thinks it is. A robot has arrived when it is
  within 1 inch and 2 degrees, slower than 2 in/s, and stays there for a quarter of a second.
- **The simulated robot** has motor currents, a sagging battery, wheels that slip, roller drag, weight shifting, a center of mass
  off to one side, gears that lose 15% of the motors' force, and commands that arrive late. Its readings are as noisy as those
  of a real Pinpoint, and come as quickly. No library is told any of those numbers.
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

On Windows, write `.\gradlew` instead. It takes about two minutes and needs Java 17 or newer. It writes the charts and tables on this page to
`benchmarks/results`.

`./gradlew -p benchmarks lostPinpoint` repeats the drives in which the Pinpoint, one of its wheels or a drive motor fails, two motors have
each other's cables, or a hub has no power for a moment. That takes about two minutes, too.

The numbers here were measured with version 0.41.0. Versions 0.30.1 to 0.40.1 drive exactly the same, and those of 0.13.0 to 0.30.0 were the same on
average, to within two hundredths. Version 0.9.0 strays a little further in the same simulator: 0.13 inches on a match day instead of 0.12, 0.18 on a
rough day instead of 0.14, and 0.15 with the tall robot instead of 0.13.

The code is in [`benchmarks/`](../benchmarks). If you know a fairer way to set up Pedro or Road Runner, please
[open an issue](https://github.com/rejatkrishnan/lodestar/issues).

Pedro Pathing is open source under the BSD 3-Clause license, © 2026 Pedro Pathing. Road Runner is open source under the MIT license, by ACME
Robotics. Lodestar is not affiliated with either.
