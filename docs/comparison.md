# Lodestar and Pedro Pathing compared

**In simulation, Lodestar stays about 3 times closer to its path than Pedro Pathing 3.0.2, and stops closer to the end.**
On a normal day Pedro's best settings arrive 1% sooner. On a rough day, with a heavy robot, a tired battery and a slippery
floor, Lodestar arrives 7% sooner. It slides 0.07 inches past the end there, and Pedro 1.05.

> **This is simulation.** Neither the numbers nor the ranking have been checked on a real robot yet. The simulator was written
> for Lodestar, too. Everything needed to repeat or challenge the test is in this repository.

Pedro Pathing is a very good library, used on real robots by many teams. It is the one to beat, which is why it is here.

## Staying on the path

![How far the robot strays from its path](../benchmarks/results/off-the-path.svg)

Each bar is the furthest point of a drive, averaged over all drives. On a normal match day Lodestar was closer to the path in
89% of 360 drives.

![Share of drives that stayed this close to the path](../benchmarks/results/every-drive.svg)

The furthest any Lodestar drive strayed on a match day was 0.37 inches. For Pedro it was 1.39 inches.

![One BIOBUZZ drive](../benchmarks/results/along-one-route.svg)

The difference is made in the bends. On straight lines both stay within a fifth of an inch on average.

![The four BIOBUZZ routes from above](../benchmarks/results/biobuzz-routes.svg)

## Arriving

![How far the robot slides past the end](../benchmarks/results/past-the-end.svg)

![How far from the end the robot stops](../benchmarks/results/stopping-place.svg)

![Seconds to arrive and stay there](../benchmarks/results/time.svg)

On a normal day Lodestar takes 0.02 seconds longer per drive, because it keeps a third of the tires' grip in reserve when it
brakes. That reserve pays off on a rough day: Pedro slides past the end and has to come back, and Lodestar does not. If you
want the time back, set `tuning().grip = 0.8`. Lodestar is then as quick as Pedro's best settings on a normal day and still
about 3 times closer to the path.

## A tall robot that rocks

A robot with a tall launcher rocks on its wheels every time the motors push, about ten times a second. We saw it on the first
real robot that Lodestar drove. Odometry wheels feel that rocking as speed, and a robot that corrects for it shakes. The last
group in the charts is such a robot, tuned from the start by each library's own tuner. Lodestar filters the rocking out, and
strays 0.18 inches from the path. Pedro strays 0.50.

## Being shoved

![Getting back on the path after a shove](../benchmarks/results/after-a-shove.svg)

Another robot adds 25 inches per second sideways, part way along. No controller can
prevent the first inch and a half, because the tires are already slipping. Lodestar is back within a tenth of an inch after
about half a second.

## Why Lodestar follows more closely

| | Lodestar 0.5.0 | Pedro Pathing 3.0.2 |
|---|---|---|
| In a bend | Calculates the sideways push the bend needs and gives it to the wheels first | Corrects once the robot is already off the line |
| Speed in a bend | Slows down exactly as much as the tires need | Full power, unless you set a limit |
| Braking | Planned from the measured grip of each wheel, and adjusted to the floor | Planned from the braking distance measured during tuning |
| Battery | Every command is corrected for the battery voltage | Its mecanum drive sends the same power whatever the battery |
| A robot that rocks | Finds out how quickly it rocks, and leaves that out of the measured speed | Its follower uses the speed from the odometry as it comes |
| Camera | Webcam and Limelight built in. It learns how the camera really sits, how late its pictures are and where each tag really hangs, and throws out bad sightings. | A filter that blends in positions you supply. Reading the camera and sorting out bad sightings is up to you. |
| Tuning | One program, 52 seconds of driving | One guided tuner, 96 seconds of driving in the same simulator |
| Flywheels, lifts, arms, claws | Built in, with guided tuning | Not part of the path follower |

The Pedro column describes the source code of version 3.0.2 and its Quickstart, as of December 2026.

## Where Pedro Pathing is as good or better

- **It is proven.** Teams have won matches with it. Lodestar is new.
- **It is a little faster on a normal day.** Its best settings arrive after 1.83 seconds on average, and Lodestar after 1.85.
- **After a shove**, its best settings stray as far as Lodestar, 1.7 inches, and arrive 1.5% sooner. The worst single drive was
  3.1 inches for both.
- **Heading at the end** is a little closer on a rough day: 0.04 degrees, and 0.13 for Lodestar. Neither would be noticed on a
  field.
- **More hardware.** It also drives swerve, and reads SparkFun OTOS and OctoQuad sensors. Lodestar only drives mecanum, with
  the odometry wheels listed in [Setup](setup.md#odometry-wheels).
- **More help.** It has a large community and years of examples. There is a website for drawing its paths, and other teams have
  built apps with more extras than [Lodestar's path maker](paths.md#draw-it-in-your-browser), such as obstacles you draw yourself.
  What Lodestar's does differently: it works on your own Java file, instead of exporting new code.

## All the numbers

Averages over nine routes. "Best settings" are the best of 25 combinations we tried for Pedro (`maxBrakingPower` 1.0 and
`brakeAggression` 1.5). For the tall robot we tried all 25 again, and the same two were best.

| | Lodestar, as its tuner leaves it | Lodestar with `grip` 0.8 | Pedro, as its tuner leaves it | Pedro, best settings we found |
|---|---|---|---|---|
| **As it was tuned** | | | | |
| Seconds to arrive | 1.81 | 1.79 | 1.80 | 1.79 |
| Furthest from the path, in | 0.12 | 0.12 | 0.45 | 0.44 |
| Past the end, in | 0.05 | 0.06 | 0.06 | 0.10 |
| Stops this far from the end, in | 0.06 | 0.07 | 0.12 | 0.12 |
| **Normal match day** | | | | |
| Seconds to arrive | 1.85 | 1.83 | 1.86 | 1.83 |
| Furthest from the path, in | 0.15 | 0.15 | 0.47 | 0.45 |
| Past the end, in | 0.05 | 0.06 | 0.14 | 0.17 |
| Stops this far from the end, in | 0.09 | 0.09 | 0.15 | 0.14 |
| **Shoved on the way** | | | | |
| Seconds to arrive | 1.91 | 1.89 | 2.02 | 1.88 |
| Furthest from the path, in | 1.71 | 1.71 | 2.57 | 1.72 |
| Past the end, in | 0.06 | 0.06 | 0.69 | 0.20 |
| Stops this far from the end, in | 0.09 | 0.09 | 0.17 | 0.15 |
| **Rough day** | | | | |
| Seconds to arrive | 2.05 | 2.03 | 2.28 | 2.20 |
| Furthest from the path, in | 0.19 | 0.19 | 0.53 | 0.51 |
| Past the end, in | 0.07 | 0.10 | 1.14 | 1.05 |
| Stops this far from the end, in | 0.09 | 0.09 | 0.24 | 0.25 |
| **Tall robot that rocks** | | | | |
| Seconds to arrive | 1.89 | 1.89 | 1.90 | 1.88 |
| Furthest from the path, in | 0.18 | 0.19 | 0.52 | 0.50 |
| Past the end, in | 0.06 | 0.08 | 0.19 | 0.22 |
| Stops this far from the end, in | 0.09 | 0.09 | 0.16 | 0.15 |

On a normal match day, route by route:

| Route | Seconds: Lodestar | Pedro, best | Furthest off, in: Lodestar | Pedro, best |
|---|---|---|---|---|
| BIOBUZZ: start to launching spot | 0.76 | 0.76 | 0.09 | 0.10 |
| BIOBUZZ: launching spot to LOADING ZONE | 3.01 | 2.95 | 0.18 | 1.11 |
| BIOBUZZ: LOADING ZONE to far launching spot | 1.67 | 1.66 | 0.16 | 0.53 |
| BIOBUZZ: launching spot to parking | 1.64 | 1.64 | 0.14 | 0.43 |
| 48 inches straight | 1.34 | 1.31 | 0.10 | 0.15 |
| 48 inches sideways | 1.35 | 1.31 | 0.10 | 0.17 |
| S-curve | 2.44 | 2.42 | 0.18 | 0.38 |
| Tight curve | 1.68 | 1.62 | 0.17 | 0.64 |
| S-curve while turning half way around | 2.81 | 2.82 | 0.21 | 0.54 |

Every drive, 1,485 for each of the four columns, is in [`runs.csv`](../benchmarks/results/runs.csv).

## How it was tested

- **Both libraries run their own real code.** Pedro is `com.pedropathing:core:3.0.2` from Maven Central, with its Foresight
  follower and its mecanum mixing.
- **Each is tuned by its own tuner** on the same simulated robot. For Pedro that is the Foresight Tuner from its Quickstart.
  The tall robot is tuned separately, by the same two tuners.
- **Both get the same robot, the same Pinpoint readings and the same routes.** Day 17 has the same battery, weight, floor and
  loop times for both.
- **A referee outside both of them** measures where the robot really is, not where it thinks it is. A robot has arrived when it is
  within 1 inch and 2 degrees, slower than 2 in/s, and stays there for a quarter of a second.
- **The simulated robot** has motor currents, a sagging battery, wheels that slip, roller drag, weight shifting, a center of mass
  off to one side, gears that lose 15% of the motors' force, and commands that arrive late. Its readings are as noisy as those
  of a real Pinpoint. Neither library is told any of those numbers.
- **Its motors coast at low power, as on a real REV hub.** Earlier versions of this page showed bigger differences, from a
  simulator in which they braked. The first test on a real robot showed the mistake, so the simulator, Lodestar and all the
  numbers here were corrected.

| Conditions | Battery | Weight | Floor grip | Loop time | Drives |
|---|---|---|---|---|---|
| As it was tuned | Full | As tuned | As tuned | 10 ms | 45 |
| Normal match day | 12.0 to 13.6 V | -3% to +15% | 0.72 to 0.95 | 8 to 20 ms | 360 |
| Shoved on the way | The same, and a shove of 25 in/s | | | | 360 |
| Rough day | 11.4 to 12.4 V | +15% to +35% | 0.58 to 0.75 | 20 to 40 ms | 360 |
| Tall robot that rocks | The same as a normal match day. The weight sits 6.7 inches above the floor instead of 5.1, it rocks 9 to 12 times a second, and its motors react 12 ms later. | | | | 360 |

## Repeat it

```
git clone https://github.com/rejatkrishnan/lodestar
cd lodestar
./gradlew -p benchmarks run
```

On Windows, write `.\gradlew` instead. It takes about a minute and needs Java 17 or newer. It writes the charts and tables on this page to `benchmarks/results`.

The numbers here were measured with version 0.5.0. Versions 0.2.0 to 0.4.1 drive nearly the same: no average differs by more than
0.05 inches or 0.02 seconds.

The code is in [`benchmarks/`](../benchmarks). If you know a fairer way to set up Pedro, please
[open an issue](https://github.com/rejatkrishnan/lodestar/issues).

Pedro Pathing is open source under the BSD 3-Clause license, © 2026 Pedro Pathing. Lodestar is not affiliated with it.
