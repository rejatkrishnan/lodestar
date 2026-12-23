# Lodestar and Pedro Pathing compared

> **These numbers are being redone. Please do not quote them.** The first test on a real robot showed that the motor drivers in
> a REV hub coast at low power, where the simulator let them brake. That changes how both libraries stop, so the whole
> comparison is being run again with the corrected simulator.

**In simulation, Lodestar stays 3 to 6 times closer to its path than Pedro Pathing 3.0.2, and arrives up to 5% sooner.** The
5% is on a heavy robot with a tired battery and a slippery floor. There it slides 0.1 inches past the end where Pedro slides
0.8. On a normal day the two are equally fast, and after a hard shove they are about equal.

> **This is simulation.** Neither the numbers nor the ranking have been checked on a real robot yet. The simulator was written
> for Lodestar, too. Everything needed to repeat or challenge the test is in this repository.

Pedro Pathing is a very good library, used on real robots by many teams. It is the one to beat, which is why it is here.

## Staying on the path

![How far the robot strays from its path](../benchmarks/results/off-the-path.svg)

Each bar is the furthest point of a drive, averaged over all drives. On a normal match day Lodestar was closer to the path in
98% of 360 drives.

![Share of drives that stayed this close to the path](../benchmarks/results/every-drive.svg)

The furthest any Lodestar drive strayed on a match day was 0.33 inches. For Pedro it was 1.54 inches.

![One BIOBUZZ drive](../benchmarks/results/along-one-route.svg)

The difference is made in the bends. On straight lines both stay within a quarter inch.

![The four BIOBUZZ routes from above](../benchmarks/results/biobuzz-routes.svg)

## Arriving

![Seconds to arrive and stay there](../benchmarks/results/time.svg)

On a normal day the two are practically as fast as each other. On a rough day Lodestar is 5% faster, because it does not have
to come back after sliding past the end:

![How far the robot slides past the end](../benchmarks/results/past-the-end.svg)

![How far from the end the robot stops](../benchmarks/results/stopping-place.svg)

## Being shoved

![Getting back on the path after a shove](../benchmarks/results/after-a-shove.svg)

Another robot adds 25 inches per second sideways, part way along. No controller can
prevent the first inch and a half, because the tires are already slipping. Lodestar is back within a tenth of an inch after
about half a second.

## Why Lodestar follows more closely

| | Lodestar 0.1.0 | Pedro Pathing 3.0.2 |
|---|---|---|
| In a bend | Calculates the sideways push the bend needs and gives it to the wheels first | Corrects once the robot is already off the line |
| Speed in a bend | Slows down exactly as much as the tires need | Full power, unless you set a limit |
| Braking | Planned from the measured grip of each wheel, and adjusted to the floor | Planned from the braking distance measured during tuning |
| Battery | Every command is corrected for the battery voltage | Its mecanum drive sends the same power whatever the battery |
| Camera | Webcam and Limelight built in, with late pictures replayed, bad ones thrown out, and tags that move | A filter that blends in positions you supply. Reading the camera and sorting out bad sightings is up to you. |
| Tuning | One program, 52 seconds of driving | One guided tuner, 96 seconds of driving in the same simulator |
| Flywheels, lifts, arms, claws | Built in, with guided tuning | Not part of the path follower |

The Pedro column describes the source code of version 3.0.2 and its Quickstart, as of December 2026.

## Where Pedro Pathing is as good or better

- **It is proven.** Teams have won matches with it. Lodestar is new.
- **Speed on a normal day** is the same within 1%.
- **After a shove**, its best settings stray 1.74 inches and Lodestar 1.76. On the longest BIOBUZZ route Pedro strays 1.8 and
  Lodestar 2.8, because Lodestar was already using most of its grip for the bend. The worst single drive was 2.4 inches for
  Pedro and 3.4 for Lodestar.
- **Heading at the end** is a little closer: 0.06 to 0.08 degrees, and 0.06 to 0.12 for Lodestar. Neither would be noticed on a field.
- **More hardware.** It also drives swerve, and reads SparkFun OTOS and OctoQuad sensors. Lodestar only drives mecanum, with
  the odometry wheels listed in [Setup](setup.md#odometry-wheels).
- **More help.** It has a large community, years of examples and a path drawing website.

## All the numbers

Averages over nine routes. "Best settings" are the best of 25 combinations we tried for Pedro (`maxBrakingPower` 1.0 and
`brakeAggression` 1.5).

| | Lodestar | Pedro, as its tuner leaves it | Pedro, best settings we found |
|---|---|---|---|
| **As it was tuned** | | | |
| Seconds to arrive | 1.76 | 1.79 | 1.78 |
| Furthest from the path, in | 0.09 | 0.57 | 0.57 |
| Past the end, in | 0.03 | 0.02 | 0.02 |
| Stops this far from the end, in | 0.05 | 0.15 | 0.16 |
| **Normal match day** | | | |
| Seconds to arrive | 1.79 | 1.82 | 1.81 |
| Furthest from the path, in | 0.12 | 0.56 | 0.56 |
| Past the end, in | 0.05 | 0.06 | 0.11 |
| Stops this far from the end, in | 0.09 | 0.18 | 0.18 |
| **Shoved on the way** | | | |
| Seconds to arrive | 1.85 | 1.88 | 1.86 |
| Furthest from the path, in | 1.76 | 1.94 | 1.74 |
| Past the end, in | 0.08 | 0.07 | 0.12 |
| Stops this far from the end, in | 0.10 | 0.19 | 0.18 |
| **Rough day** | | | |
| Seconds to arrive | 1.96 | 2.12 | 2.07 |
| Furthest from the path, in | 0.15 | 0.52 | 0.51 |
| Past the end, in | 0.13 | 0.84 | 0.82 |
| Stops this far from the end, in | 0.11 | 0.29 | 0.30 |

On a normal match day, route by route:

| Route | Seconds: Lodestar | Pedro, best | Furthest off, in: Lodestar | Pedro, best |
|---|---|---|---|---|
| BIOBUZZ: start to launching spot | 0.74 | 0.75 | 0.08 | 0.14 |
| BIOBUZZ: launching spot to LOADING ZONE | 2.86 | 2.86 | 0.13 | 1.29 |
| BIOBUZZ: LOADING ZONE to far launching spot | 1.64 | 1.65 | 0.13 | 0.42 |
| BIOBUZZ: launching spot to parking | 1.61 | 1.61 | 0.14 | 0.41 |
| 48 inches straight | 1.28 | 1.29 | 0.11 | 0.22 |
| 48 inches sideways | 1.28 | 1.31 | 0.09 | 0.21 |
| S-curve | 2.35 | 2.38 | 0.11 | 0.81 |
| Tight curve | 1.59 | 1.60 | 0.12 | 1.09 |
| S-curve while turning half way around | 2.80 | 2.80 | 0.19 | 0.45 |

Every drive, 1,125 for each of the three columns, is in [`runs.csv`](../benchmarks/results/runs.csv).

## How it was tested

- **Both libraries run their own real code.** Pedro is `com.pedropathing:core:3.0.2` from Maven Central, with its Foresight
  follower and its mecanum mixing.
- **Each is tuned by its own tuner** on the same simulated robot. For Pedro that is the Foresight Tuner from its Quickstart.
- **Both get the same robot, the same Pinpoint readings and the same routes.** Day 17 has the same battery, weight, floor and
  loop times for both.
- **A referee outside both of them** measures where the robot really is, not where it thinks it is. A robot has arrived when it is
  within 1 inch and 2 degrees, slower than 2 in/s, and stays there for a quarter of a second.
- **The simulated robot** has motor currents, a sagging battery, wheels that slip, roller drag, weight shifting, a center of mass
  off to one side, and commands that arrive late. Neither library is told any of those numbers.

| Conditions | Battery | Weight | Floor grip | Loop time | Drives |
|---|---|---|---|---|---|
| As it was tuned | Full | As tuned | As tuned | 10 ms | 45 |
| Normal match day | 12.0 to 13.6 V | -3% to +15% | 0.72 to 0.95 | 8 to 20 ms | 360 |
| Shoved on the way | The same, and a shove of 25 in/s | | | | 360 |
| Rough day | 11.4 to 12.4 V | +15% to +35% | 0.58 to 0.75 | 20 to 40 ms | 360 |

## Repeat it

```
git clone https://github.com/rejatkrishnan/lodestar
cd lodestar
./gradlew -p benchmarks run
```

On Windows, write `.\gradlew` instead. It takes about 20 seconds and needs Java 17 or newer. It writes the charts and tables on this page to `benchmarks/results`.
The code is in [`benchmarks/`](../benchmarks). If you know a fairer way to set up Pedro, please
[open an issue](https://github.com/rejatkrishnan/lodestar/issues).

Pedro Pathing is open source under the BSD 3-Clause license, © 2026 Pedro Pathing. Lodestar is not affiliated with it.
