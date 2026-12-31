# Performance

How exactly does Lodestar drive, how quickly, what happens when a part of the robot fails, and how does it compare with **Pedro Pathing** and
**Road Runner**, the two best-known path libraries in FTC?

> **Two kinds of numbers are on this page, and each one says which kind it is.**
>
> **Simulation:** all three libraries ran their own code on the same simulated robot, on the same days. We wrote that simulator for Lodestar.
>
> **Real robot:** one robot, one night, and an early version of Lodestar. The other two have not driven that robot. So who is better on a real
> field is still open. [Race them on your robot](docs/race.md) and tell us.

## At a glance

In simulation, on a normal match day: the battery, the weight, the floor and the loop times are a little different each time. 360 drives for each
library. Pedro and Road Runner have the best settings that we could find for them, unless it says something else. Where something is broken, they
have the settings that did better.

| | Lodestar | Pedro Pathing 3.0.2 | Road Runner 1.0.1 |
|---|---|---|---|
| Furthest from the path, average | **0.12 in** | 0.45 in | 0.47 in |
| Furthest from the path, worst drive | **0.34 in** | 1.18 in | 1.99 in |
| Stops this far from the end | **0.14 in** | 0.27 in | 0.22 in |
| Time for a drive | **1.79 s** | 1.85 s | 1.84 s |
| … as each one's own tuner or guide leaves the robot | **1.79 s** | 1.87 s | 2.80 s |
| … on a rough day: heavy robot, tired battery, slippery floor | **1.99 s** | 2.30 s | 2.07 s |
| 48 inches straight ahead | 1.26 s | **1.23 s** | **1.23 s** |
| The Pinpoint stops answering half way: ends this far from its goal | **0.7 in** | 44 to 51 in | 30 in |
| Two drive motors have each other's cables: drives that arrive | **378 of 378** | 61 of 378 | 44 of 378 |
| Driving until the robot is tuned | **54 s** | 91 s | 466 s |

[All results, how they were measured, and where the other two are as good or better](docs/comparison.md)

## Software

### Following a path (simulation)

![How far the robot strays from its path](benchmarks/results/off-the-path.svg)

![Share of drives that stayed this close to the path](benchmarks/results/every-drive.svg)

![Seconds to arrive and stay there](benchmarks/results/time.svg)

After a shove from another robot, all three are about equally good.

### In a BIOBUZZ match (simulation)

The other two are made for any season, and leave this season's game to your team. Lodestar brings programs for it:

| | What it does in simulation |
|---|---|
| [The smart autonomous](docs/smart-auto.md) | Plans for itself, and launches into the opening of the HIVE that is up. For a robot that also takes balls from the FLOWERs, and with 85% of its shots going in: 43.0 points in 30 seconds without a camera, and 45.6 with one webcam that looks up at the HIVE |
| [Teleport](docs/teleport.md) | One button in driver control, and the robot drives to where it can launch soonest, and launches. From anywhere on an empty field it gets there in 2.0 seconds on average |
| … in safe mode, among three other robots | If they are parked, it drives into one of them in 6 of 1,200 trips with one webcam, instead of in almost every 2nd. If they drive around, in every 14th. It takes 4.1 seconds instead of 2.5 among parked robots, and 5.1 among others that drive |
| [Picking up balls](docs/teleport.md#picking-up-balls) | Hold one button, and the robot collects the balls that its webcam sees, drives to its launch place, launches, and begins again. In matches of two minutes it launched 50 balls alone on the field, and 30 among three other robots. One with room for 9 balls and [a sensor that counts them](docs/teleport.md#count-them-with-a-sensor) had more than the 4 that the rules allow in 1 of 944 rounds. How balls roll and how well an intake works are guesses there |
| [Its own way around things](docs/paths.md#let-the-robot-find-its-own-way) | Of 3,000 ways from anywhere to anywhere, none touched the frame of the HIVE or a FLOWER |
| Slowing down before the HIVE when you drive by hand | With the sticks held in any direction for 2.5 seconds, the robot touches the frame or a FLOWER half as often, at 8 inches per second instead of 32 |

### From an edit to the robot (emulator)

| Android Studio | A small edit, until it is on the robot |
|---|---|
| **Run**, as in every FTC project | 90 seconds |
| [**Push**](docs/push.md), with Lodestar | **10 to 13 seconds**, 3 of them to build the app |

Measured with FIRST's own Robot Controller app on an emulated Control Hub, which is much slower than a real one. Nobody has measured it on a real
one yet. Pedro Pathing and Road Runner don't bring anything for this. But there is a library that does the same for any FTC project,
[Sloth](https://github.com/Dairy-Foundation/Sloth).

### Getting started

| | Lodestar | Pedro Pathing | Road Runner |
|---|---|---|---|
| Tuning the drivetrain | One program, and one button | One guided tuner | Seven programs, one after the other |
| Numbers that you find by trying | None | None. Two settings for braking are worth a try | The feedforward `kA`, up to six gains, and the limits for speed and acceleration |
| Which motor sits at which wheel, and which way it turns | It finds out, and asks you at most twice which way it has just driven | It spins each motor and asks you | You look at each motor, and correct your code |
| Launchers, lifts, arms and turrets | Work before they are tuned, and one program tunes them | Not part of it | Not part of it |
| Pages in your browser | A dashboard, a path maker, and what went wrong after each run | A page for tuning. Other teams have made more | Its quickstart brings FTC Dashboard along |

Lodestar works in Android Studio, [OnBot Java](docs/onbot-java.md) and [FTC Blocks](docs/blocks.md). For the last two, a browser is enough.

### How much it computes

In each loop, Lodestar computes for 0.011 milliseconds on the computer of our tests, Pedro for 0.006, and Road Runner for 0.001. A Control Hub is
about 12 times slower. That is still little next to the 5 to 15 milliseconds in which it waits for its sensors and motors.

### How it is tested

- **1502 automatic tests** run after every change, and every autonomous drives in the simulator. The badge at the top of the
  [front page](README.md) shows the last result.
- **On the Android of a Control Hub:** the tests also pass on the Java machine of Android 7.1, which behaves differently from a laptop's.
- **With FIRST's own software:** complete programs run with FIRST's code for hubs and motors, and in FIRST's Robot Controller app on an emulated hub.
- **At random:** thousands of simulated robots with other wheels, weights, cables and drivers who press anything at any time.

## Hardware

### On a real robot

A robot with a tall launcher and a goBILDA Pinpoint drove Lodestar on the night of December 22 to 23, 2026. That was the version before 0.2.0. These
are all drives of its Test Path program that night. The path is 58 inches long, bends to both sides, and the robot was up to 56 inches per second
fast. The numbers come from the robot's own logs, so they say where it thought it was. Nobody has measured it from outside.

| | First run, 22 drives | After another Auto Tune, 16 drives |
|---|---|---|
| Furthest from the path, average (worst) | 0.59 in (1.38) | 0.72 in (1.11) |
| Stopped this far from the end, average (worst) | 0.17 in (1.0) | 0.05 in (0.13) |
| Pointed this far from where it should, average (worst) | 0.3 degrees (2.0) | 0.1 degrees (0.3) |
| By eye | A few inches off, and it shook | Back at the same place each time. It still shook, until it corrected more gently for the last 4 drives |

Later that night it finished a whole autonomous: launch 4 balls, collect 4 more in the corner, and launch them.

Not everything went well, and each of these led to a change:

| What went wrong | What Lodestar does since then |
|---|---|
| It shook at the end of its paths. A tall robot rocks on its wheels, about 10 times a second, and its odometry wheels took that for speed | Finds out how quickly the robot rocks, and leaves that out |
| Its front wheels came off the floor when it braked hard | Auto Tune notices that and sets a limit |
| Once it missed its goal by 6 to 8 inches. Somebody had probably touched the robot while the Pinpoint calibrated its gyro, in the quarter second after INIT | Calibrates only while nobody touches the robot, and says READY after that. It corrects what is left at every stop |
| It turned a little to the left each time it set off, because its frame is slightly twisted | Learns how much each wheel pushes, and steers against it |

**Since that night, everything new has only been simulated.** The simulated robot has been corrected with the logs of the real one. It needs the
same volts to roll, to strafe and to turn, within 8%.

### When a part fails (simulation)

![How far from its goal the robot ends up when a part fails](benchmarks/results/broken-parts.svg)

| What fails | What Lodestar does |
|---|---|
| The Pinpoint, or one of its wheels | Goes on by the encoders of its drive motors and the gyro of the Control Hub. Their cables have to be plugged in |
| The hub with the odometry has no power for a moment | Works out how far it has rolled in the meantime, and goes on |
| A drive motor | Finds out which one, and drives with the other three |
| Two drive motors have each other's cables | Stops, tries its wheels for a second, finds out which ones, and drives on |

The Driver Station names the part, so that you can fix it before the next match. [More about these drives](docs/comparison.md#when-the-pinpoint-fails)

### What it runs on

| | Lodestar | Pedro Pathing 3.0.2 | Road Runner 1.0.1 |
|---|---|---|---|
| Drivetrain | Mecanum | Mecanum, swerve | Mecanum, tank |
| goBILDA Pinpoint | Yes | Yes | Yes |
| Two or three odometry wheels at a hub | Yes | Yes | Yes |
| SparkFun OTOS | Yes, not tried on a real robot yet | Yes | Yes |
| DigitalChickenLabs OctoQuad | No | Yes | Yes |
| No odometry wheels, only the drive motors | Yes, less exact | No | Yes |
| Webcam with AprilTags, Limelight | Built in, not tried on a real robot yet | You read the camera yourself | You read the camera yourself |

A Control Hub is enough. With an Expansion Hub, plug the drive motors and the odometry into the Control Hub.

### How quick the loops are

| | Loops per second |
|---|---|
| Real Control Hub, version of December 22, robot stands | 95 |
| Real Control Hub, version of December 22, robot drives | 60 to 90 |
| Since 0.6.0 it asks and tells the hub less. In our tests with FIRST's code for hubs that comes to | about 110 while it drives. Not measured on a real one yet |

## What nobody has tried on a real robot yet

Everything since version 0.2.0. That includes teleport, picking up balls, the smart autonomous, cameras, finding its own way, Push, everything that a
robot does when a part fails, tuned launchers, lifts and arms, and OnBot Java and FTC Blocks. If you try one of these, please
[tell us how it went](https://github.com/rejatkrishnan/lodestar/issues), and attach the file of the run. Start with
[your first robot test](docs/first-test.md).

## Repeat it

```
git clone https://github.com/rejatkrishnan/lodestar
cd lodestar
./gradlew -p benchmarks run              # the drives of the three libraries, about two minutes
./gradlew -p benchmarks lostPinpoint     # the parts that fail, about two minutes
./gradlew lodestar:test                  # all tests, about four minutes
./gradlew simulator:autos                # every autonomous once
```

On Windows, write `.\gradlew`. You need Java 17 or newer. How the race was set up, what each library was given, and every single drive are in the
[comparison](docs/comparison.md#how-it-was-tested).
