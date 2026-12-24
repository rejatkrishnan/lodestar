# Race it against Pedro Pathing on your robot

Our [comparison](comparison.md) is a simulation. These two programs check it on a real robot. The first one lets Pedro Pathing's own
tuner measure your robot. The second one drives the same path with Lodestar and with Pedro Pathing, in turns, and shows who stayed
closer to the line and who arrived sooner. Both together take about ten minutes.

## Before you begin

- The robot has been tuned with **Lodestar 1: Auto Tune**, and **Lodestar 3: Test Path** drives well. You need Lodestar 0.7.0 or
  newer.
- You have a clear strip of the floor, 4 tiles long and 2 tiles wide, and a charged battery. On a complete BIOBUZZ field, that is
  beside the HIVE.
- **Is your robot tall?** Pedro Pathing's tuner drives and brakes as hard as the motors can. If Auto Tune told you that the wheels
  leave the floor, the first program says so again. Stay close to the STOP button, or skip it.

## Add it to your project

1. Copy the folder [`benchmarks/race`](../benchmarks/race) from this repository to
   `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/race` in your project. If you do not have the repository on your computer,
   choose **Code > Download ZIP** at the top of its page on GitHub.
2. Add this line to `dependencies` in `build.dependencies.gradle`, and click **Sync Now**. If you use Pedro Pathing 3 already, you
   have it.

   ```groovy
   implementation 'com.pedropathing:core:3.0.2'
   ```

3. Is your `Robot.java` in another package than `org.firstinspires.ftc.teamcode`? Then change its `import` in `Race.java` and
   `TunePedro.java`.

Try it on your laptop first. In the [simulator](dashboard.md#the-simulator), choose **Race 2: BIOBUZZ path**, and press Init and
Start. There is nothing to tune there.

## Drive it

**1. Race 1: Tune Pedro Pathing.** Put the robot in the middle of the strip, so that it looks along it. On a BIOBUZZ field, leave a
good foot between the robot and the frame of the HIVE. Press INIT, wait for READY, and press START. The robot drives for two minutes.
Before each of Pedro's measurements, Lodestar drives it to where there is room for the next one.

**2. Race 2: BIOBUZZ path**, or **Race 2: Tight curve**. After INIT it says how much room it needs on each side. Any clear floor will
do. On a BIOBUZZ field, both start with the back of the robot to the audience:

| | The middle of the robot is |
|---|---|
| BIOBUZZ path | where a red robot launches: x 44, y -12.75 |
| Tight curve | on the crossing of the seams between HIVE and red wall: x 0, y -47 |

Put a piece of tape beside one corner of the robot, and press START. Each of them drives five times. Lodestar drives the robot back
to the start each time, whoever drove there.

The robot should come back to the tape every time. If it does not, its odometry wheels slip or are not set up well. Then the numbers
do not say who is better. See [Tuning](tuning.md).

## Read the result

The Driver Station shows something like this. These numbers are from the simulator:

```
DONE. This is the average of each one's 5 drives:
Lodestar: 0.08 in off the path, 0.08 in past the end, stops 0.09 in from it, 3.03 s
Pedro Pathing: 1.02 in off the path, 0.09 in past the end, stops 0.20 in from it, 3.07 s
Pedro Pathing, braking harder: 0.86 in off the path, 0.15 in past the end, stops 0.17 in from it, 3.01 s
```

**Off the path** is the furthest that the robot strayed from the line in each drive. **Past the end** is how far it slid beyond the
last point before it came back. The seconds end when the robot has arrived and stays there.

A table with every single drive is on the robot, in `sdcard/FIRST/lodestar/logs`. Its name ends in `-race`, and
[this is how to get it](runs.md#the-table-behind-it). The [page of the runs](runs.md) shows the lines that the robot drove.

**Did you race?** Please [open an issue](https://github.com/rejatkrishnan/lodestar/issues) with the table, also if Pedro Pathing
was better. The first real numbers matter more than all of our simulations.

## Is it fair?

- **Both run their own code**, on the same robot, with the same wheels, motors, odometry and battery. Lodestar only passes on the
  numbers that Pedro Pathing wants to give the motors.
- **Pedro Pathing is tuned by its own tuner**, a copy from its Quickstart. It races twice: once as the tuner leaves it, and once with
  the braking that was best for it in our simulations (`maxBrakingPower` 0.7 and `brakeAggression` 1.5).
- **They take turns.** Every other round goes in the opposite order, so a battery that gets weaker is the same for everybody.
- **Both are measured in the same way.** A robot has arrived when it is within 1 inch and 2 degrees of the end and slower than
  2 inches per second, and stays so for a quarter of a second. A drive that takes more than 8 seconds or strays more than 18 inches
  has failed.
- **Cameras are off.** Both go by the odometry wheels alone.

One thing it cannot see: everything is measured with the robot's own odometry wheels. Where they are wrong, they are wrong for both.
That is what the tape is for.

## With your own path and your own tuning

Add a class like this one to the folder. The path is written for both libraries at once:

```java
@TeleOp(name = "Race 2: My path", group = "Race")
public class MyRace extends Race {
    public MyRace() {
        super(Route.of("My path", Pose.of(-30, 0, 0), 90,   // the start, and which way the robot faces at the end
                new double[] {0, 0},                        // straight to (0, 0)
                new double[] {30, 0, 30, 30}));             // bend toward (30, 0), end at (30, 30)
    }

    @Override
    protected Algorithm yourPedroPathing() {
        return new Foresight(Constants.foresightConfig);    // only if you have tuned Pedro Pathing yourself
    }
}
```

With `yourPedroPathing()`, your own numbers race as well, and you can skip **Race 1**.
