# Dashboard and simulator

## Open the dashboard

1. Connect a laptop to the robot's Wi-Fi.
2. Open <http://192.168.43.1:8888> in a browser. Nothing needs to be installed.
3. Press INIT on the Driver Station.

It is a page on the robot itself, so it works without internet, and only for people on the robot's Wi-Fi. It starts with the first INIT
after the robot was turned on, and stays open from then on.

| Part | What it shows |
|---|---|
| Field | The robot, the way it has driven, the planned paths (dashed), and AprilTags, filled in when a camera sees them |
| Numbers on top | Position, speed, loops per second, the slowest loop, battery, tags in view |
| Driver Station | What your program writes on the Driver Station in [`show`](mechanisms.md#loop-speed) or [`beforeStart`](mechanisms.md#choose-something-before-start) |
| Running now | The commands that are running, and which step they are at |
| Subsystems | Every mechanism, moving as it does on the robot, with buttons and sliders |
| Live values | Every number you can change |
| Charts | Speed and distance from the path. Point at them to read values. |
| Save recording | Everything since INIT as a CSV file, for a spreadsheet |

Mechanisms only move from the dashboard after START.

When the run is over, click **Runs** at the top. That page shows [what the robot did and what went wrong](runs.md).

## Change numbers while the robot runs

Move a slider under **Live values** and the robot uses it at once. A number that differs from your code shows the code's value
next to it.

- **Save on robot** keeps them for next time.
- **Back to code** forgets them.
- When you have found a good value, write it in your code.

Your own numbers show up there too:

```java
@Live(min = 0, max = 2, note = "Seconds the intake feeds the launcher")
public double feedTime = 0.8;
```

It works for `double`, `int` and `boolean` fields in `Robot.java` and in your OpModes. Read the field each time you use it,
as in `.timeout(() -> feedTime)`.

**At a competition**, write `noDashboard()` in `Robot.java`, unless your Competition Manual clearly allows a laptop on the
robot's Wi-Fi.

## The simulator

It runs your real OpModes on your computer, with motors, battery, slipping wheels, cameras and mechanisms simulated.

In Android Studio's **Terminal**:

```
.\gradlew simulator:run        (Windows)
./gradlew simulator:run        (Mac and Linux)
```

If the terminal says it cannot find Java, [press **Ctrl** twice](https://www.jetbrains.com/help/idea/work-with-gradle-tasks.html)
instead, type `gradle simulator:run` and press Enter. That uses the Java inside Android Studio.

Then open <http://localhost:8888>. It is the same dashboard with a few more buttons.

1. Choose an OpMode, press **Init**, then **Start**. Changed your code? Save it and press **Init** again. There is no need to restart
   the simulator. If your code has a mistake, the page shows it with its line, and the simulator keeps the code from before.
2. For driver control, use the keyboard. **W A S D** is the left stick, **Q E** the right one, and the arrows are the dpad.
   **1** to **4** are A, B, X and Y, **5** and **6** the bumpers, **7** and **8** the triggers. The box **Drive the simulated robot**
   says whether the keys are gamepad 1 or 2. Gamepads plugged into your laptop work too, the first one as gamepad 1.
3. **Push the robot** and **Tip red HIVE** show how it copes.
4. Is there a camera in your `Robot.java`? Then start driver control first and turn the robot toward a HIVE. It
   [finds out where it is](cameras.md#in-driver-control).

The solid robot is where it really is, and the outline is where it thinks it is.

Click **Paths** at the top to [draw your paths](paths.md#draw-it-in-your-browser) on the field, and **Runs** to see
[what the robot did](runs.md) in the last runs.

Mechanisms you have not tuned yet move with made-up numbers. The simulator is good for checking routes, order and timing. It
does not know your robot's weight, and it has no game pieces or other robots.

It lists every OpMode that uses your `Robot.java`, [also those that you have written in your own way](own-opmodes.md#try-it-in-the-simulator). If
one is missing, the terminal says which files the simulator had to leave out, and why. The rest runs without them.

**After a change, try every autonomous at once:**

```
.\gradlew simulator:autos      (Windows)
./gradlew simulator:autos      (Mac and Linux)
```

This drives each of them once, without the page. In a few seconds you see how long each one takes, where it ends, and what went
wrong on the way. Only those that don't extend `LodestarAuto` take as long as on a robot.

```
  RED audience side            finished after  9.7 s at x -34.9, y -56.7, heading -90.1
  My auto                      NOT FINISHED after 30 seconds. Still running: [step 2 of 2: wait until]
  My other auto                finished after  5.2 s at x 0.0, y -46.0, heading 89.3
      The robot gave up 3.0 in before it was there: follow Path (44.00, -46.00, 180.0 deg) to (-20.00, -66.00, -90.0 deg), 69 in.
      It had not got any closer for a second, so the program went on with its next step. It stood at the wall. ...
```

**In a project you already had**, copy this repository's [`simulator`](../simulator) folder next to `TeamCode`, and add this line to
`settings.gradle`:

```gradle
include ':simulator'
```

It does not mind Pedro Pathing, Road Runner or other libraries in the same project. When you update Lodestar, copy the
folder again.
