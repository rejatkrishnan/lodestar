# Dashboard, dry run and simulator

## Open the dashboard

1. Connect a laptop to the robot's Wi-Fi.
2. Open <http://192.168.43.1:8888> in a browser. Nothing needs to be installed.

It is a page on the robot itself, so it works without internet, and only for people on the robot's Wi-Fi. It is there as soon as the robot
has started.

![The Lodestar dashboard: the field with the robot, its planned and its driven path, balls and other robots that its webcam has seen, mechanisms that move, and numbers to change](images/dashboard.png)

> **At a competition, switch it off.** FIRST's rule R704 in the [Competition Manual](https://ftc-resources.firstinspires.org/ftc/game/manual-12)
> doesn't allow pages like this one, or FTC Dashboard and Panels, on a robot's Wi-Fi. Run **Lodestar 6: Web Pages On or Off** on the Driver Station
> and press START. All of Lodestar's pages stay off then, also after the robot has been turned off, until you run it again. INIT alone only shows
> whether they are on, so you can show it to an inspector. Nothing else changes: the numbers that you have saved on the robot still count, and it
> still writes down [every run](runs.md) for you to look at when you are back home.

| Part | What it shows |
|---|---|
| Field | The robot, the way it has driven, the planned paths (dashed), and AprilTags, filled in when a camera sees them. Gray things with a name are those that [`findWayTo(...)`](paths.md#let-the-robot-find-its-own-way) drives around because your code has named them, or because the robot has run into them. Circles are other robots and, in their own colors, balls: that is where a [webcam](cameras.md#a-camera-that-sees-the-floor) has seen them last |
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

- **Save on robot** keeps them for next time, also while the pages are switched off. It works after STOP, too.
- **Back to code** forgets them.
- **Whatever was changed last counts.** If you change a number in your code, the robot forgets the one that you had saved for it.

Your own numbers show up there too:

```java
@Live(min = 0, max = 2, note = "Seconds the intake feeds the launcher")
public double feedTime = 0.8;
```

It works for `double`, `int` and `boolean` fields in `Robot.java` and in your OpModes. Read the field each time you use it,
as in `.timeout(() -> feedTime)`.

## Dry run

Any program on the robot can drive a simulated robot on this page, while the real one doesn't move. So you need no field to see what your last
change does, and nothing can hit a wall. The robot may be on its stand, or still without wheels.

<img src="images/dry-run.png" width="900" alt="A dry run of an autonomous: the blue band at the top, the simulated robot on its path, and its lift and launcher moving">

1. Choose a program at the top of the page, and click **Dry run**. A blue band appears, and the Driver Station says **DRY RUN**.
2. Click **Start**. For driver control, take the gamepads on the Driver Station, as always.
3. Click **Stop**, then **Runs**. That page shows [what it did, and what went wrong](runs.md).

It is the program itself, exactly as it would run in a match. You may have written it [for Lodestar](paths.md) or
[in your own way](own-opmodes.md), in Android Studio, with [OnBot Java](onbot-java.md) or with [FTC Blocks](blocks.md).

- **The simulated robot is made from your tuning.** It is as heavy and as quick as yours, and so are its lifts and launchers. If yours is not tuned
  yet, a typical robot drives, and the page says so.
- **The real one can't move meanwhile.** The program gets motors and servos that are only pretended, and on top of that, FIRST's app holds back
  everything that could move something.
- **A match never begins like that by mistake.** Only this page can begin a dry run, and only one at a time. INIT on the Driver Station always means
  the real robot. If you close the page, the dry run ends after a few seconds.
- **It hits what yours would hit.** The walls, the FLOWERs and the frame of the HIVE are solid. If your autonomous drives into one of them, the page
  says where and when.
- **Names are checked, too.** If your code asks for a motor that is not in the robot configuration, the page says so, and the dry run goes on.
- **The sensors are the real ones,** both [those in `Robot.java`](mechanisms.md#sensors) and those that your code gets by itself. Hold something in
  front of a color sensor, and your program sees it. Nothing else touches the simulated robot: there are no balls and no other robots.
  [The simulator](#the-simulator) has both.
- **What your code keeps in `static` variables stays,** as after any other run. Does your autonomous leave its last place there for driver control?
  Then a dry run does that, too. Switch the robot off and on, or run the real autonomous again, before you rely on it.

Auto Tune, Calibrate Camera and Tune Mechanisms are not in the list, because they measure the real robot.

## The simulator

It runs your real OpModes on your computer, with motors, battery, slipping wheels, cameras and mechanisms simulated. Unlike a dry run, it needs no
robot at all. It takes your code as soon as you save it, and your keyboard can be a gamepad.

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
3. **Push the robot** and **Tip red HIVE** show how it copes. **Other robots** puts three of them on the field, which is good for trying
   [safe mode](teleport.md#safe-or-aggressive). They brake for yours, which not every driver does. **Balls** puts 28 on the floor, so that you can
   try [how the robot picks them up](teleport.md#picking-up-balls). They roll, and the intake takes them if it runs. Click a button again, and they
   are gone.
4. Is there a [sensor](mechanisms.md#sensors) in your `Robot.java`? Its tile has a button, **Cover**, which holds a hand in front of it. One that
   counts balls also sees the simulated ones.
5. Is there a camera in your `Robot.java`? Then start driver control first and turn the robot toward a HIVE. It
   [finds out where it is](cameras.md#in-driver-control).

The solid robot is where it really is, and the outline is where it thinks it is. The gray squares are other robots, and the circles are where
a camera of yours has seen them last. It is the same with balls: faint is where they really are, and in full color with a ring are those that your
robot knows of.

Click **Paths** at the top to [draw your paths](paths.md#draw-it-in-your-browser) on the field, and **Runs** to see
[what the robot did](runs.md) in the last runs.

**Let it drive your own robot.** On the robot's dashboard, click **Copy the line** under **Calibration**, and paste it into `Robot.java`. From then
on, the robot in the simulator is as heavy and as quick as yours, with your lifts and launchers. Until then it is a typical one, and mechanisms
that you have not tuned yet move with made-up numbers.

The simulator is good for checking routes, order and timing. It can't tell you whether your launcher hits, or how well your intake works. The walls,
the FLOWERs and the frame of the HIVE are solid there, too. If an autonomous drives into one of them, the page says so at its end:

```
After 4.2 s, the robot drove into the HIVE frame at 38 in/s. It was at x -20.1, y 14.3 then.
```

It lists every OpMode that uses your `Robot.java`, [also those that you have written in your own way](own-opmodes.md#try-it-in-the-simulator). If
one is missing, the terminal says which files the simulator had to leave out, and why. The rest runs without them.

**After a change, try every autonomous at once:**

```
.\gradlew simulator:autos      (Windows)
./gradlew simulator:autos      (Mac and Linux)
```

This drives each of them once, without the page. In a few seconds you see how long each one takes, where it ends, what it drove
into, and what went wrong on the way. Only those that don't extend `LodestarAuto` take as long as on a robot.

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
