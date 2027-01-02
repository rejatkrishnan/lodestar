# Setup

This page is for Android Studio. If you program in the browser, set Lodestar up [with FTC Blocks](blocks.md) or
[with OnBot Java](onbot-java.md) instead. With OnBot Java, what `Robot.java` says [is the same](#describe-your-robot).

## Start a new project

1. Install [Android Studio](https://developer.android.com/studio), Narwhal 3 or newer.
2. Clone `https://github.com/rejatkrishnan/lodestar`, or press **Code > Download ZIP** on GitHub and unpack it.
3. In Android Studio, choose **File > Open** and pick the folder. Wait for the sync to finish. The first one takes a
   few minutes, because it downloads the FTC SDK.
4. Edit `Robot.java`, then press Run, with **TeamCode** chosen next to the button. From the second time on, choose [**Push**](push.md) there. It
   only sends your own code to the robot, so an edit is there within seconds.

Android Studio may ask a few things the first time:

| It says | Do this |
|---|---|
| Sign in to Android Studio | Press **Skip for now**. |
| Install missing SDK package, or Android SDK Platform 30 | Click the link. The FTC SDK needs it. |
| Project update recommended: Android Gradle plugin | Ignore it. FIRST chose this version. |
| Migrate to Gradle Daemon toolchain | Press **Ignore**. |

It is FIRST's own FTC SDK 12 project with a few folders added. `lodestar` is the library, `simulator` is for your computer, and `push` is what is
behind the button.

### More than one robot

Do you have two robots, or last year's one for practice? Give each of them a folder in `robots`, such as `robots/practice-robot`, with its own
`Robot.java`, `Tuning.java`, `DriverControl.java` and autonomous programs. The last line of `gradle.properties` says which of them is built, for
example `robot=practice-robot`. Press **Sync Now** after you have changed it. With a `#` in front of that line, you get the programs in `TeamCode`.

[`robots/biobuzz-robot`](../robots/biobuzz-robot/README.md) is the whole code of a real robot, to look at and to take ideas from.

## Add Lodestar to a project you already have

Your project must use FTC SDK 12.0 or newer.

1. In `build.dependencies.gradle`, add the marked lines:

   ```gradle
   repositories {
       mavenCentral()
       google()
       maven { url = 'https://raw.githubusercontent.com/rejatkrishnan/lodestar/main/maven' } // add this
   }

   dependencies {
       // ...the lines that are already there...
       implementation 'io.github.rejatkrishnan:lodestar:0.40.1'                              // and this
   }
   ```

2. Copy [`Robot.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java) and
   [`Tuning.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Tuning.java) into your TeamCode folder.
   `Tuning.java` puts the tuning programs on the Driver Station.
3. Press **Sync Now**, then Run.
4. Do you want your later edits on the robot within seconds? [Two more pieces in `TeamCode/build.gradle`](push.md#add-it-to-your-own-project) add
   the **Push** button.

If you want the [simulator](dashboard.md#the-simulator) too, copy the `simulator` folder next to `TeamCode` and add
`include ':simulator'` to `settings.gradle`.

**To update later**, change the version number in that line and press **Sync Now**. [What is new](../CHANGELOG.md) lists the
versions.

**Your programs can stay.** [Two calls](own-opmodes.md) put Lodestar into an OpMode that you already have.

Lodestar brings in no other libraries. It can sit next to Pedro Pathing or Road Runner while you try it.
[Switching](switching.md) shows what your old code becomes.

## If you write code with an AI assistant

Gemini, Copilot, ChatGPT and the others have hardly ever seen a program with Lodestar. So they mix it up with other libraries, and make up methods
that don't exist. [`AGENTS.md`](../AGENTS.md) tells them on one page what there is, with complete programs to copy from.

| Assistant | What to do |
|---|---|
| Gemini in Android Studio | Nothing, if you have cloned this repository. Otherwise copy the file into the top folder of your project. From Android Studio Narwhal 4 Feature Drop on, Gemini [reads it by itself](https://developer.android.com/studio/gemini/agent-files). |
| GitHub Copilot in Android Studio | Copy it to `.github/copilot-instructions.md` in your project. [That is the name](https://docs.github.com/en/copilot/reference/custom-instructions-support) under which its chat looks for it. |
| ChatGPT, Claude, Gemini and others in the browser | Attach the file to your question, or paste its text. Attach your `Robot.java`, too. |

Try whatever it writes in the [simulator](dashboard.md#the-simulator) before it gets on the robot, and check every position yourself: an assistant
has never seen your field or your robot.

## Describe your robot

`Robot.java` is the only file to edit before tuning. Names in quotes are the ones in the robot configuration on the
Driver Station. Capital letters, spaces and signs may differ: `"leftFront"` also finds a motor that is called `Left_Front` there. If the robot has
only one Pinpoint, OTOS, webcam or Limelight, it is found under any name.

```java
public class Robot extends LodestarRobot {
    public final Roller intake = add(new Roller("intake"));
    public final PositionMotor lift = add(PositionMotor.lift("liftLeft", "liftRight"));

    public Robot() {
        motors("frontLeft", "frontRight", "backLeft", "backRight");
        pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
        webcam("Webcam 1");
        game(new Biobuzz());
        size(17, 17);
    }
}
```

| Line | What it says |
|---|---|
| `motors(fl, fr, bl, br)` | The four drive motors. Auto Tune finds out which way each one turns. If the robot has odometry wheels, it also finds out [which one sits at which wheel](tuning.md#if-the-motor-names-are-in-another-order), so they may be in any order. |
| `pinpoint(name, wheel)` | A goBILDA Pinpoint with two odometry wheels. |
| `otos(name)` | A SparkFun OTOS. It looks at the floor and needs no wheels. See [below](#sparkfun-otos). |
| `twoWheels(forward, strafe, wheel)` | Two odometry wheels in motor encoder ports. The Control Hub's gyro gives the heading, and Lodestar takes out how much it creeps. |
| `threeWheels(left, right, strafe, wheel)` | Three odometry wheels in motor encoder ports. The Control Hub's gyro keeps the heading right, and helps out if the left or the right wheel fails. |
| `driveEncoders()` | No odometry wheels. The robot counts how far its drive motors turn. See [below](#no-odometry-wheels). |
| `odometryWheelsAt(left, inFront)`, or `otosAt(inFront, left)` | Only if the drive wheels are not centered in the frame. See [below](#if-the-drive-wheels-are-not-centered-in-the-frame). |
| `webcam(name)`, `limelight(name)` | A camera that looks at the HIVE's tags. [The robot finds out by itself](cameras.md#it-finds-its-camera-by-itself) where it sits, while you drive around. You can have several. |
| `webcam(name, mount)`, `limelight(name, mount)` | The same with [numbers that you have measured](cameras.md#if-you-would-rather-write-the-numbers-yourself). A camera that looks at the floor needs them. |
| `game(new Biobuzz())` | This season's AprilTags, and what stands on the field. `new Biobuzz().launchesFrom(44, -12.75, 180)` also says [where your robot launches from](teleport.md#where-it-launches-from). |
| `size(length, width)` | Inches, measured to the outside, with everything that sticks out. The robot goes by it [between obstacles](paths.md#let-the-robot-find-its-own-way) and [at walls](paths.md#take-the-exact-place-from-a-wall). `size(length, width, height)` is only for a robot that is taller than 29 inches, more than FIRST allows. |
| `intakeWidth(inches)` | Only for a robot that [picks up balls by itself](teleport.md#picking-up-balls): how wide the opening is that they go into. `intakeWidth(12, 180)` if that is at the back. |
| `intakeReaches(inches)` | The same, and only if the roller of the intake [sits further back](teleport.md#picking-up-balls) than the front edge of the robot, or reaches out in front of it. |
| `add(...)` | A mechanism. See [Mechanisms](mechanisms.md). |
| `implements BiobuzzRobot`, in the first line of the class | Only if your robot collects or launches in [a way of its own](smart-auto.md#if-your-robot-works-differently). |
| `noDashboard()` | Turns the dashboard and the other web pages off for good. For a competition, [Lodestar 6 on the Driver Station](dashboard.md#open-the-dashboard) does that without a change in the code. |
| `noCableCheck()` | Never stops the robot to find out whether its cables are mixed up. Only if it does that [without a reason](troubleshooting.md#it-drives-but-not-well). |
| `tuning().grip = 0.5` | One of the few numbers you may want to set yourself. See [Tuning](tuning.md#if-you-want-to-change-how-it-drives). |
| `tuning().maxAcceleration = 160` | Only for a tall robot that still lifts its wheels after Auto Tune. In inches per second squared. |

### Odometry wheels

| Wheel | Write |
|---|---|
| goBILDA 4-Bar pod | `OdometryPod.GOBILDA_4_BAR` |
| goBILDA Swingarm pod | `OdometryPod.GOBILDA_SWINGARM` |
| 35 mm wheel on a REV Through Bore Encoder | `OdometryPod.REV_35_MM` |
| Anything else | `OdometryPod.wheel(diameterInInches, ticksPerTurn)` |

For wheels in motor ports, the name is the motor port the encoder is plugged into. That may be a drive motor's own
port. If nothing else is plugged into the port, add a motor with that name to the configuration. REV Through Bore Encoders belong in the
ports 0 and 3, because in 1 and 2 a hub [can miss some of their ticks](https://ftc-docs.firstinspires.org/tech_tips/tech-tips/tech-tip-hub-tips/tech-tip-hub-tips.html).

**Pinpoint wiring:** the forward wheel goes in the X port and the strafe wheel in the Y port. Connect the Pinpoint to an
I2C port, and choose "goBILDA Pinpoint Odometry Computer" in the configuration.

**With a Pinpoint, also plug in the encoder cables of all four drive motors,** each in the encoder port with the same number as its motor.
If the Pinpoint fails in a match, for example because its plug comes off, or if one of its wheels jams, the drive wheels then stand in, and
the robot finishes its autonomous. Without them it stops, or it runs into a wall. Auto Tune says at the end whether that works. A Pinpoint
leaves those ports free, so this costs nothing. [What that is worth](comparison.md#when-the-pinpoint-fails)

**Is there an Expansion Hub, too?** Then plug the four drive motors and the Pinpoint into the Control Hub, and mechanisms into the other
one. That one hangs on two more cables, and when one of them comes loose, the robot still knows where it is.
[More about that](mechanisms.md#when-a-hub-fails)

The Control Hub may be mounted any way you like. There is nothing to tell Lodestar about it. Just leave its gyro alone: your
own code should not call `resetYaw()`.

### SparkFun OTOS

This sensor looks at the floor like a computer mouse, so it needs no odometry wheels. Write `otos("sensor_otos");` instead of
`pinpoint(...)`, with the name from your robot configuration.

1. Peel the yellow tape off its lens, and screw it on flat. Its lens has to be **10 mm above the tiles**, and 1 mm more or less is fine.
   [SparkFun says](https://docs.sparkfun.com/SparkFun_Optical_Tracking_Odometry_Sensor/hardware_assembly_FTC/) that it cannot see foam
   tiles at all if it is off by more than 3 mm. It does not matter where on the robot it sits or which way it points. Auto Tune finds
   that out.
2. Connect it to an I2C port, and choose "SparkFun OTOS" in the configuration.
3. Plug in the encoder cables of all four drive motors, too, each in the encoder port with the same number as its motor. If the OTOS
   fails in a match, the drive wheels then stand in for it, just as for a Pinpoint.
4. Get a tape measure and some tape for Auto Tune. It [stops twice and asks you](tuning.md#with-a-sparkfun-otos).

**What to expect.** Nobody has tried this with a real OTOS yet, only with a simulated one that makes the mistakes teams report. There, 100
different robots drove 300 paths as quickly as with a Pinpoint. They ended 0.3 inches from the right place on average, and the worst one
1.2. With a Pinpoint it was 0.2 and 0.8. Dark or dirty tiles can make it worse, so wipe its lens before a match. A [camera](cameras.md)
helps this robot, too.

### No odometry wheels

Write `driveEncoders();` instead of `pinpoint(...)`. Lodestar then counts how far the four drive motors turn, and the Control Hub's
gyro gives the heading. Everything else stays the same: paths, commands, cameras and the dashboard.

1. Plug in the encoder cables of all four drive motors, each in the encoder port with the same number as its motor.
2. Get a tape measure and some tape for Auto Tune. It [asks you twice](tuning.md#without-odometry-wheels) how far it has driven.

**What to expect.** Wheels that push always slip a little, so the robot is less sure where it is. We let 120 different simulated robots
drive an autonomous with four paths, 27 feet in all. In the end they were half an inch from the right place on average, about as close
as with a Pinpoint. But the worst one was 2.5 inches off, and 1.3 with a Pinpoint. Expect more on a real field. These things help:

- **A flat frame.** If two wheels across from each other carry less weight, they slip whenever the robot starts, and nothing on the
  robot can notice. With twisted frames it was 1.4 inches on average, and 15 for the worst one.
  [How to check](tuning.md#if-it-says-that-two-wheels-carry-less-weight)
- **A [camera](cameras.md).** When another robot pushes yours, its wheels hardly turn, and only a camera notices.
- **Gentle starts.** `driveEncoders()` also sets `tuning().maxAcceleration` to 110, and no wheel pushes with more than two thirds of
  what it can hold. For quicker drives that end less exactly, write a higher `maxAcceleration` after that line.

If the encoder cable of one motor comes off in a match, the robot goes on with the other three, and the Driver Station names it. If two
motors get each other's encoder cables or each other's power cables after Auto Tune, the robot notices that within a few inches, finds out
which ones, and drives on. But if two motors change places with both cables, it can't tell which two. Then it stops and says so, or it
drives somewhere else without a word. So let it drive Test Path once after every repair.
[Why that is so](how-it-works.md#when-cables-are-mixed-up)

Do you get odometry wheels later? Change that one line and run Auto Tune again. Your paths and programs stay as they are.

### If the drive wheels are not centered in the frame

Auto Tune finds the odometry wheels by spinning, so it measures from the point the robot turns around. That point is then the robot's
position. It is close to the middle of the four drive wheels, but a little nearer to the end where the robot is heavier. If it is not
the middle of your frame, every stop where the robot faces another way than at the start is off by that much. So measure from the
middle of the frame to both odometry wheels, and add one line below `pinpoint(...)`:

```java
odometryWheelsAt(3.0, -6.5);   // the forward wheel is 3 inches left of the middle, the strafe wheel 6.5 inches behind it
```

Right and behind are minus. With three wheels, write the left one, the right one, then the strafe wheel. Without odometry wheels,
write where the middle of the four drive wheels is: `odometryWheelsAt(0, -1.5)` if they sit 1.5 inches too far back. With an OTOS,
measure to its lens and write `otosAt(-3.0, 1.5)` if that is 3 inches behind the middle and 1.5 inches left of it.

From then on the middle of the frame is the robot's position, for starting places, paths and cameras. You do not have to tune again.
**Lodestar 2: Test Drive** says where the robot turns around, so you can check it.

It also helps a robot whose drive wheels are centered, if one end is heavy. In the simulator, 120 robots ended 0.3 inches off after
four paths with this line, and 0.4 without.
