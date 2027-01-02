# Lodestar with FTC Blocks

[FTC Blocks](https://ftc-docs.firstinspires.org/programming_resources/blocks/Blocks-Tutorial.html) is FIRST's editor in which you snap a
program together. Lodestar brings its own blocks for it: driving to a place, paths that you draw with the mouse, launchers and lifts, cameras,
and driver control. You upload one file to the robot, and they are there. There is no Java to write and nothing to install, so a Chromebook
is enough.

<img src="images/blocks-toolbox.png" width="900" alt="The Blocks editor. Java Classes has six groups of Lodestar, and Auto shows driveTo, face and findWayTo">

> **New in 0.25.0.** Nobody has tried it on a real Control Hub yet. Instead, FIRST's own Robot Controller app ran on a computer, in Google's
> emulator with the Android version of a Control Hub. Everything on this page worked there, with a simulated robot. If something is
> different on your robot, [tell us](https://github.com/rejatkrishnan/lodestar/issues).

## 1. Put Lodestar on the robot

You need a Control Hub, or a robot phone with Android 7 or newer. Its Robot Controller app has to be version 12.0 or newer.
[How to update it](https://ftc-docs.firstinspires.org/ftc_sdk/updating/rc_app/Updating-the-RC-App.html)

1. **Download** [lodestar.zip](https://github.com/rejatkrishnan/lodestar/raw/main/download/lodestar.zip) and unzip it. Then connect to the
   robot's Wi-Fi.
2. **Open <http://192.168.43.1:8080>** and click **OnBotJava** at the top. You won't write any Java there. It is just the page where a robot
   takes in a library.
3. **Upload the library.** Click **Upload Files**, the arrow that points up, and choose the file `lodestar-….jar`. The robot has to translate
   it, which can take a few minutes. Wait until the **Close** button appears.
4. **Upload the first programs.** Click **Blocks** at the top, then **Upload OpMode**, and choose `Robot Setup.blk` in the folder
   `for Blocks`. Click **Blocks** again, and do the same with the other three files.

Open one of them. On the left, under **Java Classes**, are the new blocks. Point at a block to read what it does.

| Program | What it is |
|---|---|
| `Robot Setup` | What your robot is made of. All other programs look it up there |
| `Drive RED` | Driver control |
| `RED audience side`, `RED far side` | A base autonomous for each side of the [BIOBUZZ](biobuzz.md) field |

## 2. Say what your robot has

Open **Robot Setup**.

<img src="images/blocks-robot.png" width="600" alt="The program Robot Setup: motors, pinpoint, size, launcher and save">

- **motors** are the four drive motors. Write their names as they are in the robot configuration. You do not need to know which ones run
  backward. Does your robot have [plain wheels](setup.md#plain-wheels) instead of mecanum wheels? Then put the block **tank** in its place.
- **pinpoint** says how the robot finds out where it is. Does yours have something else? Click that block, press **Delete**, and put another
  one in its place:

  | Your robot has | Block |
  |---|---|
  | A goBILDA Pinpoint with two odometry wheels | `pinpoint` |
  | A SparkFun OTOS | `otos` |
  | Two odometry wheels, plugged into encoder ports of motors | `twoWheels` |
  | Three of them | `threeWheels` |
  | Nothing like that | `driveEncoders`. It works, only [less exactly](setup.md#no-odometry-wheels) |

  [How to connect each one](setup.md#odometry-wheels). Are the wheels not from goBILDA? Then add `otherWheels`, too.
- **size** is the length and the width of the robot, with everything that sticks out.
- **A launcher, a lift, an arm, a turret or a camera?** Add its block. If servos move the lift, the arm or the turret, add the block **servos** for
  it, too. An intake, a claw and other servos don't belong here. For them, use FIRST's own blocks under **Actuators**, as always.
- **save** comes last.

Click **Save OpMode**. On the Driver Station, choose **Robot Setup** in the TeleOp list and press **INIT**. It says **YOUR ROBOT IS SAVED**, or
what is wrong, such as a name that is not in the configuration. You don't have to press START.

> **Have you changed something in it?** Click **Save OpMode**, and press INIT for it once more. Your other programs go by what it said the last
> time. If you forget it, the Driver Station reminds you.

## 3. Tune

The TeleOp list now has seven programs of Lodestar. Put the robot on a clear strip of the floor and run **Lodestar 1: Auto Tune**. After about
a minute it says **DONE**. [What to look for](first-test.md#4-auto-tune-1-minute)

Go on with [Test Drive and Test Path](first-test.md#5-test-drive-5-minutes). For a launcher, a lift, an arm or a turret, run
[Lodestar 5: Tune Mechanisms](tuning.md#mechanisms). Before a match, **Lodestar 7: Check Robot** finds [loose cables](check.md) in about a minute.

Do the other guides tell you to write something into `Robot.java`? Then look for a block with that name in `lodestar.MyRobot`, or change the
number on the [dashboard](dashboard.md#change-numbers-while-the-robot-runs) and press **Save on robot**.

## 4. Drive

Run **Drive RED**. Stand at the red wall, with the robot facing away from you.

<img src="images/blocks-drive.png" width="640" alt="The program Drive RED: a loop with aimAt while Y is pressed, driveWithSticks, findWayTo for X, and resetForward for Back">

| Gamepad 1 | What the robot does |
|---|---|
| Left stick | Moves. Up is always away from you, whichever way the robot faces. With [plain wheels](setup.md#plain-wheels), up is where its front points |
| Right stick | Turns |
| Left bumper | Goes slowly |
| Y | Points at your HIVE while you drive around |
| X | Drives to the launching spot by itself, around the HIVE if that is in between, until you move a stick |
| Back | Understands that its front points straight away from you now, in case "up" is not up any more |

Y and X only do something once the robot knows where it is: after an autonomous, or as soon as its camera has seen a tag. The Driver Station
says so if it doesn't.

Put your own mechanisms where the comment says TODO.

## 5. Draw your paths

You drag the points of a path on a picture of the field, and one block drives it.

1. Open <http://192.168.43.1:8888/paths>, and choose **Paths for FTC Blocks** at the top.
2. Choose a path and drag its points. The robot is drawn as large as you said. The page says how long the path takes, and it
   [warns you](paths.md#draw-it-in-your-browser) when the robot would touch a wall or the HIVE frame.
3. Click **Save**. The next program that you start drives the new path. There is nothing to build.

<img src="images/blocks-paths.png" width="900" alt="The path maker with the paths of a Blocks team: the field, the path to the loading zone, and its points">

The eight paths of the two base autonomous programs are there already. For one of your own, click **New path** and give it a name. The block
`lodestar.MyPath.driveDrawn` drives it when you write that name into it. If there is no such path, the Driver Station says so at INIT.

**Keep a copy.** The paths are only on the robot. Click **Show code**, then **Copy all**, and save the text somewhere. When you paste it there
again, all paths are back.

## 6. Your autonomous

Open **RED audience side**. As it stands, it only drives, and it has a comment wherever your mechanisms come in. With a launcher and an intake,
it could begin like this:

<img src="images/blocks-auto.png" width="500" alt="An autonomous: startAtPath, waitForStart, spin, driveDrawn, spin, driveDrawn, waitUntilInchesLeft and waitUntilThere">

- **startAtPath** comes first. It gets the robot ready and says that it stands where this path begins. So place it exactly there.
- **waitForStart** shows **WAIT** on the Driver Station until the gyro has calibrated, then **READY**. Take your hands off the robot meanwhile.
- **driveDrawn** drives a path that you have drawn, and holds the robot at its end.
- **wait until it is there** says when the next block has its turn. With `true`, that is when the robot has arrived. With `false`, it is right
  away, while the robot still drives. That is how the intake in the picture gets switched on 20 inches before the end of the path.
- **spin** has the same switch. The first one only gets the launcher going, so that it is fast enough when the robot is there. The second one
  waits until it is. It keeps its speed until you say something else, and a lift keeps its height.

To wait for a while, take `lodestar.Auto.waitSeconds`.

### Try it while the robot stands still

You need no field for that. Open <http://192.168.43.1:8888>, choose your program at the top, and click **Dry run**, then **Start**. It drives a
simulated robot on that page, with the paths that you have drawn, while the real one doesn't move. [More about dry runs](dashboard.md#dry-run)

### For blue

Write and draw everything for **red**. For the blue alliance, choose the program in the list, click **Copy Selected OpMode**, open the copy, and set
**blue alliance** to `true` in its first block. Lodestar turns every place and every path around, so nothing else changes. The same start is then
on the other side of the audience: a copy of RED audience side is **BLUE far side**, and a copy of RED far side is **BLUE audience side**.
`Drive RED` works the same way.

### Without a drawing

You can also write down where the robot has to go. Everything is in inches from the middle of the field, and in degrees.
[Which way is x, and what is heading 90?](paths.md#where-things-are)

| Block | What it does |
|---|---|
| `Auto.startAt` | Instead of `startAtPath`: the place and the heading of the robot when the match begins |
| `Auto.findWayTo` | Finds a quick way to a place by itself, around [everything that stands on the field](paths.md#let-the-robot-find-its-own-way) |
| `Auto.driveTo` | Drives straight to a place and turns to a heading on the way |
| `Auto.turnTo`, `Auto.face` | Turns on the spot, to a heading or toward a place |
| `MyPath.lineTo`, `MyPath.curveTo`, then `MyPath.drive` | A path made of several pieces. It begins where the robot is, and the robot doesn't stop in between |

## Good to know

- **Leave the four drive motors to Lodestar**, and the mechanisms that you have named in Robot Setup, too. When a block of FIRST's gives orders to
  the same motor, the two work against each other. Everything else on the robot is yours, and FIRST's blocks work next to Lodestar's.
- **A mechanism has the name of its motor.** If the robot has only one lift, `lift` will do as well, whatever its motor is called.
- **Tune a lift, an arm or a turret** before you use it. Until then the robot doesn't know how far it may move, so it leaves it alone and says so.
- **Where the robot is** you can show with `lodestar.Place.status`. `Place.distanceTo` helps you choose the speed of a launcher.
- **After a run**, open <http://192.168.43.1:8888/runs>. The page shows what the robot did, and [says in words](runs.md) if something was wrong.
- **At a competition**, run **Lodestar 6: Web Pages On or Off** on the Driver Station once. [FIRST's rules](dashboard.md#open-the-dashboard) don't allow
  Lodestar's web pages there. Run it again when you are back.

## All blocks

Every place, path and heading is written as red sees the field.

**`lodestar.MyRobot`**, only in Robot Setup

| Block | What it says |
|---|---|
| `motors` | The four drive motors of a robot with mecanum wheels |
| `tank` | The drive motors of a robot with [plain wheels](setup.md#plain-wheels): one for each side, or two with a comma in between. Since 0.41.0 |
| `axleAt` | Only if such a robot has omni wheels at one end: where the axle of its rubber wheels is. Since 0.41.0 |
| `pinpoint`, `otos`, `twoWheels`, `threeWheels`, `driveEncoders` | How the robot finds out where it is. It needs one of these |
| `otherWheels` | Odometry wheels that are not from goBILDA: diameter, and encoder ticks in one turn |
| `correctDistance` | Only if the odometry wheels count [a little too much or too little](tuning.md#correct-the-distance) |
| `odometryAt` | Only if the drive wheels are [not in the middle of the robot](setup.md#if-the-drive-wheels-are-not-centered-in-the-frame) |
| `size` | Length and width, with everything that sticks out |
| `webcam`, `limelight` | A [camera](cameras.md), and where its lens is. You can have several |
| `launcher` | A flywheel. 28 ticks is right for a goBILDA motor without a gearbox |
| `lift`, `arm`, `turret` | A mechanism that holds a place. Several motors? Write all names with commas in between |
| `servos` | Only if [servos move one of these three](mechanisms.md#moved-by-servos), and not motors: which one. Since 0.38.0 |
| `encoder` | Only if one of them has [an encoder of its own](mechanisms.md#an-encoder-of-its-own). Continuous servos need one. Since 0.38.0 |
| `maxAcceleration` | Only if the robot tips, or lifts its wheels |
| `responsiveness` | Only if the robot shakes |
| `noCableCheck` | Only if the robot stops and [pushes back and forth](troubleshooting.md#it-drives-but-not-well) without a reason |
| `noDashboard` | Switches Lodestar's web pages off for good. For a competition, [Lodestar 6](dashboard.md#open-the-dashboard) on the Driver Station is easier |
| `save` | Looks whether all of that is there, and saves it |

**`lodestar.Auto`**

| Block | What it does |
|---|---|
| `startAtPath`, `startAt` | The first block: where the robot stands, and for which alliance it drives |
| `waitForStart` | Waits for START, and shows whether the robot is ready |
| `findWayTo` | Finds a quick way to a place by itself, [around the HIVE and everything else](paths.md#let-the-robot-find-its-own-way). Since 0.28.0 |
| `driveTo`, `turnTo`, `face` | Drives straight to a place, turns to a heading, turns toward a place |
| `squareUp`, `squareUpInCorner` | Lays the robot flat against the nearest wall, or both walls of a corner, so that it [knows its exact place again](paths.md#take-the-exact-place-from-a-wall) |
| `waitUntilThere`, `waitUntilInchesLeft` | Waits for the last drive, or until it has only so many inches left |
| `isDriving`, `inchesLeft` | The same as a question, for a loop of your own |
| `waitSeconds` | Waits, while everything else goes on |
| `limitSpeed` | No faster than this from now on. 0 takes the limit away |
| `stop` | Lets go of the wheels |

**`lodestar.MyPath`**

| Block | What it does |
|---|---|
| `driveDrawn` | Drives a path that you have drawn |
| `lineTo` | A straight piece to this place |
| `curveTo` | A curved piece. It bends toward the first place and ends at the second one |
| `faceForward`, `faceBackward` | On the piece before it, the front or the back looks where the robot drives |
| `maxSpeed` | No faster than this on the piece before it and on all that follow |
| `drive` | Drives all pieces since the last path |

**`lodestar.DriverControl`**

| Block | What it does |
|---|---|
| `getReady` | The first block: for which alliance it drives. The robot goes on from where the autonomous has left it |
| `driveWithSticks` | Drives with gamepad 1. Put it into the loop |
| `aimAt` | The front points at a place while you drive. Put it into the loop, for example inside of an `if` with a button |
| `robotCentric` | From now on, up on the stick is where the front points |
| `resetForward` | The front points straight away from the driver right now |

**`lodestar.Mechanisms`**

| Block | What it does |
|---|---|
| `spin` | Brings a launcher to a speed, in turns per minute, and holds it |
| `moveTo` | Moves a lift to a height in inches, or an arm or a turret to an angle in degrees, and holds it there |
| `byHand` | Moves one of them with a stick, and holds it where you let go. Put it into the loop |
| `off` | Switches a launcher off |
| `isReady` | Whether a launcher has its speed, or whether the others are where they should be |
| `position`, `rpm` | Where it is, or how fast it turns |

**`lodestar.Place`**

| Block | What it does |
|---|---|
| `x`, `y`, `heading` | Where the robot is, and which way it faces |
| `distanceTo` | Inches from the middle of the robot to a place |
| `isKnown` | Whether anybody has said where the robot is, or a camera has found out |
| `set` | Tells the robot where it is |
| `status` | One line for the Driver Station |

## If it does not work

| You see | Do this |
|---|---|
| No `lodestar` under **Java Classes** | Go back to the list of programs and open yours again. Still not there? Then the library is not in `ExternalLibraries` on the **OnBotJava** page. Upload it. |
| "Lodestar does not know your robot yet" | Press INIT for Robot Setup once. |
| "You have changed …" | You have changed Robot Setup, but not pressed INIT for it since then. |
| "There is no motor called …" | This name is not in the robot configuration. The message lists the ones that are. |
| "You have no path called …" | Check the name in the block. The message lists the paths that you have. |
| "Your robot has no mechanism called …" | Add it to Robot Setup, save, and press INIT for that once. |
| "The robot is not ready for …" | Your program needs `Auto.startAtPath`, `Auto.startAt` or `DriverControl.getReady` as its first block. |
| <http://192.168.43.1:8888> does not open | It is there once you have pressed INIT for Robot Setup. Is the laptop on the robot's Wi-Fi? Press INIT for **Lodestar 6** on the Driver Station: it says whether the pages are switched off. |
| Anything else | [Every message and what to do about it](troubleshooting.md) |

## Update to a newer version

1. Open <http://192.168.43.1:8080>, click **OnBotJava**, click the old `lodestar_….jar` in the folder `ExternalLibraries`, then **Delete File**.
2. Upload the `.jar` of the [newest download](https://github.com/rejatkrishnan/lodestar/raw/main/download/lodestar.zip).

That is all. Your programs, your robot, its tuning and your paths stay as they are. [What is new](../CHANGELOG.md) says when it is worth running
Auto Tune again.

## Keep a copy of your programs

They are only on the robot. So download them from time to time: choose them all in the list, and click **Download Selected OpModes**.

## Do you want to go on to Java?

Your tuning and your paths go with you. **Show code** in the path maker gives you every path as a line of Java, ready for an
[autonomous in Java](paths.md#make-a-path). Describe the robot in `Robot.java`, either [with OnBot Java](onbot-java.md) or
[in Android Studio](setup.md). As soon as it is there, all programs go by that one, and those with blocks still work.

**Export to Java** in the Blocks editor works, too. Only don't call a program Auto, My Path, My Robot, Driver Control, Mechanisms or Place, because
then its class has the same name as one of Lodestar's.
