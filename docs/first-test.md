# Your first robot test

Follow this at the robot. It takes about 30 minutes, and you need a charged battery and a clear strip of the floor,
3 tiles long and 2 tiles wide. On a complete BIOBUZZ field, there is one on each side of the HIVE.

> **Keep a finger on STOP.** From step 4 on, the robot drives by itself. STOP on the Driver Station ends it
> at once.

## 1. Check the robot

- [ ] The rollers of the four mecanum wheels form an **X** when you look down from above.
- [ ] The odometry wheels touch the floor and turn freely.
- [ ] **Pinpoint:** the wheel that rolls when the robot drives forward is in its **X** port, and the one that
      rolls sideways is in its **Y** port. Plug in the encoder cables of the four drive motors, too. If the Pinpoint fails in a match, the
      robot [drives on with them](setup.md#odometry-wheels).
- [ ] **No Pinpoint:** the odometry wheels are plugged into encoder ports 0 or 3 if you can. Those two ports
      count fast wheels without missing any.
- [ ] **SparkFun OTOS:** it sits flat, 10 mm above the tiles, and the yellow tape on its lens is gone. Plug in the encoder cables of the
      four drive motors, too. [Why](setup.md#sparkfun-otos)
- [ ] **No odometry wheels:** the encoder cables of all four drive motors are plugged in, each in the port with the same number
      as its motor.

> **Do you use FTC Blocks?** Then the first two steps of [its guide](blocks.md) take the place of steps 2 and 3. Later on, where you read
> `Robot.java`, change your program Robot Setup.

## 2. Tell the code about it

Open `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java`.

- [ ] The four motor names are those of the robot configuration on the Driver Station. If the robot has odometry wheels, they may be in any order,
      because Auto Tune finds out which motor sits at which wheel. Otherwise, front left comes first, then front right, back left and back right.
- [ ] Only one of `pinpoint`, `otos`, `twoWheels`, `threeWheels` and `driveEncoders` is left, with your names.
- [ ] The odometry wheel type is right: `GOBILDA_4_BAR`, `GOBILDA_SWINGARM`, or `REV_35_MM`.
      [Another wheel?](setup.md#odometry-wheels)

You do not need to know which motors run backward.

## 3. Put it on the robot

- [ ] Turn the robot on, and connect the Control Hub's USB-C port to the computer.
      [No cable?](#without-a-cable)
- [ ] At the top of Android Studio, choose **TeamCode** and, next to it, the hub. Press the green Run button.
- [ ] The Driver Station's TeleOp list now has a **Lodestar** group.
- [ ] From now on, choose **Push** in the list where you have chosen TeamCode. It only sends your own code to the robot,
      [within seconds](push.md). It also finds the robot by itself.

If the Driver Station says that the apps do not match, update it to version 12.0, the version of this project.
On a Driver Hub, connect to a Wi-Fi with internet and open **Software Manager**.
[Other ways](https://ftc-docs.firstinspires.org/ftc_sdk/updating/ds_app/Updating-the-DS-App.html)

### Without a cable

Connect the computer to the robot's Wi-Fi, and use [**Push**](push.md). It finds the robot there, and the first time it installs the whole app.

If you would rather use Run, open **View > Tool Windows > Terminal** in Android Studio first, and run

| | |
|---|---|
| Mac | `~/Library/Android/sdk/platform-tools/adb connect 192.168.43.1:5555` |
| Windows | `& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb" connect 192.168.43.1:5555` |
| Linux | `~/Android/Sdk/platform-tools/adb connect 192.168.43.1:5555` |

The hub then appears in the list next to **TeamCode**. The computer has no internet while it is on that Wi-Fi,
so build the project once before you switch.

## 4. Auto Tune (1 minute)

- [ ] Put the robot in the middle of the strip, so that its front looks along it. It drives up to 2 feet both ways, and nothing may be
      in its way there.
- [ ] Run **Lodestar 1: Auto Tune**. With an OTOS or without odometry wheels, have some tape and a tape measure ready, because it stops
      twice and asks you something: [with an OTOS](tuning.md#with-a-sparkfun-otos),
      [without odometry wheels](tuning.md#without-odometry-wheels).
- [ ] It turns each wheel, drives a little, spins, and then drives back and forth, faster and faster. Then it turns to the side and
      slides back and forth.
- [ ] If it stops after the first few inches and asks **WHICH WAY DID IT GO?**, stand behind the robot, look the same way as its front, and press
      that way on the D-pad. It asks twice at most. [Why](tuning.md#if-the-motor-names-are-in-another-order)
- [ ] It ends with **DONE** and a list. Good numbers look like this:

| Line | What to expect |
|---|---|
| Position of the odometry wheels, or of the OTOS | Within half an inch of a ruler, measured from halfway between the front and back drive wheels. [Not the middle of your frame?](setup.md#if-the-drive-wheels-are-not-centered-in-the-frame) |
| Top speed | 50 to 80 in/s for most drivetrains |
| Test path: strayed | Under 1 in |
| Test path: stopped | Under half an inch from the end |

If it says **TUNING STOPPED**, the next line says which part to check. Fix that and run it again.

A tall robot may lift its front or back wheels for a moment in the fast runs. Auto Tune notices that, sets the robot
back down and repeats the run more gently. The list then says how hard Lodestar pushes the robot from now on.

## 5. Test Drive (5 minutes)

First check the odometry by hand. (Without odometry wheels, go on at "Now stand back".) Open **Lodestar 2: Test Drive** and press **INIT, but not
START**. Wait a moment for **READY**, with your hands off the robot. The motors stay off and the position on the screen keeps updating.

- [ ] Push the robot 48 inches straight forward. **y** goes up by 48. If it is off by more than half an inch, see
      [correct the distance](tuning.md#correct-the-distance).
- [ ] Push it 48 inches straight to the right. **x** goes up by 48.

Now stand back and press START, with the robot facing away from you. **Keep hands off the robot from here on.** While you
drive, its motors hold the heading and push back.

- [ ] Left stick up drives away from you, and the right stick turns. It keeps doing that after the robot has turned.
- [ ] Line it up with a seam between tiles and press **B**. Turn it ten times with the right stick, all in one
      direction, and line it up with the seam again. If the heading is more than a degree away from 90, press **Y**, and
      it is [exact from then on](tuning.md#make-the-heading-exact).
- [ ] Drive around, then press **A**. It drives back to where it started.

## 6. Test Path (5 minutes)

Run **Lodestar 3: Test Path**. It needs 5 feet to the right of the robot and 3 feet ahead of it, and it drives a
loop again and again. It stops for 2 seconds at each end, so that you can look.

- [ ] After INIT, put tape on the floor at a front and a back corner of the robot. Then let go, wait for **READY**, and
      press START.
- [ ] "Furthest from the path" stays under 1 inch.
- [ ] After ten laps the robot still stops at the tape. Look without touching it.

This number is the robot's own opinion, so the tape matters most. Write both down.

## 7. Look at it from a laptop

- [ ] Connect the laptop to the robot's Wi-Fi and open <http://192.168.43.1:8888>.
- [ ] Run Test Path again and watch the path.
- [ ] Press STOP and click **Runs** at the top. The page shows the run once more, and [says in words](runs.md) if something was wrong.

## 8. Mechanisms and cameras

- [ ] Take away the `//` in front of the mechanisms you have in `Robot.java`, and push.
- [ ] Run **Lodestar 5: Tune Mechanisms** and pick one. [What it asks](tuning.md#mechanisms).
- [ ] Put the robot on blocks and run **Lodestar 7: Check Robot**. From now on, it finds [loose cables and broken parts](check.md) before each match.
- [ ] With a camera that looks up at the HIVE, write its name in `Robot.java`, and push. Run **Lodestar 2: Test Drive**, drive around in front of
      the HIVE, and turn a little. The Driver Station says when the robot has found its camera, and where.
      [How](cameras.md#it-finds-its-camera-by-itself)
- [ ] With a launcher, on a real field: run **Drive RED** or **Drive BLUE**, and press **X**. The robot drives to its launch place and launches.
      Press up or down on the D-pad of the second gamepad until the balls go in. [How that works](teleport.md)
- [ ] With a webcam that sees the floor: [look at its picture](cameras.md#see-what-it-sees) first. Then run the same program, put a few balls on the
      floor, and hold the right bumper. The robot drives over them. [How that works](teleport.md#picking-up-balls)
- [ ] Without a camera, but with a real field: measure the robot for `size(...)` in `Robot.java`, and take away the `//` in front of
      `squareUp()` in `DriverControl.java`. Near a wall, press down on the D-pad. The robot lays itself flat against the wall, and
      [knows its exact place again](paths.md#take-the-exact-place-from-a-wall).

## 9. Drive an autonomous

- [ ] Put the robot at the start of **RED audience side**: back against the audience wall, 12.75 inches from the
      middle of the wall toward the red side, facing the HIVE.
- [ ] Without a field, let it drive a simulated robot first, [on the robot's own page](dashboard.md#dry-run) or [on your
      laptop](dashboard.md#the-simulator). The route covers about 9 feet by 4 feet, plus the robot.
- [ ] After INIT, load the robot and place it exactly. Let go and wait for **READY**. [Why](how-it-works.md#where-am-i)
- [ ] With a camera, the Driver Station now shows tags in view. If something is wrong with the camera, it
      [says what](cameras.md#if-it-says-that-something-is-wrong).
- [ ] Press START.
- [ ] Fill in the lines marked TODO with your own mechanisms. Or put Lodestar into a program that you already have, [with two
      calls](own-opmodes.md).

## 10. Let something break, if you like

The robot should finish a match even if a drive motor or its odometry fails, or if somebody has mixed up its cables. So far, only simulated
robots have done that. This shows whether yours does, too, and takes ten minutes. Switch the robot off before you touch it.

- [ ] Pull the power cable of one drive motor out of the hub, the thick one, and run **Test Path**. The robot drives a little more slowly,
      and after about 2 seconds the Driver Station names that motor. Put the cable back in.
- [ ] Exchange the thick cables of the two front motors at the hub. Leave a foot more room on all sides than usual, and run **Test Path**.
      After a few inches the robot stops, pushes back and forth for about a second, and drives on. The Driver Station says which motor
      turns which wheel. Press STOP and run it again: now the robot knows that from the start. Then switch it off and put the cables back.

The other two need the encoder cables of all four drive motors.

- [ ] Tie one odometry wheel up with a zip tie, so that it does not touch the floor. Run **Test Drive**, and drive around with the sticks.
      Within a few feet the Driver Station names that wheel. Press **A**, and the robot comes back to within a few inches of where it
      started.
- [ ] Untie the wheel, pull out the plug of the Pinpoint, and run **Test Drive** again. The Driver Station says that the Pinpoint does not
      answer. Press START anyway, and do the same.

Something not right? [Troubleshooting](troubleshooting.md) lists every message.
