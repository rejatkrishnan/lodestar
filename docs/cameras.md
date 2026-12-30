# Cameras

Odometry is smooth but it drifts, and it misses hits. A camera sees AprilTags and puts the robot right again. Lodestar
blends the two: odometry steers from loop to loop, and each good tag sighting corrects it a little.

You can use a USB webcam, a Limelight 3A, or several of them. Measure where the camera sits with a ruler, and you are done:
there is nothing to tune. The robot learns the rest by itself while it drives. That includes how the camera is really turned
and tilted, how late its pictures are, and where each HIVE really rests.

**It also tells which way each HIVE is tipped,** and a webcam that sees the floor finds other robots and the balls that lie around.
[Which camera does what](smart-auto.md#cameras)

## BIOBUZZ's tags move

All sixteen AprilTags are on the two HIVEs, and the HIVEs tip over. FIRST's notes for SDK 12 say:

> Unfortunately, since BIOBUZZ AprilTags move, they are not suitable for absolute Field Localization.

Lodestar gets around part of that. A HIVE rests in only two positions, and Lodestar knows where each tag is in both. The
tag's height gives away which one it is. A tag that fits neither, because its HIVE is swinging, is ignored.

**What to expect.** These are 80 simulated matches with an ordinary webcam, measured with a ruler. The numbers say how many
inches from its goal the robot stopped.

| | Half of all stops | 95 of 100 stops | Worst of 3,800 |
|---|---|---|---|
| With the webcam | within 0.4 in | within 0.9 in | 2.2 in |
| Without a camera | within 0.7 in | within 1.9 in | 3.6 in |
| With the webcam, and hit by another robot every 25 seconds | within 0.5 in | within 1.4 in | 5.6 in |
| Without a camera, and hit | within 4.6 in | within 11.8 in | 20 in |

A Limelight does as well as the webcam. `./gradlew -p benchmarks cameraMatches` repeats all of this in under a minute.

No camera has seen a real BIOBUZZ field with Lodestar yet, so check it on yours before you rely on it. Your odometry works
without a camera too.

![Position error with and without a camera, after the robot is moved 3.7 inches](../benchmarks/results/camera.svg)

## Set it up

**1. Mount it** high up, looking forward, and **tilted up 35 to 45 degrees**. The tags are 3 to 4 feet above the floor. Make it
tight, because a camera that turns by half a degree moves the robot by half an inch at 5 feet.

**2. Measure it** from the **center of the robot**: inches forward, left, and from the floor up to the lens. The level in a
phone tells you the tilt. Write it in `Robot.java`:

```java
webcam("Webcam 1", CameraMount.at(7, 0, 9).pitchUp(40));
limelight("limelight", CameraMount.at(-6, 3, 10).pitchUp(40).yawLeft(180));   // looks backward
webcam("Webcam 2", CameraMount.at(7, 3, 9).pitchUp(-10));                     // a second one looks down a little, and finds robots and balls
```

If you have only one webcam, or only one Limelight, its name doesn't matter. With two webcams, the names have to be those of your robot
configuration.

**3. For a Limelight,** open its web page. Make pipeline 0 an AprilTag pipeline for family 36h11, set the tag size to
82.55 mm, and turn on Full 3D.

**4. Let an autonomous check it.** Put the robot where one of your autonomous programs starts, choose that program and press
INIT. An autonomous knows where the robot stands, so it can compare that with the tags. The Driver Station shows how many tags
are in view and how sure the robot is of its place. If something is set up wrong, it says what to change. From the start of all
four [base autonomous programs](biobuzz.md), a camera that looks forward sees at least three tags.

A webcam's pictures blur while the robot drives. A short exposure keeps them sharp, if there is enough light:
`CameraMount.at(7, 0, 9).pitchUp(40).exposure(6, 0.8)` is 6 milliseconds and 80% gain.

### A camera that sees the floor

[Safe mode](teleport.md#safe-or-aggressive) and the [smart autonomous](smart-auto.md#cameras) find other robots with a webcam that sees the floor in
front of yours. In driver control, the same one finds [the balls that your robot picks up by itself](teleport.md#picking-up-balls). A camera that
looks up at the tags doesn't see the floor, so this is a second one, or one with a wide-angle lens. A Limelight can't do it.

- **Measure the height of its lens well.** Its tilt only has to be right to about 5 degrees. The robot finds out the rest by itself after START,
  because it knows where the walls should begin in the picture.
- **Leave the floor in front of it free while you press INIT,** for about 2 feet. That is where the robot learns what the floor looks like.
- **A bit of your own robot** at the lower edge of the picture doesn't matter. Keep it below a fifth of the picture's height, because more than that
  looks like a robot right in front of yours.

### See what it sees

Look at the camera's picture before you rely on it. So far, this part of Lodestar has looked at simulated fields and at photos and videos of real
ones, but not through a webcam on a robot. It takes a minute:

1. Put the robot where one of your autonomous programs starts. Choose that program on the Driver Station and press INIT.
2. Press the three dots at the top, and then **Camera Stream**. That is there only between INIT and START. With two webcams, it shows the one that
   `Robot.java` names last.
3. Put something as large as a robot on the floor, 3 to 5 feet in front of the camera. Tap the picture for a new one.
4. Do the same with your driver control and a few balls. Only a program that picks up balls by itself looks for them.

| Set up right | It points 3 degrees higher than `Robot.java` says |
|---|---|
| ![A simulated picture: yellow marks where the floor ends, a red box around a robot 55 inches away, green circles around four balls, and a blue line where the far wall begins](images/camera-right.png) | ![The same, but the blue line hangs above the place where the wall begins, a piece of the wall has a red box, too, the robot is said to be 41 inches away, and the green circles are larger than their balls](images/camera-off.png) |

These two are simulated, with everything in one picture. Compare yours with them:

- **Yellow** is where the floor ends. Balls and tape on the floor get no marks. If there are yellow marks in the middle of the empty floor, something
  there looks quite different, such as a hard shadow or a bright reflection.
- **Red** is what the robot takes for another robot, with how far away from the lens that is. Is that right?
- **Green** is what it takes for a ball, also with how far away. A circle fits its ball if the camera is set up right.
- **Blue** is where the walls should begin. The robot can only draw it if it knows where it stands, so it is there in an autonomous. A clear wall
  begins with the black rail at its bottom. If the line hangs above that place, the camera points higher than you wrote. Write a few degrees more,
  such as `pitchUp(-7)` instead of `pitchUp(-10)`. If it lies on the floor in front of the wall, write a few degrees less.

While the robot drives, the [dashboard](dashboard.md) shows where it sees others, and which balls it knows.

## In driver control

After an autonomous, driver control goes on from where the robot stands. It also keeps what the robot has learned about its
camera.

If no autonomous ran, or somebody carried the robot, it finds out by itself where it stands and which way it faces. That takes
about half a second, once two tags of a HIVE are in view. Until then:

- The Driver Station says "Position: not known until the camera sees tags".
- You can drive. Up on the stick is where the front of the robot pointed when you pressed INIT.
- Buttons that drive to a spot do nothing, and the gamepad buzzes once.

**To see it work,** put the robot down facing a HIVE and press INIT on your driver control. Do not press START, because then
the motors may move. Now lift the robot and put it down a foot to the side. The odometry misses that. On the
[dashboard](dashboard.md) the robot follows about half a second later, as long as it sees a tag. `robot.drive.useCameras(false)`
turns the camera off, to compare.

**Test Drive** and **Test Path** leave the camera out, because they check the odometry.

## If it says that something is wrong

The dashboard shows the same messages at the top.

| Message | What to do |
|---|---|
| "Webcam 1" sends no pictures | Its cable is loose, or nobody has plugged it in. Look at that, and press INIT again. A Limelight needs about 20 seconds after you have switched the robot on. In a match, the robot goes on without this camera. |
| Lodestar couldn't use 12 pictures because of a mistake in its own code | The robot goes on without them. Please [send us](https://github.com/rejatkrishnan/lodestar/issues) the whole message. |
| The FTC SDK does not know the lens of "Webcam 1" | [Calibrate it](#calibrate) once. Until then the robot does not use this camera. |
| The camera is set up as pitchUp(40), yawLeft(0), but the tags say pitchUp(30), yawLeft(12) | Type what the tags say into `Robot.java`. The robot already drives with the right numbers, but it has to find them again each time. |
| The camera is set up as pitchUp(-10), but the walls say pitchUp(-14) | The same for a camera that looks for robots. Type what the walls say into `Robot.java`, so that the robot doesn't have to find it out in the first seconds of a match. |
| The camera leans 6 degrees to the left, the walls say | Straighten it, or add what the message says to its line in `Robot.java`. |
| The camera sees all tags 9 in too high | Measure the height of the lens again, and check `pitchUp`. |
| The camera sees tags 24 in from where they should be | Before an autonomous: did you pick the right program, and does the robot stand where it starts? If so, look at the numbers in `Robot.java`. A minus sign is easily forgotten. |

An autonomous knows where it starts. If the tags say something quite different there, it trusts its start and doubts the
camera. In driver control it goes wherever the tags say, because people may have carried the robot.

## Calibrate

You need this in two cases:

- **The Driver Station asks for it,** because the FTC SDK does not know your webcam's lens. It knows the Logitech C270, C310 and
  C920, the Microsoft LifeCam HD-3000 and goBILDA's webcam. Any other works just as well once it has been calibrated.
- **You cannot measure where the camera is,** because something is in the way.

It takes 20 seconds, and the robot has to be [tuned](tuning.md#drivetrain-and-odometry-wheels) first.

1. Measure the height of the lens above the floor well, and put it in `Robot.java`. The program does not measure that one.
2. Put the robot 3 to 4 feet from a tag that does not move. Leave 2 feet of space all around.
3. Run **Lodestar 4: Calibrate Camera**. With several cameras, press **A** to choose one.
4. Wait until "Tags in view" is more than 0, then press START. The robot moves and turns by itself for about 15 seconds.
5. It says DONE and saves the result. That counts until you change the camera's line in `Robot.java`.

No BIOBUZZ field? Print one of its tags at full size (3.25 inches across the black square), tape it to a wall, and tell
Lodestar where it is while you test:

```java
game(new Biobuzz());
tags(new TagMap().tag(34, 3.25, 60, 0, 30));   // id, size, x, y and height of its center, in inches
```
