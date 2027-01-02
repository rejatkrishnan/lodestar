# Cameras

Odometry is smooth but it drifts, and it misses hits. A camera sees AprilTags and puts the robot right again. Lodestar
blends the two: odometry steers from loop to loop, and each good tag sighting corrects it a little.

You can use a USB webcam, a Limelight 3A, or several of them. **Nobody has to measure where the camera sits.** You name it in `Robot.java` and drive
around. [Within seconds](#it-finds-its-camera-by-itself) the robot finds out by itself where the camera sits and how it points, and remembers that for
all of your programs. It also learns how late the pictures are and where each HIVE really rests, and it notices when somebody has moved the camera.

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

On a real robot, a webcam has seen the tags of a real HIVE with Lodestar for the first time on December 31, 2026. How exactly it corrects the robot on
a real field is not measured yet, so check it on yours before you rely on it. Your odometry works without a camera too.

![Position error with and without a camera, after the robot is moved 3.7 inches](../benchmarks/results/camera.svg)

## Set it up

**1. Mount it** high up, looking forward, and **tilted up 35 to 45 degrees**. The tags are 3 to 4 feet above the floor. Make it
tight, because a camera that turns by half a degree moves the robot by half an inch at 5 feet.

**2. Name it** in `Robot.java`:

```java
webcam("Webcam 1");         // or
limelight("limelight");
```

If you have only one webcam, or only one Limelight, its name doesn't matter. With two webcams, the names have to be those of your robot
configuration.

**3. For a Limelight,** open its web page. Make pipeline 0 an AprilTag pipeline for family 36h11, set the tag size to
82.55 mm, and turn on Full 3D.

**4. Drive around in front of the HIVE,** with your driver control or with **Lodestar 2: Test Drive**, and turn a little now and then. After 10 to 30
seconds the Driver Station says **"Webcam 1" found**, and where its lens is. Look at the robot: can that be true? From then on, all of your programs
use this camera. In the [simulator](dashboard.md#the-simulator) it works right away.

**5. Let an autonomous check it.** Put the robot where one of your autonomous programs starts, choose that program and press
INIT. An autonomous knows where the robot stands, so it can compare that with the tags. The Driver Station shows how many tags
are in view and how sure the robot is of its place. If something is set up wrong, it says what to change. From the start of all
four [base autonomous programs](biobuzz.md), a camera that looks forward sees at least three tags.

### It finds its camera by itself

While somebody drives, the robot remembers where its camera saw each tag, and how the robot moved meanwhile. After a few feet and a few turns, only
one place is left where the camera can sit so that all of that fits. This also tells where the robot stands on the field.

- **It only has to move.** Three to five seconds with tags in view are enough if the robot drives a few feet meanwhile, and turns a little. As long as
  it stands still, the same picture fits to many places, so it goes on waiting.
- **There is nothing to press.** From START on, the robot looks for its camera in the background, in each of your programs. The HIVE may tip
  meanwhile. Somebody may even lift the robot and put it down elsewhere.
- **In driver control,** the robot uses the camera from that moment on. [What you notice then](#in-driver-control)
- **An autonomous** only saves what it has found, and the next program begins with it. So no autonomous changes its mind half way through.
- **Has somebody moved the camera since then?** Or has another robot bumped into it in the middle of a match? Mostly the robot notices that within a
  few seconds with tags in view. From then on it doesn't use this camera any more, and says so. It goes on by its odometry from where it was when
  everything still fit, and looks for the camera again while it drives. So an autonomous goes on, too.

**How exact is that?** We simulated 320 minutes of driver control around the HIVE, each with another ordinary webcam at the front that nobody had
measured. The robot found all of them, half of them within 11 seconds and 9 of 10 within 23. A Control Hub calculates more slowly than our computer,
so add 2 to 5 seconds. At the end of the minute, the place was right to within 0.8 inches in 9 of 10, and each angle to within half a degree. A camera
that looks back sees the HIVE less often. There it took the robot twice as long, and in 12 of 160 a minute was not enough.

In 320 more matches, something hit the camera after 20 or 35 seconds and turned it, in most of them by 3 to 20 degrees. At the end, 45 to 60 seconds
later, the robot knew again how its camera was turned, to within 2 degrees, in all but 8.

Nobody has tried any of this on a real robot yet. If you do, please [tell us how it went](https://github.com/rejatkrishnan/lodestar/issues), and
attach [the file of the run](runs.md#the-table-behind-it).

### If you would rather write the numbers yourself

Measure from the **center of the robot**: inches forward, left, and from the floor up to the lens. The level in a phone tells you the tilt. Then the
robot uses the camera from the first INIT on, and finds out by itself how it is really turned and tilted.

```java
webcam("Webcam 1", CameraMount.at(7, 0, 9).pitchUp(40));
limelight("limelight", CameraMount.at(-6, 3, 10).pitchUp(40).yawLeft(180));   // looks backward
webcam("Webcam 2", CameraMount.at(7, 3, 9).pitchUp(-10));                     // a second one looks down a little, and finds robots and balls
```

A camera that looks at the floor needs its numbers, because it may never see a tag.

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
about half a second, once two tags of a HIVE are in view. If the camera is new, the robot first has to
[find that, too](#it-finds-its-camera-by-itself), and drive around for it. Until then:

- The Driver Station says "Position: not known until the camera sees tags", or "until it has driven around a little with tags in view".
- You can drive. Up on the stick is where the front of the robot pointed when you pressed INIT. Once the robot knows where it stands, up is away from
  you, as it is after an autonomous.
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
| The robot doesn't know yet where "Webcam 1" sits | Normal with a new camera. Drive around in front of the HIVE and turn a little. [Then it finds out](#it-finds-its-camera-by-itself). |
| The robot doesn't know yet what the lens of "Webcam 1" is like | The same. The FTC SDK does not know this lens, so the robot has to find that out, too. |
| The robot has found out where "Webcam 1" sits. From the next program on, it uses that camera | All is well. An autonomous goes on as it has begun. |
| Somebody has moved "Webcam 1" since the robot has found out where it sits | Is the camera loose? Screw it on so that it can't turn. The robot finds it again while you drive around. |
| "Webcam 1" sends no pictures | Its cable is loose, or nobody has plugged it in. Look at that, and press INIT again. A Limelight needs about 20 seconds after you have switched the robot on. In a match, the robot goes on without this camera. |
| Lodestar couldn't use 12 pictures because of a mistake in its own code | The robot goes on without them. Please [send us](https://github.com/rejatkrishnan/lodestar/issues) the whole message. |
| The camera is set up as pitchUp(40), yawLeft(0), but the tags say pitchUp(30), yawLeft(12) | Type what the tags say into `Robot.java`. The robot already drives with the right numbers, but it has to find them again each time. |
| The camera is set up as pitchUp(-10), but the walls say pitchUp(-14) | The same for a camera that looks for robots. Type what the walls say into `Robot.java`, so that the robot doesn't have to find it out in the first seconds of a match. |
| The camera leans 6 degrees to the left, the walls say | Straighten it, or add what the message says to its line in `Robot.java`. |
| The camera sees all tags 9 in too high | Measure the height of the lens again, and check `pitchUp`. |
| The camera sees tags 24 in from where they should be | Before an autonomous: did you pick the right program, and does the robot stand where it starts? If so, look at the numbers in `Robot.java`. A minus sign is easily forgotten. Without numbers there, somebody has moved the camera: drive around in front of the HIVE, and the robot finds it again. |

An autonomous knows where it starts. If the tags say something quite different there, it trusts its start and doubts the
camera. In driver control it goes wherever the tags say, because people may have carried the robot.

## Calibrate

You don't need this if somebody drives the robot around anyway: [it finds its camera by itself](#it-finds-its-camera-by-itself). **Lodestar 4:
Calibrate Camera** does the same in one place, in about 15 seconds. That is useful in the pit, or when your first program is an autonomous that has to
see the HIVE.

It also finds out what your webcam's lens is like if the FTC SDK does not know it. The SDK knows the Logitech C270, C310 and C920, the Microsoft
LifeCam HD-3000 and goBILDA's webcam. Any other works just as well afterwards.

The robot has to be [tuned](tuning.md#drivetrain-and-odometry-wheels) first.

1. Put the robot's middle where the seams of the tiles cross, one tile from two walls, and point the camera at the HIVE. It may sit on any side of the
   robot. There is nothing in the robot's way there: it needs 2 feet of free space all around.
2. Run **Lodestar 4: Calibrate Camera**. With several cameras, press **A** to choose one.
3. Wait until the Driver Station says "It stands well. Press START." Otherwise it says which way to move the robot.
4. Press START. The robot moves by up to 10 inches and turns by up to 14 degrees, and stops 13 times to look. That takes about 15 seconds.
5. It says DONE, and where it has found the camera. Look whether that can be true. If the tags could also hang at the other height, because the HIVE
   is tipped the other way, it asks: "Is that height right? If it is 23.3 in, press B."

The result is saved on the robot. It counts until you change the camera's line in `Robot.java`. Afterwards, the robot doesn't look for this camera by
itself any more. So run it again if you have moved the camera.

**How exact is that?** We simulated 200 ordinary webcams that nobody had measured, each a little different. Tilted up by 40 degrees, it worked at the
first try for 118 of 120, by 32 degrees for 38 of 40, and by 48 degrees for 33 of 40. For the others, the robot said that it saw too few tags. In 95
of 100 cases, the place was right to within 1.3 inches, and each angle to within 0.9 degrees. Afterwards the robot knew its own place as well as with
a camera that somebody had measured with a ruler: within half an inch at half of its stops, and within 1.2 inches at 95 of 100.

No BIOBUZZ field? Print one of its tags at full size (3.25 inches across the black square), and tape it to a wall. Put the robot 3 to 5 feet from it,
and tell Lodestar where the tag is while you test:

```java
game(new Biobuzz());
tags(new TagMap().tag(34, 3.25, 60, 0, 30));   // id, size, x, y and height of its center, in inches
```
