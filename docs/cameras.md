# Cameras

Odometry is smooth but it drifts, and it misses hits. A camera sees AprilTags and puts the robot right again. Lodestar
blends the two: odometry steers from loop to loop, and each good tag sighting corrects it a little.

You can use a USB webcam, a Limelight 3A, or several of them.

## BIOBUZZ's tags move

All sixteen AprilTags are on the two HIVEs, and the HIVEs tip over. FIRST's notes for SDK 12 say:

> Unfortunately, since BIOBUZZ AprilTags move, they are not suitable for absolute Field Localization.

Lodestar gets around part of that. A HIVE rests in only two positions, and Lodestar knows where each tag is in both. The
tag's height gives away which one it is. A tag that fits neither, because its HIVE is swinging, is ignored.

**What to expect:** in simulation the robot knows where it is within 0.2 to 0.6 inches, also after a HIVE has tipped and
after a hit that the odometry missed. Real HIVEs may rest an inch away from the drawings, so check it on your field before
you rely on it. Your odometry works without a camera too.

![Position error with and without a camera, after the robot is moved 3.7 inches](../benchmarks/results/camera.svg)

## Mount it

- High up, looking forward, and **tilted up 35 to 45 degrees**. The tags are 3 to 4 feet above the floor.
- Tight. A camera that moves half a degree moves the robot by half an inch at 5 feet.
- For a webcam, a short exposure keeps tags sharp while driving: `.exposure(6, 0.8)` is 6 milliseconds and 80% gain.

In `Robot.java`, give its place from the **center of the robot**: inches forward, left, and above the floor.

```java
webcam("Webcam 1", CameraMount.at(7, 0, 9).pitchUp(40));
limelight("limelight", CameraMount.at(-6, 3, 10).pitchUp(40).yawLeft(180));   // looks backward
```

**Limelight:** in its web page, make pipeline 0 an AprilTag pipeline for family 36h11, set the tag size to 82.55 mm, and
turn on Full 3D.

## See other robots

A webcam can look for robots instead of tags, so that the smart autonomous drives around them. It has to be nearly level,
so one camera cannot do both jobs. [What it sees, and what it does not](smart-auto.md#seeing-other-robots).

```java
robotWatcher("Webcam 1", CameraMount.at(7, 0, 9).pitchUp(-8), 70);
```

## Calibrate

A ruler is good enough to start with. This measures the rest, to about 0.2 inches and 0.1 degrees in simulation. An
uncalibrated camera can be worse than none.

1. Measure the height of the lens above the floor well, and put it in `Robot.java`. The program does not measure that one.
2. Put the robot 3 to 4 feet from a tag that does not move. Leave 2 feet of space all around.
3. Run **Lodestar 4: Calibrate Camera**. With several cameras, press **A** to choose one.
4. Wait until "Tags in view" is more than 0, then press START. The robot moves and turns by itself for about 15 seconds.
5. It says DONE and saves the result.

No BIOBUZZ field? Print one of its tags at full size (3.25 inches across the black square), tape it to a wall, and tell
Lodestar where it is while you test:

```java
game(new Biobuzz());
tags(new TagMap().tag(34, 3.25, 60, 0, 30));   // id, size, x, y and height of its center, in inches
```

## Check it

- The Driver Station shows tags in view, how many were used, and how sure the robot is.
- On the dashboard, tags in view are filled in. Push the robot sideways and watch it come back.
- `robot.drive.useCameras(false)` turns corrections off, to compare.
