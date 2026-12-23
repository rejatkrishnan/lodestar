# Paths and driving

## Where things are

Lodestar uses the official FTC field coordinates, in **inches** and **degrees**.

- The middle of the field is `(0, 0)`.
- Stand at the **red** wall and look at the field. **+x is to your right**, toward the audience. **+y is away from you**,
  toward the blue wall.
- A heading of 0 faces +x. Turning left makes it bigger, so 90 faces the blue wall and -90 faces the red wall.
- A pose is the **center of the robot** and the way its front points: `Pose.of(44, -12.75, 180)`.

## Make a path

```java
Path path = Path.from(44, -12.75, 180)             // where it starts: x, y, heading
        .curveTo(30, -46,  8, -46).turnTo(-90)     // bend toward (30, -46), end at (8, -46), turn to -90 on the way
        .lineTo(-16, -46)                          // straight
        .curveTo(-35, -46,  -35, -57)
        .build();
```

| Piece | What it does |
|---|---|
| `lineTo(x, y)` | A straight line |
| `lineTo(x, y, heading)` | A straight line, turning to a heading on the way |
| `curveTo(bendX, bendY, x, y)` | A curve that leaves toward the bend point and ends at (x, y) |
| `through(point, point, ...)` | A smooth curve through every point |

Then say how the robot faces. Without any of these it keeps its heading.

| Heading | What it does |
|---|---|
| `turnTo(degrees)` | Turns steadily and arrives at this heading |
| `faceForward()`, `faceBackward()` | The front, or the back, points along the path |
| `facePoint(x, y)` | The front stays aimed at a point |
| `keepHeading()` | Stops turning |

More, for when you need it:

| Option | What it does |
|---|---|
| `doAt(0.5, command)` | Starts a command half way along the last piece |
| `maxSpeed(20)` ... `fullSpeed()` | Limits the speed of the pieces in between, in inches per second |
| `gentle(0.5)` | Speeds up and brakes half as hard on this path |
| `cornerRadius(5)` | How far a corner between two pieces may be cut. With 0 the robot stops at each corner. |
| `dontStop()` | Leaves the end at speed, for when another path follows |

`Path.after(other)` starts where another path ends.

**You do not set speeds.** Lodestar works out the fastest speed for every inch of the path from what Auto Tune measured:
battery, motors, weight and grip. It slows down for bends and brakes as late as it safely can.

## Drive it

```java
robot.drive.follow(path)            // follow a path, then hold its end
robot.drive.goTo(44, -12.75, 180)   // go straight there from wherever the robot is
robot.drive.turnTo(90)              // turn on the spot
robot.drive.face(point)             // turn to face a point
robot.drive.holdPosition()          // stay put and push back
robot.drive.pose()                  // where the robot is now
```

Each of these is a [command](mechanisms.md#commands), so they can be put together:

```java
sequence(
        robot.drive.follow(toLoading).with(robot.intake.in()),   // the intake runs until the robot arrives
        robot.drive.follow(toLaunch),
        robot.launch());
```

A path that is blocked gives up by itself, so an autonomous never freezes.

## Red and blue

Write everything for red. `alliance.path(path)`, `alliance.pose(pose)` and `alliance.point(x, y)` turn it half way around
the field for blue. That fits BIOBUZZ, whose field looks the same from both sides. For a mirrored field, use
`path.mirrored()`.

## Driver control

```java
@Override protected void bindings() {
    driveWith(gamepad1)
            .driverFacing(alliance.driverFacing())               // up on the stick is away from the driver
            .speed(() -> gamepad1.left_bumper ? 0.4 : 1.0);      // hold the bumper to go slowly
    when(() -> gamepad1.x).onPress(robot.drive.goTo(44, -12.75, 180));
}
```

- Touch a stick to take over from a drive command.
- After `goTo` the robot holds its place, even when another robot pushes it, until you move a stick.
- Let go of the turning stick and the robot keeps its heading while you drive, even when hit. Half a second after you let
  go of both sticks the motors switch off, so that nobody has to fight the robot to move it by hand.
- `robotCentric()` makes "up" mean the robot's own front.
- `aimAt(point)` keeps the front aimed at a point while the driver moves around.
- Driver control starts where the robot stands after autonomous, even if autonomous was cut off in the middle of a drive.
- Without an autonomous before it, put the robot down facing away from you. The way it faces at INIT then counts as away from
  the driver, and its position counts from there. With a [camera](cameras.md#in-driver-control) it finds out where it really is.
- `robot.drive.setHeading(90)` says which way the robot faces. In
  [`DriverControl.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriverControl.java), the **BACK** button does
  that.
