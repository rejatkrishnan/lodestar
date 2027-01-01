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
| `turnTo(degrees)` | Turns steadily and arrives at this heading. On a short piece in the middle of a path, a big turn goes on for a few inches behind it. If the robot has to face exactly this way at a point, end the path there. |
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
| `dontStop()` | Leaves the end at speed, for when another path follows that goes on in about the same direction. If none follows, the robot stops and comes back to the end. |

`Path.after(other)` starts where another path ends.

One path may drive straight in and straight back out, for example to push something and leave. It turns back at that point.

**You do not set speeds.** Lodestar works out the fastest speed for every inch of the path from what Auto Tune measured:
battery, motors, weight and grip. It slows down for bends and brakes as late as it safely can.

Does a program of your own work out where to drive, point by point? `Path.along(x, y, headings)` makes a path of its points, for `follow(...)`.
They have to lie close together, half an inch to two inches apart, and their headings are in radians.

## Draw it in your browser

The path maker shows the paths in your autonomous on the field. Drag a point, and the numbers in your code change.

![The path maker with the field, the points of a path and its code](images/paths.png)

1. Start the [simulator](dashboard.md#the-simulator) and open <http://localhost:8888/paths>.
2. Choose your autonomous at the top, then one of its paths.
3. Drag its points and click **Save**.
4. Click **Dashboard**, then **Init** and **Start**. The simulated robot drives what you drew.

It works on your own Java file, so there is nothing to export. Your names, your comments and the rest of your code stay as they
are, and you can go on in Android Studio at any time.

| To do this | Do that |
|---|---|
| Move a point | Drag its dot, or type its numbers into the table. The arrow keys move it half an inch. |
| Turn the robot at a point | Drag the knob in front of the robot |
| Bend a line | Drag the small ring in its middle. The diamond that appears is the point the curve bends toward. |
| Add a piece at the end | Click **Add a line** or **Add a curve**, then click on the field |
| Face another way, limit the speed, or delete a piece | Click its dot, then choose below the table |
| Change when something happens on the way (`doAt`) | Drag its black dot |
| See where the robot is at a moment | Click **Play**, or drag along the speed chart |
| Work in fine steps | Hold **Shift** |

- **It warns you** when the robot would touch a wall or something else that stands on the field, such as the HIVE frame.
- **Points in the same place move together**, such as the end of one path and the start of the next. Hold **Alt** to move only one.
- **A field with a dashed frame** cannot be changed there. Its number is calculated, or it is in another file.
- **The times** are for your robot once its tuning is in `Robot.java`. Until then they are for a typical one. On the robot, the page knows the tuning
  by itself.
- **Write for red**, as everywhere. A path inside `alliance.path(...)` is shown as red drives it.
- **It opens the files of Pedro Pathing's visualizer**, too. [What becomes of them](switching.md#bring-your-paths-along).

The robot has this page too, at <http://192.168.43.1:8888/paths>. If you write your code with OnBot Java, it finds your files there, and
[**Save and build**](onbot-java.md#draw-your-paths-on-the-robot) is all it takes. If you use FTC Blocks, the robot keeps
[your paths](blocks.md#5-draw-your-paths) for you, without any code. Files from Android Studio are not on the robot, so paste your code into the
page, and copy it back when you are done.

## Drive it

```java
robot.drive.follow(path)            // follow a path, then hold its end
robot.drive.findWayTo(44, -12.75, 180)  // find a way there from wherever the robot is, around everything that stands on the field
robot.drive.findWayTo(44, -12.75, 180).safe()   // the same, and stop for other robots that a camera sees
robot.drive.goTo(44, -12.75, 180)   // go straight there, whatever is in between
robot.drive.turnTo(90)              // turn on the spot. At a wall it makes room for its corners
robot.drive.face(point)             // turn to face a point
robot.drive.holdPosition()          // stay put and push back
robot.drive.squareUp()              // take the exact place from the nearest wall
robot.drive.pose()                  // where the robot is now
robot.drive.wheelPowers(() -> mine) // a controller of your own: front left, front right, back left, back right
```

You only know the place once the robot is on its way, for example from a camera? Then let your code work it out when the drive begins:
`robot.drive.findWayTo(() -> ballSeen ? placeOfTheBall : null)`. With `null` there is nowhere to go, and the command ends. `goTo` can do that, too.

Each of these is a [command](mechanisms.md#commands), so they can be put together:

```java
sequence(
        robot.drive.follow(toLoading).with(robot.intake.in()),   // the intake runs until the robot arrives
        robot.drive.follow(toLaunch),
        robot.launch());
```

A path that is blocked gives up by itself, so an autonomous never freezes.

## Let the robot find its own way

```java
when(() -> gamepad1.x).onPress(robot.drive.findWayTo(44, -12.75, 180));
```

With one button, the robot drives to its launching place from wherever it is: around the frame of the HIVE, past the FLOWERs, and away from a
wall. Nobody has to draw a path for that, and the driver can look at something else meanwhile. In an autonomous it is just as useful, for example
when the place only turns out during the match. For BIOBUZZ, [teleport](teleport.md) does even more: it also chooses the place, and launches.

<img src="images/ways.png" width="560" alt="Four ways to the launching place in front of the red HIVE. Two of them lead through underneath the HIVE, between the two sides of its frame. All of them have room to spare">

- **It takes the quickest way that it can find.** The robot drives along its wheels where it goes straight, turns where that costs little time,
  and passes a corner of the HIVE with one of its flat sides. [How it does that](how-it-works.md#how-does-it-find-its-own-way)
- **Press the button at any time,** also while the robot drives. It can't turn off at once then, so its way begins with a bend.
- **Measure your robot** for `size(length, width)` in `Robot.java`, with everything that sticks out. It stays 3 inches away from everything on
  the field, and comes closer only where there is less room. Without `size(...)`, it takes itself for 18 by 18 inches.
- **Does something push it away,** by 6 inches or more? Then it finds a new way from there.
- **It drives through underneath the HIVE** in driver control. The frame stands on two bars on the floor, 45 inches apart, and nothing between them
  hangs lower than 30.6 inches. FIRST allows no robot that is taller than 29. Is yours taller while you practice? Say so with
  `size(length, width, height)`, and it goes around.
- **It takes other robots for free floor,** unless you say how to treat them: [safe or aggressive](#other-robots-in-the-way). If it runs into
  something that is not on its map, it tries to get around that after half a second.
- **Does your code know what stands in the way?** Then let it say so. This box reaches from one corner, x and y, to the opposite one:

  ```java
  robot.drive.avoid(Obstacle.box("partner", -72, -72, -48, -48));     // or Obstacle.circle(name, x, y, radius), more than one, or nothing
  ```

  Each call replaces what the one before has said. It may come at any time, even in every loop, for example from a camera that sees other robots.
  If one of these things stands in the way of a robot that already drives, it finds another way at once. If there is none, it stops in front of
  it and waits 3 seconds for it to go away. The [dashboard](dashboard.md) draws them all. For blue, `alliance.obstacle(...)` turns one around.
- **In an autonomous it stays on your side of the field.** BIOBUZZ's rule G402 gives a major foul to a robot that disturbs the other alliance on
  their side then. So its way never gets more than 5 inches over the middle line, unless you send it there, and it doesn't lead through underneath
  the HIVE. In driver control it may go everywhere.
- **It says so if there is no way,** or if something already stands in the place where it should go, such as the HIVE's frame. Then the robot stays
  where it is, a gamepad rumbles, and the program goes on.
- **Are several places as good?** Then name them all, and it goes to the one that it reaches soonest. If another robot gets in its way, it may change
  over to another one:

  ```java
  robot.drive.findWayTo(44, -12.75, 180).orTo(Pose.of(-44, -12.75, 0))     // as many as you like
  ```

  Is one of them not as good? With `.orTo(place, 1)`, the robot only goes there if that saves a second.
- **How long would it take?** `robot.drive.secondsTo(place)` says that without driving there. It is infinite if there is no way.

Take `follow(path)` when you want to say how the robot gets somewhere. Take `goTo(...)` when it should go straight, for example when it has to push
against something.

### Other robots in the way

```java
when(() -> gamepad1.x).onPress(robot.drive.findWayTo(44, -12.75, 180).safe());
when(() -> gamepad1.b).onPress(robot.drive.findWayTo(44, -12.75, 180).aggressive());
```

- **Safe** stops for other robots, or goes around them. For that it needs [a webcam that sees the floor](smart-auto.md#seeing-other-robots), or a
  `RobotWatcher` of your own, for example for distance sensors. The robot turns so that the camera sees where it will drive next, and where nothing
  has looked for a few seconds, it goes slowly or looks first. If somebody stands on the place where it should go, it goes to another one that you
  have named with `.orTo(place)`, or waits beside it. That can take long, so give it a `.timeout(seconds)` in an autonomous.
- **Aggressive** pushes them aside at full speed. It never pins anybody for longer than 2 seconds.

[When to use which, and what the rules say](teleport.md#safe-or-aggressive)

## Drive over balls

```java
when(() -> gamepad1.right_bumper).whileHeld(
        robot.drive.overBalls(ball -> ball.kind == Biobuzz.POLLEN, 4).with(robot.intake.in()));
```

The robot drives over the balls that a webcam sees, intake first, until 4 are in it. It chooses the order by itself, so that all of them together take
the least time. For BIOBUZZ, [teleport](teleport.md#picking-up-balls) does this and more: it keeps to the rules, counts, and tells the driver. For a
program of your own:

- **It needs a webcam that sees the floor,** and `intakeWidth(inches)` in `Robot.java`. [Both are explained here](teleport.md#picking-up-balls).
- **It only drives.** So let the intake run `with` it.
- **You choose the balls.** The other kinds are `Biobuzz.RED_NECTAR`, `Biobuzz.BLUE_NECTAR` and `Biobuzz.nectar(alliance)`. A ball also has a place,
  so `ball -> ball.x < -40` takes only those over there. The robot drives around the balls that you leave out.
- **It counts the balls that it drives over,** and [a sensor](teleport.md#count-them-with-a-sensor) counts better. `robot.ballsInside()` has them.
  Call `robot.emptied()` when they are gone. And say when your intake runs, because without that it only pushes balls:
  `robot.traffic().takesBallsWhen(() -> robot.intake.power() > 0);`
- **It doesn't end by itself while it finds none.** It goes where it hasn't looked for a while, again and again. So in an autonomous it needs a
  `.timeout(seconds)`, and balls on your own side of the field only (rule G402).

## Take the exact place from a wall

After a hard hit or a few minutes of driving, every robot is a little off. One with a [camera](cameras.md) puts that right by itself. Any
robot can take its place from a wall of the field:

```java
robot.drive.squareUp()              // from the nearest wall
robot.drive.squareUpInCorner()      // from both walls of a corner
```

The robot goes to the wall, turns one of its sides to it, and pushes gently until that side lies flat. Then it knows how far it is from
this wall and which way it faces. Where it is along the wall, one wall can't tell. A corner tells both. A wall takes one to three seconds
and a corner two to four. On a button, it looks like this:

```java
when(() -> gamepad1.a).onPress(robot.drive.squareUp());
```

- **It has to know roughly where it is.** The wall may be up to two feet away, and the robot may be a few inches off.
- **Measure your robot** for `size(length, width)` in `Robot.java`, to the outside of what touches the wall. If the length is an inch too
  much, the robot is half an inch off afterwards.
- **It takes the side to which it has to turn the least.** If some sides are not flat, name those that are, such as `squareUp(180, 90)` for
  the back and the left side. 0 is the front, and -90 is the right side.
- **Balls roll to the walls.** The robot feels when it leans on something that is not a wall, and looks for the wall again beside it, at up
  to three places. It keeps away from the FLOWERs.
- **If it finds no wall,** it goes on with the place that it knew, and a driver feels the gamepad rumble. The [page of the run](runs.md)
  says why. It also says how far off the robot had been.
- **It stands at the wall afterwards.** Begin the next path there, or go to its beginning with `findWayTo(...)`.
- **In an autonomous,** you mostly don't need it. Somebody has just put the robot down exactly, and for half a minute its odometry is about
  as exact as a wall. If you do use it there, give it a limit: `robot.drive.squareUp().timeout(3)`.

FIRST allows a field to be an inch longer or shorter than in the drawings, and a wall may give way a little. So on a real field, expect the
place to be right to about half an inch.

## Red and blue

Write everything for red. `alliance.path(path)`, `alliance.pose(pose)` and `alliance.point(x, y)` turn it half way around
the field for blue. That fits BIOBUZZ, whose field looks the same from both sides. For a mirrored field, use
`path.mirrored()`.

## Driver control

```java
@Override protected void bindings() {
    driveWith(gamepad1)
            .driverFacing(alliance.driverFacing())               // up on the stick is away from the driver
            .brakesForObstacles()                                // slow down right before the HIVE's frame and the FLOWERs
            .speed(() -> gamepad1.left_bumper ? 0.4 : 1.0);      // hold the bumper to go slowly
    when(() -> gamepad1.x).onPress(robot.drive.findWayTo(alliance.pose(44, -12.75, 180)));
}
```

- The robot goes where the left stick points, and equally fast in every direction. How far you push the stick makes the speed. Half way
  out is about a fifth of the top speed, so there is room for exact driving. `speed(0.4)` makes everything 40% as fast.
- Let go of the stick and the robot brakes until it stands.
- `brakesForObstacles()` slows the robot down right before it would touch the HIVE's frame or a FLOWER, in the last 1.5 inches to 8 inches per
  second. In every other direction it stays as fast as before, also where it only passes such a thing, 3 inches or more beside it. It never stops
  all the way, because the robot could be wrong about its place. Ramming the HIVE can cost a major foul (G417). In simulation, with the sticks held
  in any direction for 2.5 seconds, a robot touched one of these in 133 of 600 drives instead of 280, and mostly at about 8 inches per second
  instead of 32. It has to know its place for that, from an autonomous, a camera or a wall.
- Touch a stick to take over from a drive command.
- After a hard hit, `squareUp()` on a button [takes the robot's exact place from a wall](#take-the-exact-place-from-a-wall).
- With `findWayTo` on a button, the robot [finds its own way](#let-the-robot-find-its-own-way) to a place, from wherever it is. There it holds its
  place, even when another robot pushes it, until you move a stick.
- Let go of the turning stick and the robot keeps its heading while you drive, even when hit. Half a second after you let
  go of both sticks the motors switch off, so that nobody has to fight the robot to move it by hand.
- `robotCentric()` makes "up" mean the robot's own front.
- `aimAt(point)` keeps the front aimed at a point while the driver moves around, and turns with the point as the robot drives past it.
  When it has to turn a lot first, that takes up to half of its power, so it drives more slowly for a moment. The point may move:
  `aimAt(() -> goal, 0)`. While your code says `null`, the driver turns the robot.
- Driver control starts where the robot stands after autonomous, even if autonomous was cut off in the middle of a drive.
- Without an autonomous before it, put the robot down facing away from you. The way it faces at INIT then counts as away from
  the driver, and its position counts from there. With a [camera](cameras.md#in-driver-control) it finds out where it really is.
- `robot.drive.setHeading(90)` says which way the robot faces. In
  [`DriverControl.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriverControl.java), the **BACK** button does
  that.
