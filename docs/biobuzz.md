# BIOBUZZ 2026-27

## The smart autonomous

[The smart autonomous](smart-auto.md) decides by itself what to collect, where to launch and how to get there. It takes the intake, the launcher and
the cameras from `Robot.java`, so there is no autonomous to write. It is for robots that launch POLLEN. The base autonomous below does the same
steps every time, and is easier to change.

## The base autonomous for each side

There are four programs, one for each side of each alliance. As they come, they only drive. Fill in the lines marked
**TODO** with your mechanisms.

| On the Driver Station | File | For the side where your HIVE begins with its |
|---|---|---|
| RED audience side, BLUE far side | [`OpenSideAuto.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autos/OpenSideAuto.java) | opening up |
| RED far side, BLUE audience side | [`ClosedSideAuto.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autos/ClosedSideAuto.java) | opening down |

**Open side:** drives to the launching spot and launches, collects from the LOADING ZONE, goes to the other end of the
HIVE to launch into the opening that is up now, and parks.

**Closed side:** waits until your partner has tipped the HIVE, then launches, collects, launches again and parks. Ask your partner
before the match when that will be, and set the time with the dpad between INIT and START.
[This is how that works](mechanisms.md#choose-something-before-start), if you want to choose more.

Everything is written for red and turned around for blue, so each file is one program to maintain.

### Fill it in

```java
robot.drive.follow(toLaunch).with(robot.launcher.trackDistance(
        () -> robot.drive.distanceTo(Biobuzz.hive(alliance, true)))),
...
private Command launch() {
    return sequence(
            waitUntil(robot.launcher::ready).timeout(1.0),
            robot.intake.in().timeout(1.5));
}
```

[`ExampleAuto.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/examples/ExampleAuto.java) is a finished one for
a made-up robot. Watch it in the [simulator](dashboard.md#the-simulator). Would you rather have `init()`, `loop()` and a state machine? Then begin
with [`ExampleOwnAuto.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/examples/ExampleOwnAuto.java). [How that works](own-opmodes.md)

### Before every match

1. Switch the robot on early, and press INIT as soon as it stands on the field. It uses the time until START to
   [practice](how-it-works.md#why-is-it-quick-from-the-first-loop).
2. Load the robot and put it exactly in its starting place. You can take your time.
3. Let go. After about a second and a half the screen says **READY**: the gyro has calibrated, and the robot takes this place as
   its `startPose()`. If someone touches it again, it says WAIT until everything is quiet.
4. Press START.

## Numbers to know

Field coordinates are explained in [Paths](paths.md#where-things-are).

| Place, for red | x, y, heading |
|---|---|
| Start, audience side, 18 inch robot against the wall | 61.6, -12.75, 180° |
| Launching spot, audience side | 44, -12.75, 180° |
| Launching spot, far side | -44, -12.75, 0° |
| LOADING ZONE, front of the robot in it | -35, -57, -90° |
| Middle of the raised HIVE opening | ±16.5, -12.75, 58 inches high |

In code: `Biobuzz.hive(alliance, audienceSide)` is the opening to aim at.

The HIVE frame stands on two bars from x = -19.5 to 19.5, at y = -24.5 and 24.5, with a beam between them. Keep the robot
outside them. `robot.drive.findWayTo(...)` does that by itself, and in an autonomous it also
[stays on your side of the field](paths.md#let-the-robot-find-its-own-way), as rule G402 wants it.

These come from the FTC SDK's tag library, the Competition Manual and measurements of FIRST's field model by the
[dsim](https://github.com/genius0412/dsim) project. Always check the current manual, and measure your own field.

## Update it for next season

A game is one file: [`Biobuzz.java`](../lodestar/src/main/java/io/github/rejatkrishnan/lodestar/season/Biobuzz.java).

1. Copy it, and give the class the new game's name.
2. Change `name()`.
3. In `tags()`, add one line for each AprilTag: its number, size, and where its center is.

   ```java
   map.tag(11, 6.5,  70.5, -35.0, 30.0);   // id, size of the black square, then x, y and height in inches
   ```

   For a tag that moves between fixed places, give all of them, as `cell(...)` does.
4. In `draw(...)`, change the shapes for the dashboard: boxes, lines, circles and words.
5. In `obstacles()`, list what stands on the floor, as boxes and circles. The [path maker](paths.md#draw-it-in-your-browser) warns
   when a path touches one of them, and [`findWayTo(...)`](paths.md#let-the-robot-find-its-own-way) drives around them. In `offLimits(start)`, say
   where a robot has no business during an autonomous. If the rules let it go everywhere, leave that out.
6. In `begin(...)`, put everything on the field that can move where it is before a match. The simulator and [dry runs](dashboard.md#dry-run)
   start like that. If only the robots move, leave this out.
7. In `Robot.java`, write `game(new TheNewGame())`.
8. For teams that use [FTC Blocks](blocks.md): in `pathsForBlocks()`, write the paths that their path maker begins with. Then change one word in
   [`BlocksRobot.java`](../lodestar/src/main/java/io/github/rejatkrishnan/lodestar/ftc/BlocksRobot.java): `SEASON = new TheNewGame()`.
   The programs in `download/blocks` drive these paths by their names. The tests run them, so you will hear about a name that is gone.

Nothing else in the library knows about the game. The base autonomous programs in `TeamCode` and in `download/blocks` are for you to rewrite.

### Let other teams have it

They get Lodestar from this repository's `maven` folder. To put a new version there:

1. Raise the number in [`Lodestar.java`](../lodestar/src/main/java/io/github/rejatkrishnan/lodestar/Lodestar.java), in
   [setup](setup.md#add-lodestar-to-a-project-you-already-have) and in the README. Say what is new in
   [`CHANGELOG.md`](../CHANGELOG.md).
2. In the terminal, run `./gradlew lodestar:test lodestar:publishToRepository`.
3. Commit everything, with the folders `maven` and `download`, and push. GitHub then runs all tests and every autonomous again. The badge at the
   top of the README shows the result.

Never change a version that is already on GitHub. Android Studio downloads each version only once, so teams that have it would
not get the change.

Control Hubs run Android 7.1, which lacks some newer parts of Java, such as `String.join`, `java.time` and `java.nio.file`. Code
that uses them compiles, but then stops the robot. The same goes for static methods of Java's own interfaces, such as
`Comparator.naturalOrder()`: they work from Android Studio, but not after a team has uploaded the library in the browser. The tests look for those.
