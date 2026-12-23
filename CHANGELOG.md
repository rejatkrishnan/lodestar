# What is new in Lodestar

To update, change the version number in `build.dependencies.gradle` and press **Sync Now**. If you cloned this repository, pull
it instead.

## 0.5.0, December 23, 2026

After a run you can see what the robot did, and read what went wrong.

- **A page for every run.** On the robot it is <http://192.168.43.1:8888/runs>. It shows the planned and the driven way, the speed, the
  battery and every mechanism over time, and says in words what to fix: a loose plug, a weak wheel, an arm that is blocked, a wall in
  the way. [How to use it](docs/runs.md).
- **The robot writes down whole matches,** also in driver control, and every command and warning with them. It keeps the last 40 runs.
  Before, it was the last 12, and about a minute of each.
- **It brakes earlier on a slippery floor.** While it takes off, it finds out how much grip the floor has. With a third of the usual grip
  it slid 1.5 inches past its goal before. Now it is 0.1.
- **A robot that has touched a wall drives on at full speed.** Before, it could take the wall for a slippery floor and stay slow.
- **`turnTo` and `goTo` stop where they should.** A quarter turn went 8 degrees too far and came back. Now it is 0.1 degrees, and it
  takes 0.6 seconds instead of 0.8. A `goTo` with a turn went 2 inches too far, and does not any more.
- **Lifts, arms and turrets that nobody has tuned move calmly.** Until now they could shake at full power. Write how many encoder ticks
  make one degree or one inch, and they work. [Tuning](docs/tuning.md#turret) makes them quicker and more exact.
- **A path may begin somewhere else than where the robot is.** The next step of the program now waits until the robot has arrived. The
  same goes for a robot that is pushed away at the end of its path.
- **Three odometry wheels: one that jams no longer costs the heading.** In 1 of 200 such cases the robot had lost it, by 25 degrees at worst.
- On the dashboard, the text at the top says WAIT or READY like the Driver Station, and the buttons stay where they are. In a small
  window, Stop could slide under the mouse after a click on Start.

You do not have to tune again. If you copied the `simulator` folder into your own project, copy it again.

## 0.4.1, December 23, 2026

Update if one of your paths turns on a short piece in the middle.

- **The robot keeps the heading that you wrote.** On a short piece, less than about a foot, a part of the turn could get lost. The
  robot then drove on facing the wrong way. After `.lineTo(20, 0).lineTo(20, 6).turnTo(90)` it was 50 degrees instead of 90, for
  example. A turn on the last piece of a path was always right.
- **The path maker loses nothing when you are faster than its answers,** for example on slow Wi-Fi. A speed limit typed right after
  another change could end up in the wrong place in the code.
- **New path** also works when the last path ends in a corner of the field.
- The code scrolls sideways to the numbers that you change.

## 0.4.0, December 23, 2026

Paths are easier to make now, and some that the robot gave up on before now work.

- **A path maker in your browser.** Drag a point on the field, and the numbers in your own Java file change. It shows how long the
  path takes and warns about walls and field elements. [How to use it](docs/paths.md#draw-it-in-your-browser).
- **The simulator takes in changed code by itself.** Save your file and press **Init** again. If your code has a mistake, the page
  says which line it is in, and the simulator goes on with the code from before.
- **One path can drive straight in and straight back out.** With 0.3.0 and older the robot stopped at the turning point and gave up
  there, so an autonomous needed two paths for that.
- **Very tight curves work.** Where a curve turns back on itself, the robot now stops for a moment instead of missing the turn.
- **Short moves with a big turn are cleaner.** On a move of an inch or two, the robot could turn up to 36 degrees too far and come
  back. Now it is 6 at most.
- **A robot that is pushed against a wall notices it within about a second,** and goes on with the next step.
- **The dashboard on a real robot no longer shows Init, Start and Stop.** Those buttons belong to the simulator and did nothing on
  a robot. Use the Driver Station there.

If you copied the `simulator` folder into your own project, copy it again.

## 0.3.0, December 23, 2026

Cameras are easy to set up now, and driver control knows where the robot is.

- **Measuring a camera with a ruler is enough.** While it drives, the robot learns how the camera is really turned and tilted, how
  late its pictures are, and where each HIVE really rests. In simulated matches with a webcam it stops 0.4 inches from its goal.
  With 0.2.0 it was 1.4.
- **It says what is wrong.** If the camera is not where `Robot.java` says, or an autonomous starts in the wrong place, you can
  [read that](docs/cameras.md#if-it-says-that-something-is-wrong) on the Driver Station and the dashboard, with the numbers to type.
- **Every webcam works,** also those whose lens the FTC SDK does not know. **Lodestar 4: Calibrate Camera** measures the lens once.
- **Driver control finds out where the robot is.** Put it down anywhere. Once its camera sees two tags, it knows its place and which
  way it faces. [How that works](docs/cameras.md#in-driver-control).
- **Driver control starts where the robot really stands,** even if autonomous was cut off in the middle of a drive. This also
  works without a camera.
- **Up on the stick is right from the start.** If no autonomous ran before, the way the robot faces at INIT counts as away from the
  driver.
- `robot.drive.setHeading(90)` says which way the robot faces.
- Test Drive and Test Path leave cameras out, because they check the odometry.

If you changed the filter's settings: `mountAngle`, `timing` and `heightTolerance` are gone, because it finds these out by itself.

## 0.2.0, December 23, 2026

The first version meant for other teams. If your project says 0.1.0, change it: that number was used again and again while
Lodestar was being written.

New since the last of those builds:

- The simulator also runs in a [project you already have](docs/dashboard.md#the-simulator), next to Pedro Pathing or Road Runner.
- `gradlew simulator:autos` tries every autonomous once, in a few seconds, and says how long each takes and where it ends.
- [A guide for teams that switch](docs/switching.md) from Pedro Pathing or Road Runner.
- When a gyro error only shows at a stop, Lodestar now also takes it out of the way to that stop.
- Auto Tune stays inside its 3 tiles by 3 tiles with every robot we simulated.
- `everyLoop()` and `show()` wait until your autonomous has begun.
- The Driver Station, the dashboard and the logs say which version is running.
