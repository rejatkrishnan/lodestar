# What is new in Lodestar

To update, change the version number in `build.dependencies.gradle` and press **Sync Now**. If you cloned this repository, pull
it instead.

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
