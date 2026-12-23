# What is new in Lodestar

To update, change the version number in `build.dependencies.gradle` and press **Sync Now**. If you cloned this repository, pull
it instead.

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
