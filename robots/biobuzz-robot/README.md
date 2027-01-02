# The programs of our BIOBUZZ robot

The complete code of one real robot that runs on Lodestar: driver control with one button for a whole round, and autonomous programs for every side.

**This is not part of the library.** Nothing here is built or installed unless you ask for it. The motor and servo names, servo places, speeds and sizes fit this one
robot, and they can break another one: its two servos hit each other if they move at the same time. Start your own robot with the
[`Robot.java` in TeamCode](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java), and take ideas from here.

It needs Lodestar 0.38.0 or newer. An earlier version has run on the robot. The newest changes, most of all the driver control, have only run in
simulation so far.

The robot: mecanum wheels, a goBILDA Pinpoint, an intake at the front, a flywheel that launches forward over the intake, one servo that stops the balls,
one that pushes the last ball up, and a webcam that looks at the HIVE.

## Driver control: Drive RED and Drive BLUE

**Hold the right bumper, pick up 4 balls, let go, press B.** The robot drives to the opening of the HIVE that is up, launches all 4, closes the stop
and buzzes long. Then the sticks are yours. Moving a stick takes over at any time.

| First gamepad | What it does |
|---|---|
| Left stick, right stick | Move, turn. Up is always away from your wall. Slows down right before the HIVE's frame and the FLOWERs |
| Left bumper, held | Drives slowly |
| **Right bumper, held** | Collects. After letting go, the intake holds the balls gently for 0.8 s |
| **B** | Drives to the launch place at full speed and launches all 4. Can push other robots |
| **X** | The same, careful: half speed |
| **A** | Back to where you pressed B or X |
| **Left trigger** | End of the match: launches the balls that are left, and parks |
| Right trigger, held | Launches from where the robot stands, front bumper 28 inches from the opening |
| Y, held | You drive, the robot keeps pointing at the opening that is up |
| Right stick pressed, held | You drive, the robot stays square to the walls |
| D-pad left, right | Tells the robot which opening is up, as you see it |
| D-pad down, held | Pushes balls out |
| D-pad up, held for 1 s | From now on it launches from this place |
| BACK | Sets the direction. Held for 1 s in the corner at your left hand, it also sets the place |

| Second gamepad | What it does |
|---|---|
| D-pad up, down | Launcher 50 RPM faster or slower. The robot remembers it |
| A, held | The last ball is stuck: the pusher comes up once more |
| Y | Lays the robot flat against a wall close by, to set its place again |

By itself:

- After an autonomous, the camera goes on watching the HIVE and says which opening is up. If the HIVE tips during a launch, the robot stops feeding and
  takes the rest to the other opening. Without an autonomous before, use the D-pad left and right. The Driver Station says which of the two is the case.
- One ball can still go while the HIVE begins to tip.
- Three short buzzes: the flywheel is stuck or too slow. Four buzzes: time to park.
- It counts on 4 balls. It has no sensor that tells how many are in.

## Simple Drive RED and Simple Drive BLUE

Driver control without the stop and the pusher, for when balls get caught on them. It never moves these two servos, and they may be missing.
**Hold the left trigger for the intake and the right trigger for the flywheel**, each on its own or both together. The sticks, the left bumper, D-pad down
and BACK on the first gamepad and D-pad up and down on the second do the same as above. There is no button that drives or launches by itself.

**Simple Drive PUSHER RED and BLUE** do the same and also move the pusher: up while D-pad up on the first gamepad is held, and down after letting go. At
START it goes down. They never move the stop. The two can hit each other, so put the stop out of the pusher's way, or take it off.

## Autonomous programs, each for RED and BLUE

| Program | Start | What it does |
|---|---|---|
| CORNER | Red: audience wall. Blue: the wall across, turned by 180 degrees | Launches 4, collects the 4 corner balls, launches them, parks |
| OTHER SIDE | The other wall | The same. Nobody else may be in the corner |
| ANYWHERE | Any legal place against a wall, chosen at INIT | The same |
| PARTNER | The other wall, with a partner that runs CORNER | Launches 4 and leaves the corner to the partner |
| SMART, audience side or far side | That wall | Plans its own way |

Load all 4 balls on the intake side, behind the closed stop, after INIT. Hands off until READY.

**New place? Press Y on the first gamepad during INIT** (not in SMART). Then only the wheels move. Press Y again to do everything.

ANYWHERE at INIT: D-pad left and right move along the walls, up takes the next wall, X another side of the robot, A lets the camera choose, B after
moving the robot. Press START only when the place on the Driver Station is right. Not in the corner with the balls, in the LOADING ZONE, or touching a
FLOWER.

## Setup

- `Mechanism check` tries the intake, the flywheel and both servos.
- `Hub voltage` shows the battery's voltage as each hub measures it, and the lowest since START. Nothing moves.
- All numbers are in `Robot.java`: servo places, speed, size, camera. The robot is 370 mm tall, so driver control also
  drives underneath the HIVEs. Change `HEIGHT` if something taller comes onto it. The autonomous programs always drive around them.
- If `TIMES NOT AT SPEED` shows and balls are left over: set `feedPause` to 0.6 on the dashboard.
- "Webcam 1" has to be in the robot configuration, or `USE_CAMERA = false`.

## Build it

**In this project,** open `gradle.properties`, take away the `#` in front of `robot=biobuzz-robot` in the last line, and press **Sync Now**. From then
on, Run and Push in Android Studio take the programs in this folder, and not the ones in `TeamCode`. To try all of the autonomous programs on a
computer, without a robot, use the terminal: `./gradlew simulator:autos -Probot=biobuzz-robot`.

**In another project,** copy `Robot.java`, `DriverControl.java`, `SimpleDrive.java`, `HubVoltage.java`, `Tuning.java`, `HiveWatch.java` and `TwoPlaceServo.java` into
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`, and the others into `autos/` there. They replace the files with the same names.

## What is proven

CORNER RED has run on the robot in earlier versions. The launcher scatters, so no number of scored balls is promised. In simulation, all
autonomous programs parked in time. From all 77 places, ANYWHERE launched both sets and parked after 27.5 s at the latest. In driver control, B
took about 6 to 8 s from the press until all 4 were launched and the sticks were free, or 11 to 13 s when the HIVE tipped on the way and the rest went to
the other opening. No run with B, X or the left trigger touched the HIVE or a FLOWER. There were no other robots on the field.
