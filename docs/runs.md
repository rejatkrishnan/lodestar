# See what the robot did

The robot writes down every run. Afterwards, a page in your browser shows where it was at each moment and what every motor did.
It also says in words what went wrong, and what to do about it.

![The page after a run in which something pushed the robot: what went wrong, the field with the planned and the driven way, and everything over time](images/runs.png)

## Open it

1. Connect a laptop to the robot's Wi-Fi.
2. Open <http://192.168.43.1:8888/runs>, or click **Runs** at the top of the [dashboard](dashboard.md).
3. Run an OpMode. As soon as it ends, its run opens by itself.

The robot keeps its last 40 runs, even when it is switched off. Choose an older one in the list at the top. If the name begins
with "Dry run", it was a [simulated robot](dashboard.md#dry-run). Of these, the robot keeps the last three until it is switched off.

**Without a laptop,** press INIT again. The Driver Station then says the most serious thing that went wrong in the last run, and what
to do about it.

**In the simulator** it is <http://localhost:8888/runs>. Its runs are there until you close it.

**At home, without the robot:** **Save as CSV** puts a run on your laptop. Drop that file on the simulator's page to look at it
again.

## Read it

| Part | What it shows |
|---|---|
| What went wrong | The most serious thing first. Click on a time to look at that moment. |
| Field | Where the robot should have been (light orange) and where it was (blue). **Play** drives it again. |
| Over time | Every button that somebody pressed, every command, the speed, the battery, each mechanism and each servo. Move over a chart, and the robot on the field goes to that moment. Drag to look closer. |
| Rounds | After driver control with [the button that launches](teleport.md): how long each round took, from one launch to the next, and what that time went into. [How to get quicker](teleport.md#get-quicker) |
| Launches | Every ball that left the launcher: how fast its wheel turned right before, how much the ball slowed it down, and whether the robot moved meanwhile. [If your balls don't all fly the same way](#if-your-balls-dont-all-fly-the-same-way) |
| Drives | How long each path took, how far the robot strayed from it, and how far from its end the robot stopped. Click on one to look at it. |
| Drive wheels | How hard each of the four pushed, compared with their average |

The blue line is what the robot thought. If its odometry wheels slip or its gyro drifts, it does not notice, and really was
somewhere else. So also look at the robot itself. In the simulator, a gray line shows where it really was.

## What it finds

| Trouble | For example |
|---|---|
| A hub failed | It had no power for a moment, or it did not answer. The page says how often, for how long, and which cable to check |
| It lost track of where it is | A plug of the odometry is loose, an odometry wheel jammed or counts backward, encoder cables are mixed up, somebody touched the robot while its gyro calibrated, or a wall showed that it was a few inches off |
| It did not drive as it should | A button did nothing because the robot did not know where it was, another robot hit it, one of its corners pushed something along, a wall was in its way, `findWayTo(...)` ran into something and went around it, a path began somewhere else than where the robot was, the floor is slippery, a drive motor did nothing, the cables of the drive motors are mixed up, one drive wheel pushes less than the others, two of them carry too little weight, the motors react later than in Auto Tune, or the robot shakes |
| A mechanism did not do its job | The launcher never got to its speed, balls left it while it was too slow, the arm is blocked, an encoder does not count, or a lift shakes |
| The program was held up | A wait ended only because its time was up, the 30 seconds were over too early, or some code of yours takes so long that no command can begin or end meanwhile |
| The battery is weak | It dropped below 9 volts, or much further than a good one would. The page says how many ohms the battery and its wires have inside, so you can compare your batteries: the fewer, the better |

We broke simulated robots in about 30 ways to test this. After a good run it says "Nothing went wrong".

## If your balls don't all fly the same way

Look at **Launches** first. It tells you whether the reason is in your program or on the robot. Nothing on the robot sees a ball leave, but each one
slows the launcher's wheel down for a moment, and that shows in its speed.

1. **Was the wheel at its speed before each ball?** Numbers that are too far off are bold. Then let each ball wait for `launcher.ready()`, or feed them
   more slowly. Is the first one right, and each one after it slower? Then the wheel needs more time between two balls. The column "back at speed"
   says how much.
2. **Did the robot stand still?** The last column should say less than half an inch and one degree. If it says more, wait until the robot has
   arrived before you open the gate.
3. **Was both the same for all balls?** Then your program did its part, and the page says so. What is left is on the robot: worn balls, how firmly the
   launcher squeezes a ball, a wheel that is dirty or slips on its shaft, or a hood or turret that gives way a little. Launch the same ball five
   times, and then five different ones. If only the different ones scatter, it's the balls. Otherwise it's the launcher.

How much a ball slowed the wheel down is only about right, because the log has one number per loop, and the motor pushes again at once. So a
difference of a third says nothing.

The list needs a launcher that is a [`Flywheel`](mechanisms.md) with an encoder. Balls that hardly slow it down don't show.

## The table behind it

**Save as CSV** gives you a table with one line for each loop. It opens in any spreadsheet.

| Column | What it says |
|---|---|
| `x`, `y`, `heading` | Where the robot thought it was, in inches and degrees |
| `forwardSpeed`, `leftSpeed`, `turnSpeed` | How fast it moved, in inches and degrees per second |
| `mode` | 1 on a path, 2 while it holds a place or drives straight to one, and 0 for the sticks |
| `targetX`, `targetY`, `targetHeading` | Where it should have been |
| `positionError`, `headingError` | How far it was off |
| `distanceLeft`, `targetSpeed` | How far to the end of the path, and the fastest that it should go at this point |
| `pathSeconds` | How long the whole path should take |
| `floorGrip` | The grip of this floor. 1 is as good as where the robot was tuned |
| `twist` | How unevenly the robot stands on its wheels. Above 0 the front left and back right ones carry less weight than the other two, below 0 they carry more. From 0.1 on it is worth mending |
| `reactionMs` | How many milliseconds a command takes until it reaches the wheels, as far as the robot has learned by now |
| `responsiveness` | How firmly the robot corrects itself. It gets smaller when the robot shakes |
| `frontLeft` to `backRight` | The power of the drive motors, from -1 to 1 |
| `volts` | The battery |
| `batteryOhms` | What the battery and its wires have inside, in ohms, once the robot has driven enough to tell, and 0 before that. A good one has about 0.1. With 0.19 or more it is worn out, or a plug or switch on the way to the hub is bad |
| `odometryRead` | 1 for a good reading of the odometry, 0 for one that failed, and 2 while the drive wheels stood in for it |
| `gyroError` | How many degrees per second the gyro was found to count too much. That is already left out of the heading |
| `motorDead` | A drive motor that does nothing: 1 to 4 in the order of `motors(...)`, and 0 as long as they all work |
| `motorAsked`, `amps` | The drive motor whose current the robot looked at in this loop, numbered the same way, and what it drew. [Why it looks](how-it-works.md#what-must-each-wheel-do) |
| `sensorsMs`, `commandsMs`, `mechanismsMs`, `motorsMs` | What took the time in each loop |
| `tagsInView`, `tagsUsed`, `sureToInches` | With a camera: the tags it sees, how many readings it has used so far, and how exactly it knows its place |
| `tagsSeen` | With a camera: each tag in a new picture. Its name, how many inches it was ahead of the lens, to the left of it and above it, and how many milliseconds old the picture was |
| `lift`, `lift goal`, `lift power`, `lift ready` | The same four for each lift, arm, turret and flywheel. `ready` is 1 at the goal |
| `beam` | The same for each [sensor](mechanisms.md#sensors): 1 while it sees something, otherwise 0 |
| `servo claw` | What each servo was told, from 0 to 1, under its name in the robot configuration. A servo can't say where it really is |
| `event` | START, every button that somebody pressed or let go, every command that began or ended, every warning, when and why `findWayTo(...)` took a new way, how far off the robot was when it lay flat against a wall, when it tried [whether its cables are mixed up](how-it-works.md#when-cables-are-mixed-up), where each camera sits, and when the robot [has found one](cameras.md#it-finds-its-camera-by-itself) or has noticed that somebody has moved it |

The last titles name the version of Lodestar, the OpMode and the size of the robot.

The files are in `sdcard/FIRST/lodestar/logs` on the Control Hub. With the robot connected in Android Studio, open **View > Tool
Windows > Device Explorer** to get many of them at once. Auto Tune keeps its measurements there, too.
