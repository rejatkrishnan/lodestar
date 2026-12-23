# Troubleshooting

## Getting it to build

| You see | Do this |
|---|---|
| "Could not find com.android.tools.build:gradle" | Connect to the internet and press Sync again. |
| "Unsupported class file" or a Java version message | In **Settings > Build Tools > Gradle**, choose the JDK that came with Android Studio. |
| "Could not find io.github.rejatkrishnan:lodestar" | Check the `maven { url = ... }` line in `build.dependencies.gradle`. |
| The Lodestar programs are not on the Driver Station | `Tuning.java` is missing from TeamCode. |

## When you press INIT

| You see | Do this |
|---|---|
| WAIT. Hands off the robot, so that its gyro can calibrate | Let go of the robot. After about a second and a half without a touch it says READY. You can load it and move it before that, as often as you like. |
| It never says READY | Something shakes the robot, such as a servo that hums, a wobbly table, or people walking on a soft floor. You can press START anyway: an autonomous then calibrates for a third of a second first. |
| There is no motor called "..." | The name in `Robot.java` is not in the robot configuration. The message lists the names that are. |
| This robot has not been tuned, or was tuned with other odometry | Run **Lodestar 1: Auto Tune**. Until then only the sticks move the robot. |
| The Pinpoint says that the wheel on its X (or Y) port is missing | Check that cable. |
| The robot configuration has no IMU | Add the Control Hub's IMU on I2C bus 0. |

## Auto Tune stops

| It says | It usually means |
|---|---|
| The odometry is not sending readings | A loose cable, or the wrong name. |
| The heading is changing while the robot sits still | Someone touched it during INIT. Press INIT again and leave it alone. |
| The ... motor did not move the robot | That motor's power cable, or its name. |
| The robot spun instead of driving forward | Two motors have each other's names. |
| The forward odometry wheel did not turn | It is off the floor, unplugged, or swapped with the strafe wheel. |
| The odometry wheels seem to be ... inches from the center, which is too far | The wrong wheel type in `Robot.java`. |
| The measurements do not fit together, or do not add up | A wheel or an odometry wheel slips on its shaft, or the battery is low. |
| The robot strayed ... inches from its test path | Something is loose, or the battery is low. |
| ... because the Control Hub stopped for ... seconds | The hub was busy. Restart the robot, and close other pages on its Wi-Fi. |

## It drives, but not well

| The robot | Try |
|---|---|
| shakes or buzzes on the path or at the end | Check for a loose odometry wheel and run Auto Tune again. If it still shakes, `tuning().responsiveness = 0.7`. |
| stops in the middle of a path, and the Driver Station says that the odometry stopped sending readings | A cable came loose. Push in the plugs of the Pinpoint, or of the odometry wheels, and secure them with tape or a zip tie. |
| stops for a moment, drives on, and the Driver Station says that the Pinpoint lost its power | Its plug is loose. Lodestar has set the Pinpoint up again, but the robot may be a few inches off. Push the plug in, and secure it with tape or a zip tie. |
| makes the gamepad buzz three times while you drive | The odometry has stopped sending readings. The sticks still work, so finish the match. Then do what the Driver Station says. |
| drives toward its own front when you push the stick forward, and the Driver Station says that Lodestar no longer knows which way it faces | The odometry and the Control Hub's gyro have both failed. Check the cables, and restart the robot. |
| does not start a path, and the Driver Station says that the Control Hub's gyro stopped answering | Static electricity from the field tiles can do that. Press INIT again. If that does not help, restart the robot. |
| drives on, but the Driver Station says that the left or the right odometry wheel did not roll | That wheel jammed, left the floor, or its cable came off. With three wheels Lodestar can go on without it. Check it before the next match. |
| slides past the end | Run Auto Tune again, then `tuning().grip = 0.5`. Clean the mecanum rollers. |
| lifts its front or back wheels | Run Auto Tune again. It notices that, and keeps the push low enough from then on. If they still lift, add `tuning().maxAcceleration = 160;` to `Robot.java`, and lower the number until all wheels stay down. Moving heavy parts lower helps even more. |
| does not move in an autonomous or in Test Path | Read the first line on the Driver Station. The robot has not been tuned, or its odometry has changed since. |
| stops in the right place on the dashboard but the wrong place on the floor | [Correct the distance](tuning.md#correct-the-distance). Check that the odometry wheels keep touching the floor. |
| ends every path turned a little | An odometry wheel is loose. |
| misses every place to the same side, further each time | Nobody may touch the robot after READY. Look at `gyroError` in [the table of that run](#see-what-the-robot-did): more than 0.1 means that the gyro had calibrated wrongly. Lodestar corrects that from the first stop on. |
| is turned more and more the longer it drives | [Make the heading exact](tuning.md#make-the-heading-exact). |
| was good last week | Tune again. A new battery, wheel or 5 more pounds changes the numbers. |
| starts an autonomous by driving the wrong way | The robot is not where `startPose()` says. |
| drives sideways when the driver pushes the stick forward | Press BACK with the robot facing away from your wall. |
| does not drive to a spot, and the gamepad buzzes once | It does not know yet where it is. Let its camera see a HIVE, or run an autonomous first. |

## Mechanisms

| You see | Do this |
|---|---|
| NOT SET UP | Run **Lodestar 5: Tune Mechanisms**. It will not move until then. |
| The encoder did not count | The encoder cable must be in the port of the first motor you list. |
| The measurements did not agree with each other | A loose belt, chain or set screw. |
| A lift is off after someone moved it by hand before INIT | Start it with `lift.homeAgainstStop(-0.3, 0)`. |
| It shakes when it holds | Lower **Stiffness** on the dashboard. |

## Cameras

| You see | Do this |
|---|---|
| Position: not known until the camera sees tags | Normal in driver control when no autonomous ran before it. Turn the robot toward a HIVE. [Why](cameras.md#in-driver-control) |
| Tags in view is always 0 | Check focus and light, and tilt the camera up. |
| Tags in view, but none used | The start position or the camera's numbers in `Robot.java` are far off. |
| The camera is set up as ..., but the tags say ... | Type what the tags say into `Robot.java`. |
| Any other message about a camera | [What it means](cameras.md#if-it-says-that-something-is-wrong) |

## The dashboard does not open

- The laptop must be on the robot's Wi-Fi, and the address starts with `http://`, not `https://`.
- Turn off mobile data on a phone.
- `noDashboard()` must not be in `Robot.java`.

## The simulator does not start

| You see | Do this |
|---|---|
| It starts, but an OpMode is not in the list | The terminal says which files were left out, and why. A mistake in `Robot.java` takes every OpMode with it. Only OpModes that extend `LodestarAuto` or `LodestarTeleOp` are listed. |
| "Check this:" with a file and a line | Your code has a mistake there. Until it is gone and the file is saved, the simulator goes on with the code from before. |
| "Is the simulator already running in another window?" | Stop the other one first. |

## The path maker

| You see | Do this |
|---|---|
| A path with a line number and a message | The page cannot work this path out without running your code, for example because a number comes from a sensor. The robot still drives it. Write it with plain numbers or constants if you want to draw it. |
| "There is no path in this code yet" | It looks for `Path.from(...)` and `Path.after(...)` in the file you chose at the top. |
| "The robot is already where piece 2 ends" | Two points are in the same place, one after the other. Delete one of them. |
| A question about a file that was changed somewhere else | You also changed it in Android Studio. Choose which of the two you want to keep. |

## See what the robot did

The robot keeps a table of each of its last 12 runs: where it was on every loop, where it wanted to be, what it sent to
the motors, and what each mechanism did, such as a flywheel's speed, its goal and its power. Auto Tune keeps its raw
measurements the same way.

- `odometryRead` is 0 where a reading failed.
- `gyroError` is how many degrees per second the gyro was found to count too much. It is already left out of the heading.
- The columns that end in `Ms` say what took the time in each loop.
- The title of the last column says which version of Lodestar the robot ran.

With the robot connected in Android Studio, open **View > Tool Windows > Device Explorer** and go to
`sdcard/FIRST/lodestar/logs`. The files open in any spreadsheet.

Still stuck? [Open an issue](https://github.com/rejatkrishnan/lodestar/issues) with the message, your `Robot.java` and
the newest of those files.
