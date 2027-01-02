# Troubleshooting

Did something go wrong while the robot drove? First [see what the robot did](#see-what-the-robot-did). That page often names the reason.

Does something not move, or not as it should? Put the robot on blocks and run **Lodestar 7: Check Robot**. In about a minute, it finds
[loose cables and broken parts](check.md).

## Getting it to build

| You see | Do this |
|---|---|
| "Could not find com.android.tools.build:gradle" | Connect to the internet and press Sync again. |
| "Unsupported class file" or a Java version message | In **Settings > Build Tools > Gradle**, choose the JDK that came with Android Studio. |
| "Could not find io.github.rejatkrishnan:lodestar" | Check the `maven { url = ... }` line in `build.dependencies.gradle`. |
| The Lodestar programs are not on the Driver Station | `Tuning.java` is missing from TeamCode. |
| Something while you **Push** | [What it means](push.md#if-something-goes-wrong) |
| "..." still has the code from before your push | This program was waiting for START when your new code came. Press STOP, then INIT. |
| Something else, with FTC Blocks or OnBot Java | [What it means with Blocks](blocks.md#if-it-does-not-work), and [with OnBot Java](onbot-java.md#if-it-does-not-work) |

## When you press INIT

| You see | Do this |
|---|---|
| WAIT. Hands off the robot, so that its gyro can calibrate | Let go of the robot. After about a second and a half without a touch it says READY. You can load it and move it before that, as often as you like. |
| WAIT a moment. The robot has just been switched on, and its app is still loading | It says READY a few seconds later. If you press START anyway, an autonomous waits a little before it drives, and a driver can drive right away. [Why](how-it-works.md#why-is-it-quick-from-the-first-loop) |
| It never says READY | Something shakes the robot, such as a servo that hums, a wobbly table, or people walking on a soft floor. You can press START anyway: an autonomous then calibrates for a third of a second first. |
| There is no motor called "...", no servo called "..." | These names in `Robot.java` are not in the robot configuration. The message says which names are there instead. Capital letters, spaces and signs may differ, but nothing else. If it says that something else has the name, such as "claw" is a Motor, then its type is wrong in Configure Robot. |
| This robot has not been tuned, or was tuned with other odometry | Run **Lodestar 1: Auto Tune**. Until then only the sticks move the robot. |
| The Pinpoint cannot see the odometry wheel on its X (or Y) port | Check that cable. |
| The Pinpoint, or the OTOS, does not answer | Check its cable, and that it is on the right I2C port in the robot configuration. It may be plugged in now: a moment later, the message is gone. If you have to play without it, press START anyway. The robot goes by its [drive wheels](setup.md#odometry-wheels). |
| The OTOS cannot see the floor | Put the robot down on the tiles. If it stands there already, the [OTOS](setup.md#sparkfun-otos) is not 10 mm above them, its lens is dirty, or the yellow tape is still on it. |
| The robot configuration has no IMU | Add the Control Hub's IMU on I2C bus 0. |

## Auto Tune stops

| It says | It usually means |
|---|---|
| The odometry is not sending readings | A loose cable, or the wrong name. |
| The heading is changing while the robot sits still | Someone touched it during INIT. Press INIT again and leave it alone. |
| The ... motor did not move the robot | That motor's power cable, or its name. |
| The ... motor stopped working | Its power cable came off while the robot tuned itself, or its wheel is loose. Check both ends of the cable and the set screws. |
| WHICH WAY DID IT GO? | The names in `motors(...)` are in another order than the wheels. That is no mistake: the robot sorts it out, and only you can see where its front is. [What to press](tuning.md#if-the-motor-names-are-in-another-order) |
| The robot spun instead of driving forward | Two mecanum wheels are swapped. Seen from above, the rollers have to form an X. With an OTOS or without odometry wheels, it can also be two motors that have each other's names. |
| The names in motors(...) are in the wrong order | Only without odometry wheels, or with an OTOS. All four motors have another one's name, left and right or front and back. The robot then drives like its own mirror image. The message says how to find out which of the two it is. |
| The forward odometry wheel did not turn | It is off the floor, unplugged, or swapped with the strafe wheel. |
| The two kinds of odometry wheels are mixed up | The wheel that rolls when the robot drives ahead belongs into the Pinpoint's X port, and the other one into its Y port. For wheels at a hub, swap their names in `Robot.java`. |
| The odometry wheels seem to be ... inches from the center, which is too far | The wrong wheel type in `Robot.java`. |
| The OTOS did not see the robot move, or seems to be ... inches from the center | If the robot moved, the [OTOS](setup.md#sparkfun-otos) is not 10 mm above the tiles, its lens is dirty, or the yellow tape is still on it. If the robot did not move, two motors have each other's names. |
| The encoder of the ... motor does not count | Without odometry wheels, all four drive motors need their thin encoder cable, in the port with the same number as the motor. |
| When the ... wheel turned, the encoder of the ... motor counted | Swap the encoder cables of those two motors. |
| The robot did not drive ahead, or did not slide to its left | Two motors have each other's names, or two mecanum wheels are swapped. Seen from above, the rollers have to form an X. |
| The measurements do not fit together, or do not add up | A wheel or an odometry wheel slips on its shaft, or the battery is low. |
| ... lost its power for a moment, had no power for a moment, or does not answer. Then tune again | A cable came loose while the robot tuned itself, so its numbers would have been wrong. The message says which cable to check. **Lodestar 5: Tune Mechanisms** stops for that, too. |
| The robot strayed ... inches from its test path | Something is loose, or the battery is low. |
| ... because the Control Hub stopped for ... seconds | The hub was busy. Restart the robot, and close other pages on its Wi-Fi. |

## It drives, but not well

| The robot | Try |
|---|---|
| shakes or buzzes on the path or at the end | Check for a loose odometry wheel and run Auto Tune again. Lodestar notices most shaking and corrects more gently after a moment. The [page of that run](runs.md) then says which `tuning().responsiveness` to write in `Robot.java`. |
| turns a little to the same side whenever it starts hard | Two of its wheels carry less weight. [What to do](tuning.md#if-it-says-that-two-wheels-carry-less-weight). |
| stops in the middle of a path, and the Driver Station says that the odometry stopped sending readings, or that the Pinpoint or the OTOS does not answer | A cable came loose. Push in the plugs of the Pinpoint, the OTOS or the odometry wheels, and secure them with tape or a zip tie. With a Pinpoint or an OTOS, also [plug in the encoder cables of the drive motors](setup.md#odometry-wheels) and run Auto Tune. Next time, the robot then drives on. |
| drives on, but the Driver Station says that it goes by its drive wheels | The Pinpoint or the OTOS has failed, and the sentence before that says why. The drive wheels stand in for it, but they are less exact. Check its cables before the next match. |
| drives on, but the Driver Station says that one of the odometry wheels, or all of them, stopped rolling along with the robot | The wheel is jammed, for example by a string or a bit of foam, it no longer touches the floor, or its cable is off. The drive wheels count in its place, but they are less exact. Turn the wheel by hand, and check its spring and its cable before the next match. |
| drives on, but the Driver Station says that the odometry sensor counts much less than the robot drives | The OTOS is not 10 mm above the tiles, or its lens is dirty. |
| drives on, but the Driver Station says that the OTOS cannot see the floor | It is not 10 mm above the tiles, or its lens is dirty. It also happens for a moment when the robot tips or drives over something. |
| drives on, and the Driver Station says that the Pinpoint or the OTOS lost its power | Its plug is loose. Lodestar has set it up again, but the robot may be a few inches off. Push the plug in, and secure it with tape or a zip tie. |
| makes the gamepad buzz three times while you drive | The odometry has failed. The sticks still work, so finish the match. Then do what the Driver Station says. |
| stops, and the Driver Station says that the encoders of the drive motors do not count the way their motors push | Their encoder cables are mixed up. Each belongs in the encoder port with the same number as its motor. Then run Auto Tune. |
| drives toward its own front when you push the stick forward, and the Driver Station says that Lodestar no longer knows which way it faces | The odometry and the Control Hub's gyro have both failed. Check the cables, and restart the robot. |
| does not start a path, and the Driver Station says that the Control Hub's gyro stopped answering | Static electricity from the field tiles can do that. Press INIT again. If that does not help, restart the robot. |
| drives on, but the Driver Station says that an Expansion Hub had no power, or did not answer | One of its two cables is loose. The thick one brings its power, and the thin one its orders from the Control Hub. Push them in at both ends, and hold the plugs with a zip tie. A weak battery can also make a hub start again. [What happens then](mechanisms.md#when-a-hub-fails) |
| does nothing with some of its motors and servos, and the Driver Station says that an Expansion Hub does not answer | The same two cables. Everything on this hub works again as soon as it answers. |
| stops for a moment, and the Driver Station says that the Control Hub did not answer | Something metal may touch the hub, or static electricity from the field tiles has disturbed it. If it goes on, switch the robot off and on again. |
| drives on, but the Driver Station says that the left or the right odometry wheel did not roll | That wheel jammed, left the floor, or its cable came off. With three wheels Lodestar can go on without it. Check it before the next match. |
| drives on, but the Driver Station says that the encoder of a drive motor has stopped counting | Its thin cable came off. Lodestar goes on with the other three. Push it back in before the next match. |
| drives on, but the Driver Station says that a drive motor does nothing | The motor's power cable, the thick one, has come off, its wheel or a gear is loose on its shaft, or it has burned out. Lodestar drives with the other three, which takes about a third longer. Check it before the next match, and secure the plug with a zip tie or tape. |
| stops for a second after START, pushes back and forth, and drives on, and the Driver Station says that the cables of the drive motors are mixed up, or their encoder cables | The robot is right. It makes up for that, so you can play the match. But in the first inches it still goes the wrong way, so put the cables back as soon as you can: the thick ones, or the thin ones if it speaks of encoders. The message says which wheel each motor turns, or which one its encoder counts. [How it knows](how-it-works.md#when-cables-are-mixed-up) |
| stops, and the Driver Station says that some drive motors seem to have each other's cables, or that the drive wheels do not roll the way their motors push them | Only a robot without odometry wheels says this. Two motors have changed places with both of their cables, or even more is mixed up. The message names the motors if it can. Put both cables of each motor back where they were in the last Auto Tune, or run Auto Tune again. |
| goes somewhere else than it should, and nobody says why | Without odometry wheels, a robot [doesn't always notice](how-it-works.md#when-cables-are-mixed-up) when two motors have changed places with both of their cables. Check them. With any robot, check that it really stands where the program says that it starts. |
| does the same, and the Driver Station says that a drive motor turns the other way round than in Auto Tune | The two wires of its thick cable have changed places, or it has another gearbox now. Change them back, or run Auto Tune again. |
| does the same, but the Driver Station says nothing | Something held it, or its wheels slipped, so it did not go where its motors pushed it, and it made sure of its cables. They are right. On a stand it mostly does that once. If it does it again and again on the floor although nothing is wrong, write `noCableCheck();` into `Robot.java`, and please [send us the run](https://github.com/rejatkrishnan/lodestar/issues). |
| stops, and the Driver Station says that it only follows the sticks | The sentence before that says why. Two odometry wheels have each other's cables, one of them counts backward, or none of them rolls. The robot can't see where it goes then. Put that right before the next match. |
| stops, and the Driver Station says that it does not go where its motors push it | Something is plugged in or put together in another way than in Auto Tune, but the robot can't tell what. Check that each drive motor and each odometry wheel is in its own port. If they are, run Auto Tune again. |
| slides past the end | Run Auto Tune again, then `tuning().grip = 0.5`. Clean the mecanum rollers. |
| lifts its front or back wheels | Run Auto Tune again. It notices that, and keeps the push low enough from then on. If they still lift, add `tuning().maxAcceleration = 160;` to `Robot.java`, and lower the number until all wheels stay down. Moving heavy parts lower helps even more. |
| does not move in an autonomous or in Test Path | Read the first line on the Driver Station. The robot has not been tuned, or its odometry has changed since. |
| stops in the right place on the dashboard but the wrong place on the floor | [Correct the distance](tuning.md#correct-the-distance). Check that the odometry wheels keep touching the floor. With an OTOS, wipe its lens and run Auto Tune again. [Without odometry wheels](setup.md#no-odometry-wheels) this is normal for an inch or so. |
| ends every path turned a little | An odometry wheel is loose. |
| misses every place to the same side, further each time | Nobody may touch the robot after READY. [The page of that run](runs.md) says so if the gyro had calibrated wrongly. Lodestar corrects that from the first stop on. |
| is turned more and more the longer it drives | [Make the heading exact](tuning.md#make-the-heading-exact). |
| was good last week | Tune again. A new battery, wheel or 5 more pounds changes the numbers. |
| starts an autonomous by driving the wrong way | The robot is not where `startPose()` says. |
| drives sideways when the driver pushes the stick forward | Press BACK with the robot facing away from your wall. |
| does not drive to a spot, and the gamepad buzzes once | It does not know yet where it is, or somebody has carried it off the field since the last program. The first line on the Driver Station says so. Let its [calibrated](cameras.md#calibrate) camera see a HIVE, run an autonomous first, or [put it into the corner and hold BACK](teleport.md#it-has-to-know-where-it-is). |
| launches into the opening that is down | It has not seen that the HIVE has tipped. Without a camera, [tell it with the D-pad](teleport.md#which-opening-is-up). |
| launches too short or too far | Press up or down on the D-pad of the second gamepad until the balls go in. [How that works](teleport.md#how-fast-the-launcher-turns) |
| launches some balls too short and others too far, from the same place | The page of the run [says whether your program or the launcher is the reason](runs.md#if-your-balls-dont-all-fly-the-same-way). |
| waits on its way with `safe()`, and the gamepad buzzes twice | Its camera has seen another robot in the way. Move a stick to take over, or press the button for the aggressive mode. If nobody is there, [look at the picture of its camera](cameras.md#see-what-it-sees). |
| turns on its way with `safe()`, or drives slowly although nobody is in the way | It points its camera to where it will drive next. If no camera has seen the floor there in the last seconds, somebody could stand there. A second webcam that looks back, or one with a wide-angle lens, makes that rarer. [Which camera it takes](teleport.md#safe-or-aggressive) |
| stops for robots that are not there | [Look at the picture of its camera](cameras.md#see-what-it-sees) between INIT and START. It shows what the robot takes for another one: a shadow, a reflection, or a wall because the camera points higher than `Robot.java` says. |
| only runs its intake while you hold the button that collects | It needs [a webcam that sees the floor](teleport.md#picking-up-balls) and sends pictures, it has to know [where it is](teleport.md#it-has-to-know-where-it-is), and nobody may push a stick meanwhile. Let go of the sticks, and press the button again. |
| drives past balls, or beside them | [Look at the picture of its camera](cameras.md#see-what-it-sees) in your driver control, between INIT and START. Each ball that it knows has a green circle that fits it. If the circles are too large or too small, measure the camera again. If they fit, check `intakeWidth(...)` in `Robot.java`. |
| turns away before a ball is in, or thinks that it has more balls than it really has | The roller of its intake may sit too far back. [Measure where it touches a ball](teleport.md#picking-up-balls), and write that into `Robot.java`: `intakeReaches(-1)`. |
| launches each ball as soon as it picks it up, in a program of your own | The same roller picks up the balls and pushes them into the launcher, and that still turns. [Stop it first](mechanisms.md#one-roller-for-both). |
| stops collecting before it is full, or goes on although it is full | It only counts the balls that it has driven over, and [some get in or out without that](teleport.md#what-it-doesnt-know). Press the button twice, and it gets one more. [One sensor](teleport.md#count-them-with-a-sensor) counts better. |
| turns its intake around for a moment after it has picked up balls, or pushes one out again | That's on purpose. [A sensor counts its balls](teleport.md#count-them-with-a-sensor), rule G407 allows only 4, and a fifth one may be half way in. If the robot pushes one out although it had only 4, the sensor counts a ball twice. Its beam may shine through the holes of the balls: move it a little. |
| says that a sensor has not seen the last balls, or sees something all the time | Look at the tile of that sensor on the [dashboard](dashboard.md), and hold something in front of it. If nothing changes, its cable is loose, or a hit has moved it. Until it works, the robot counts with its webcam. |
| slows down where there is nothing while you drive by hand | That is `brakesForObstacles()` in [your driver control](paths.md#driver-control). The robot takes itself for somewhere else, right in front of the HIVE's frame or a FLOWER. Put its place right, with a [wall](paths.md#take-the-exact-place-from-a-wall) or a [camera](cameras.md), or take the line out. |
| does not drive with `findWayTo(...)`, and the Driver Station says that it found no way | There is no room for the robot, either on the way or at the place itself. Check `size(length, width)` in `Robot.java`, and what you have given to `avoid(...)`. In an autonomous it [stays on your side of the field](paths.md#let-the-robot-find-its-own-way). |
| does the same, and the Driver Station says that the place to drive to is in the HIVE frame, in the FLOWER or in the wall | Check the numbers of that place. They are for the middle of the robot, so the other half of it needs room there, too. |
| drives a long way around with `findWayTo(...)`, or around nothing | It ran into something and tried to get around it, or it is somewhere else than it thinks. Then [the page of that run](runs.md) shows a jump, or how far off it was. A thing in `avoid(...)` that has gone in the meantime does the same. |
| is off after a hard hit, or toward the end of a match | Let it [take its place from a wall](paths.md#take-the-exact-place-from-a-wall), or give it a [camera](cameras.md). |
| does not find the wall with `squareUp()`, and the gamepad buzzes once | The next wall is more than two feet away, the robot thinks that it is somewhere else, or something stands in its way. The [page of that run](runs.md) says which. |
| is off by the same amount after every `squareUp()` | Measure the robot again for `size(length, width)`, to the outside of what touches the wall. If its drive wheels are not centered in the frame, [say so](setup.md#if-the-drive-wheels-are-not-centered-in-the-frame). |
| gives up a turn at a wall | It has no room for its corners. Check `size(length, width)` in `Robot.java`. Then it moves away from the wall as far as they need. |

## Your own code

| It says | Do this |
|---|---|
| The command "..." took 1.2 seconds for one step. No other command could begin or end meanwhile | A command has to return right away, because nothing else gets its turn before that. Take `sleep(...)` and loops that wait out of it, and put `waitSeconds(...)` or `waitUntil(...)` into a [sequence](mechanisms.md#commands) instead. |
| update() of "..." took 1.2 seconds | The same in [a mechanism of your own](mechanisms.md#a-mechanism-of-your-own). |
| Nobody has looked at the sticks for 1.2 seconds, so the robot has stopped | Something in your driver control waits. Take `sleep(...)` and loops that wait out of it. A command with a `waitSeconds(...)` in it does the same without keeping the driver waiting. |
| 1.2 seconds passed between two loops | The same in `everyLoop()` or `show()`. If there is no such thing in your code, the Control Hub was busy with something else. Close other pages on its Wi-Fi. |
| robot.update() has not been called for 3 seconds | It belongs into every `loop()`, or into every loop that you write in a `LinearOpMode`. [How your code should look](own-opmodes.md) |
| "..." is started again in every loop, so it never gets any further | Start a sequence only once, for example with `gamepad1.aWasPressed()`, or when your state machine goes on to its next state. [Everything else you may ask for in every loop.](own-opmodes.md#driver-control) |
| Call robot.init(this) before robot.update() | `robot.init(this)` belongs into `init()`, or at the beginning of `runOpMode()`. In a `LodestarAuto` or a `LodestarTeleOp`, leave out both. They do that by themselves. |
| Call robot.init(this) at the beginning of init() or runOpMode() | It stands next to your fields, or in the constructor. FIRST's app hands over the hardware only after that. |
| This Robot has been in use before | Two OpModes share one `Robot`, for example because it is `static`. Write `private final Robot robot = new Robot();` into each of them. |
| robot.waitForStart(), runAndWait(...) or waitSeconds(...) is only for a LinearOpMode | `init()` and `loop()` have to return right away. [What to write there instead](own-opmodes.md#an-autonomous-with-a-state-machine) |
| A command has called robot.update(), and that was running the command | `robot.update()`, `robot.runAndWait(...)` and `robot.waitSeconds(...)` belong into the OpMode, never into a command. |
| lift's goal is not a number (NaN), so Lodestar ignores it | Java says `NaN` for zero divided by zero, for the square root of a number below zero, and for `Math.asin(...)` or `Math.acos(...)` of a number above 1. The lift stays where you sent it last. The message can also name a launcher's speed, a stick, or the place to drive to. Show the numbers that this one is worked out from with `telemetry.addData(...)`, and see which one is wrong. |
| The place in setPose(...) is not a number, or setPose(...) got null | The same, at the start. As long as nobody has said where the robot is, it drives nowhere by itself. Only the sticks move it. |
| lineTo(...) got something that is not a number, or a place that is on no field | The same in a path. The program ends there, because a path is made before it is driven. **Logcat** in Android Studio names the file and the line. |
| User code threw an uncaught exception: NullPointerException | Your code uses something that is not there yet, for example `robot.drive` before `robot.init(...)`, or a motor of your own that nobody has got from `hardwareMap`. **Logcat** in Android Studio names the file and the line. |

## Mechanisms

| You see | Do this |
|---|---|
| It launches with 3000 RPM, which is only a guess | Nobody has said yet how fast the launcher has to turn. [Find it out once](teleport.md#how-fast-the-launcher-turns), and the robot remembers it. |
| Not saved: ... | The robot could not write to its storage. The numbers count until it is switched off. The rest of the sentence says why. |
| NOT SET UP | Run **Lodestar 5: Tune Mechanisms**. It will not move until then. |
| The encoder did not count | The encoder cable must be in the port of the first motor you list. |
| lift's encoder does not count | Check its thin cable at both ends. Until then the lift goes by what it knows about its motor. [What that means](mechanisms.md#when-a-cable-comes-off) |
| arm's encoder does not count. Check its cable, and the one of its servo | One of these two cables is off, so only the stick moves the arm. When you have fixed it, the arm goes on by itself. |
| arm's encoder did not count for a moment | It works again, but its cable is loose. Check it before the next match. |
| arm has not moved yet, although its servo pushes, or its motor | Something holds it, or one of its cables is off. |
| arm seems to be at 150.0, but it can only go from -20.0 to 100.0 | Its [encoder knows how it is turned](mechanisms.md#an-encoder-of-its-own), and somebody has put it back on in another way. Run **Lodestar 5: Tune Mechanisms** again. |
| turret seems to be at 50.2, but it may as well be at -70.0 | Its [encoder turns more than once](mechanisms.md#an-encoder-of-its-own) on the way from one end to the other, and says the same at both places. Turn the turret closer to where your programs begin with it, then press INIT again. |
| arm's place may be off by up to 20, because its encoder did not count for a moment | Its cable is loose. Until you have fixed that, the arm moves slowly near its ends. Then put it where it belongs, and press INIT again. |
| lift's motor gets no power, or got no power for a moment | Check its power cable, the thick one, at both ends. If several motors turn the lift, the message names the one that does nothing. The others go on without it, only weaker. |
| lift's place may be off by up to 2.5, because its hub had no power for a moment | Nobody has counted how far it moved in that time. Do what the message says, mostly send it to 0 once, and the message is gone. Then check [the cables of that hub](mechanisms.md#when-a-hub-fails). |
| lift's encoder counts down when its motor pushes up | Lodestar has turned it around, so the lift works. Do what the message says, and the sentence is gone. |
| lift seems to be at 17.8, but this program begins with it at 0.0 | It is still up from the last run. Put it where it starts, then press INIT again. |
| lift moves a little and gives up | Something blocks it. When nothing does, its motor is too weak for what it carries. |
| Motor "lift" did not move it | Its power cable is off, or that name belongs to another motor. If the lift did move, the cable of its encoder is off. |
| It stopped at 12.3, although its motor pushed | The tuning ends there, so that nothing breaks. Something is in its way, or it is too heavy, or the cable of its encoder came off on the way. |
| The encoder "armEncoder" suddenly said something else | Its cable came off for a moment while the arm tuned itself. Push it in at both ends, then tune the arm again. |
| The measurements did not agree with each other | A loose belt, chain or set screw. |
| A lift is off after someone moved it by hand before INIT | Start it with `lift.homeAgainstStop(-0.3, 0)`. |
| It shakes | Run **Lodestar 5: Tune Mechanisms**. If it still shakes, lower **Stiffness** on the dashboard. |

## Cameras

| You see | Do this |
|---|---|
| Position: not known until the camera sees tags | Normal in driver control when no autonomous ran before it. Turn the robot toward a HIVE. [Why](cameras.md#in-driver-control) |
| Position: not known until it has driven around a little with tags in view | The same, but the camera is new, too. Drive a few feet in front of the HIVE, and turn a little. [Why](cameras.md#it-finds-its-camera-by-itself) |
| The robot doesn't know yet where "Webcam 1" sits | Normal with a new camera. Drive around in front of the HIVE and turn a little. [Then it finds out](cameras.md#it-finds-its-camera-by-itself). |
| Somebody has moved "Webcam 1" | Screw it on so that it can't turn. The robot finds it again while you drive around. |
| "Webcam 1" sends no pictures | Check its cable, and press INIT again. [More](cameras.md#if-it-says-that-something-is-wrong) |
| Tags in view is always 0 | Check focus and light, and tilt the camera up. |
| Tags in view, but none used | The robot doesn't know this camera yet, or its start position is far off. Did somebody move the camera after you had [calibrated](cameras.md#calibrate) it, or written down its numbers? Then calibrate it again. |
| The camera is set up as ..., but the tags say ... | Type what the tags say into `Robot.java`. |
| Any other message about a camera | [What it means](cameras.md#if-it-says-that-something-is-wrong) |

## The dashboard does not open

- The laptop must be on the robot's Wi-Fi, and the address starts with `http://`, not `https://`.
- Turn off mobile data on a phone.
- Has somebody switched the pages off for a competition? **Lodestar 6: Web Pages On or Off** on the Driver Station says so after INIT, and START
  switches them on again.
- Has the robot just been turned on? Wait until the Driver Station shows its programs.
- Press INIT once for a program that uses Lodestar. In a project without [`Tuning.java`](setup.md#add-lodestar-to-a-project-you-already-have), the
  pages only start then.

## A dry run does not work

[What it is](dashboard.md#dry-run)

| You see | Do this |
|---|---|
| No button **Dry run** | Something runs on the robot itself. Press STOP on the Driver Station. In a project without `Tuning.java`, press INIT once for a program that uses Lodestar, then STOP. |
| "INIT for the robot itself ends with this error: ..." | A name in `Robot.java` is not in the robot configuration. The message says which one. The dry run goes on without it. |
| "There is no ... called ... in the robot configuration, so this one is pretended" | The same, for a name in the rest of your code. |
| "The simulated robot is a typical one, not yours" | The message says what is missing. Most often it is Auto Tune. |
| "... drives no Lodestar robot, so there is nothing to see on the field" | The program has no `robot.init(...)`. Everything else in it still runs. |
| "The dry run has ended. Nobody looked at the dashboard any more" | The page was closed, or the laptop fell asleep or lost the Wi-Fi. |
| "The dashboard has asked for a dry run of this program some time ago ..." | The robot has got to it only now. It doesn't know whether you mean the dry run or the robot itself, so it stopped. Press INIT again. |

## The simulator does not start

| You see | Do this |
|---|---|
| It starts, but an OpMode is not in the list | The terminal says which files were left out, and why. A mistake in `Robot.java` takes every OpMode with it. Only OpModes that use your `Robot.java` are listed. |
| "A simulated robot has no ... called ..." | Your code uses something that the simulator can't pretend. [Leave it out there](own-opmodes.md#try-it-in-the-simulator). |
| "... has not called robot.init(...) yet" | Your OpMode doesn't get as far as that line. Something before it waits, or the line is missing. |
| "Check this:" with a file and a line | Your code has a mistake there. Until it is gone and the file is saved, the simulator goes on with the code from before. |
| "Is the simulator already running in another window?" | Stop the other one first. |

## The path maker

| You see | Do this |
|---|---|
| A path with a line number and a message | The page cannot work this path out without running your code, for example because a number comes from a sensor. The robot still drives it. Write it with plain numbers or constants if you want to draw it. |
| "There is no path in this code yet" | It looks for `Path.from(...)` and `Path.after(...)` in the file you chose at the top. |
| "This code has no path yet, so this page cannot tell where they belong" | You opened a file of Pedro Pathing's visualizer. Choose an autonomous at the top that has a path in it, or copy the new autonomous that the page has made. |
| "The robot is already where piece 2 ends" | Two points are in the same place, one after the other. Delete one of them. |
| A question about a file that was changed somewhere else | You also changed it in Android Studio or OnBot Java. Choose which of the two you want to keep. |
| With OnBot Java, a path is back to what it was before | OnBot Java still had the old file open, and saved it with its next build. [Load its page again](onbot-java.md#draw-your-paths-on-the-robot) after you have saved here. |

## See what the robot did

After a run, open <http://192.168.43.1:8888/runs>. It says in words what went wrong and what to do, and shows every moment of the run
on the field. [How to read it](runs.md).

Still stuck? [Open an issue](https://github.com/rejatkrishnan/lodestar/issues) with the message, your `Robot.java` and the run.
**Save as CSV** on that page gives you the file.
