# What is new in Lodestar

To update, change the version number in `build.dependencies.gradle` and press **Sync Now**. If you cloned this repository, pull
it instead. With [FTC Blocks](docs/blocks.md#update-to-a-newer-version) or [OnBot Java](docs/onbot-java.md#update-to-a-newer-version), upload
the new file.

## 0.41.0, January 2, 2027

**The robot finds its camera by itself.** Until now, somebody had to run "Lodestar 4: Calibrate Camera" before a robot used its camera. Now you name the
camera in `Robot.java` and drive around. After some seconds in front of the HIVE, the robot knows where its camera sits and how it points, says so on the
Driver Station, and remembers it for all of your programs. You don't have to tune again. What is new here has only run in simulation so far.
[How to use it](docs/cameras.md#it-finds-its-camera-by-itself), and [how it works](docs/how-it-works.md#where-am-i)

- **From then on it also knows where it stands.** So the [launch button](docs/teleport.md) works without an autonomous before it, and nobody has to put
  the robot into the corner and hold BACK.
- **It notices when somebody has moved the camera,** also when another robot bumps into it in the middle of a match. It says so, goes on from where it
  was before that, and finds the camera again while it drives.
- **How exact is that?** In 320 simulated minutes of driver control, it always found a webcam at the front, half of them within 11 seconds. At the end
  of the minute, 9 of 10 were right to within 0.8 inches and half a degree.
- **The page after a run** says where the robot has found its camera, and whether somebody has moved it. The log keeps every tag that a camera has seen,
  in the new column `tagsSeen`.
- **FTC Blocks:** there are two more blocks, `webcam` and `limelight` with only a name.
- **Have you written down the camera's numbers,** or run Calibrate Camera before? Then you have nothing to do. But two things are better for you, too:
  a single picture that shows a tag in a wrong place no longer moves the robot, because the next one has to show it there, too. And a robot that
  doesn't know where it is only believes tags that lie to each other as they do on the field.

## 0.40.1, January 1, 2027

A day of driver control with a real robot has shown these mistakes. **Update if your robot has a flywheel.** You don't have to tune again.

- **A flywheel that did not start:** while it is off, a quick turn of the robot can move it by a few ticks. Lodestar could take that for a wheel that
  gets faster and faster on its own, up to 18,000 RPM. Then it tried to slow it down instead of starting it, until somebody pressed INIT again. In
  simulation, we shook 480 wheels that were off. All of them start now, as quickly as others.
- **Buttons that did nothing:** those that drive by themselves only work once the robot knows
  [where it is](docs/teleport.md#it-has-to-know-where-it-is). The Driver Station now says so in its first line, already before START, and the page
  after a run says so, too. If somebody has carried the robot and it thinks that it is outside of the field, both of them say that instead of
  "something is in the way".
- **The page after a run** took a wheel for weak when the corner of the robot above it had pushed something along. Now it says where that was. It also
  no longer expects that a flywheel that is off gets to 0 RPM.
- **New, a reminder of your own before START:** `robot.remind(() -> robot.beam.sees() ? null : "There is no ball in the robot.")` shows a line below
  "READY" for as long as there is something to say.

## 0.40.0, December 31, 2026

**[Bring your paths along from Pedro Pathing.](docs/switching.md#bring-your-paths-along)** The path maker opens the `.pp` files of its visualizer: press
**Open .pp file**, or drop one on the page. Each line becomes a Lodestar path with the name that you gave it, and you get a complete autonomous, with the
waiting times and the turns on the spot. You don't have to tune again.

- **The same curves:** we compared 500 made-up files with what the visualizer's own code makes of them. Each line lies in the same place to within 0.2
  inches, and the robot arrives with the same heading.
- **All of its headings:** linear, constant, along the path, toward a point, and rules that change on the way.
- **Older files**, too.

## 0.39.0, December 31, 2026

More loops while the launcher runs, and help for launchers whose balls scatter. You don't have to tune again. What is new here has only run in
simulation so far.

**[Why don't all balls fly the same way?](docs/runs.md#if-your-balls-dont-all-fly-the-same-way)** The page after a run lists every ball that left the
launcher: how fast the wheel turned right before, how much the ball slowed it down, and whether the robot moved meanwhile. If balls left before the
wheel had its speed back, it says so in words. And if the wheel and the robot did the same each time, it says that, too: then the reason is not in your
program, but on the robot. We made this after an evening with a real launcher that scattered, and it finds the balls in the logs of that evening.

**More loops per second while a flywheel turns.** As long as it holds its speed, it talks to its hub less often. In simulation, a robot with its
flywheel on the Expansion Hub drives with 66 instead of 56 loops per second. The wheel holds its speed as well as before, to within 20 RPM, and after
a ball it is back just as soon.

**The launch button goes on to the other opening** by itself when the robot finds out only at the launch place that this one is down. Until now, a
robot without a sensor for its balls stopped there, and the driver had to press again.

**[The programs of a real robot](robots/biobuzz-robot/README.md)** are in the new folder `robots`, to look at and to take ideas from: a driver who picks
up 4 balls and presses one button, and an autonomous for every side. Do you have [more than one robot](docs/setup.md#more-than-one-robot)? Give each of
them such a folder, and one line says which of them is built.

## 0.38.0, December 31, 2026

Nobody has to measure where a camera sits any more, and servos may move an arm, a lift or a turret. You don't have to tune again.
What is new here has only run in simulation so far. But 0.37.0 has now driven on a real robot:
[23 drives, and it stopped 0.08 inches from its goal on average](PERFORMANCE.md#on-a-real-robot), by its own odometry.

**[The robot finds out where its camera sits](docs/cameras.md#calibrate):** write `webcam("Webcam 1")` without any numbers, put the robot in front of the
HIVE, and run **Lodestar 4: Calibrate Camera**. About 15 seconds later it knows how high the camera is, where it sits and how it points.

- **As exact as a ruler:** in simulation, it worked at the first try for 118 of 120 webcams that were tilted up by 40 degrees. Afterwards the robot knew its
  place as well as with a camera that somebody had measured.
- **It tells you how to begin:** the Driver Station says which way to move the robot until the camera sees enough.
- **Your numbers still count.** If there are some in `Robot.java`, nothing changes.

**[Servos instead of motors](docs/mechanisms.md#moved-by-servos):** write `PositionMotor.arm("arm").servo()`. Then the arm moves as smoothly as with a
motor, and the rest of your code stays the same.

- **Normal servos:** you move the arm with the stick to a few places that are easy to see, which takes about a minute. If you know where they go,
  `.servo(-60, 240)` needs no tuning at all.
- **Continuous servos** need an encoder. They tune themselves in about half a minute, like a motor. In simulation, that worked for 540 of 540 arms,
  lifts and turrets.
- **Several servos on one arm** may face each other. The tuning finds out where each of them has to go, so that they don't push against each other.
- **A turret on servos** points at the opening by itself, too, in driver control and in the smart autonomous.
- **With FTC Blocks,** the new blocks `servos` and `encoder` in Robot Setup do the same.

**[An encoder of its own](docs/mechanisms.md#an-encoder-of-its-own):** `.encoder("armEncoder")` is for an encoder that sits on the axle of the arm and
not in its motor. It may be plugged into a motor port that is free, or into an analog port. One at an analog port knows where the arm is as soon as
the robot is switched on.

**Two servos with different numbers** for the same place: `new Positions("clawLeft", "clawRight").at("open", 0.2, 0.8)`.

**The simulator's servos** take their time now, as real ones do. Until now, they were at their new place at once.

**[Picking up balls](docs/teleport.md#picking-up-balls) works with more intakes.** Until now, our simulated intake got hold of a ball 1.7 inches in
front of the robot. Many real ones only do that once the ball touches a roller behind the front edge. With such an intake, 0.37.0 launched only 41
balls in a simulated match of two minutes, because the robot often turned away before a ball was in. Now it launches 47.

- **The numbers for matches in the guide are new,** and all of them are with such an intake now. That is why they are lower than before.
- **Does your roller sit even further back?** One more line in `Robot.java` says where it touches a ball: `intakeReaches(-1)`.
- **Balls that touch the frame of the HIVE:** the robot now gets them, too, and stops half an inch in front of the frame.

**[The page after a run](docs/runs.md) and its table** now also show what each servo was told, and which buttons somebody pressed. So you see whether a
servo did nothing because nobody told it to, or although it was told.

**Tuning a lift, an arm or a turret** ends about a second after it has stopped on its way, and says what to check. Until now, if the cable of its encoder
came off while it tuned itself, it was pushed against its end for up to 38 seconds in our simulations.

**Corrected:** a motor that something holds is meant to push with less power after 1.5 seconds, so that it doesn't burn out. But most things give way
a little. Then a lift, an arm or a turret went on pushing with all of its power. Now it uses about 40% of it in our simulations, until the way is free.

**Two messages were wrong** on the page after a run. A hub that missed a single answer "did not answer for 0.0 seconds". And with a weak battery, the
robot called the floor slippery.

## 0.37.0, December 31, 2026

Quicker rounds from launch to launch, and help with aiming for a launcher on a turret. You don't have to tune again.
In simulated matches of driver control, 64 of each kind, a robot that picks up its own balls launched 50 balls instead of 47 when it was alone on
the field, and 30 instead of 28 among three other robots, which may partly be chance.

**[It launches from where it is soonest](docs/teleport.md#where-it-launches-from):** until now, the robot always drove to the place right in front of
the opening. Now it may launch from up to 30 degrees further around it, just as far away and with its front to the opening.

- **If another robot gets in its way,** it works out again where it is soonest, and changes over to another place if that saves time.
- **While it picks up balls,** it already plans its way so that it ends close to one of these places, and turned toward it.
- **Do your shots only go in from the front?** Then write `new Biobuzz().launchesAround(0)` into `Robot.java`.
- **Have you shown it a place of your own,** or written `launchesFrom(...)`? Then nothing changes, unless you add `.launchesAround(30)`.

**[A launcher on a turret](docs/teleport.md#a-launcher-on-a-turret):** if there is a `PositionMotor.turret(...)` in `Robot.java`, driver control and
the smart autonomous point it at the opening by themselves.

- **Pointing it yourself takes one line:** `robot.turret.follow(() -> robot.drive.directionTo(point))` keeps it on a place on the field while the
  robot drives. When the turret gets to its end, it goes on from the other side as soon as it can.
- **Does your robot launch in its own way?** Then `getReady` of your `BiobuzzRobot` can get the direction to the opening, too.

**[Several places to go to](docs/paths.md#let-the-robot-find-its-own-way):** `robot.drive.findWayTo(a).orTo(b)` goes to the one of them that it
reaches soonest, in your own programs, too.

**The smart autonomous** already sets the launcher to the speed for the launch place while it drives there. Until now, a launcher with several
`.shot(...)` first got the speed for where the robot was.

**Corrected:** two mistakes with somebody in the way who can't be pushed away.

- **In aggressive mode, since 0.29.0:** the robot lets go after 2 seconds, and is supposed to drive around the other one then. It nearly always went
  back instead, and gave up. Now it drives around.
- **In safe mode without a camera, since 0.31.0:** it could stand right in front of its goal for as long as the other one stayed there. Now it gives
  up after a second or two. The teleport then launches from another place beside that one. With a camera that was rare (1 of 400 simulated trips).

## 0.36.0, December 31, 2026

One button for the end of a match, a quicker safe mode, and a warning about old batteries. You don't have to tune again.
In simulated matches, 64 of each kind, a robot that picks up its own balls made 93 points in driver control instead of 86 when it was alone on the
field, and 58 instead of 51 among three other robots.

**[One button for the end](docs/teleport.md#the-end-of-a-match):** `teleport.finish()` launches the balls that are still in the robot, and then parks.

- **The gamepad buzzes four times when it is time for that.** The robot works out how long its ways and the launch will take, and it notices during
  the match if they take longer than planned.
- **Whoever holds the right trigger doesn't need it.** `teleport.cycles()` ends with that by itself.
- **It does what brings more points** if the time is too short for both. At 0:00 it stops, because no robot may move after the match (rule G404).
- In simulated matches alone on the field, it left 0.2 balls inside instead of 2.6, and still parked every time.

**[Safe mode](docs/teleport.md#safe-or-aggressive) takes less time:** in simulation 4.1 seconds for a drive among three parked robots instead of 4.5.

- **The robot looks while it drives.** It turns so that its camera sees where it will be next, and stops for that less often.
- **It drives slowly over floor that it saw a few seconds ago,** instead of stopping to look again.
- **While it waits for somebody,** it looks whether those who block the other ways are still there.

**Somebody stays at your launch place?** Then the robot launches from beside that one, also in aggressive mode and without a camera. Until now, it
waited there for the rest of the match, or gave up. If your partner stands in the LOADING ZONE already, it parks beside that one in the same way.

**[Picking up balls](docs/teleport.md#picking-up-balls):** the robot also gets balls in a corner, right beside a FLOWER, another robot, or a ball that
it must not take, with one side of its intake. And it no longer stands still for seconds when another robot hides the floor in front of it.

- **It drives straight over balls in a row,** instead of weaving from one to the next: over four of them in 1.9 seconds instead of 2.4.
- **It counts balls in a row better.** When one shows up from behind the others, the robot knows that this is another one, and it stops in front of a
  fifth one. In 120 simulated rows of 5 or 6 balls, too many got in 26 times instead of 60 times.
- **It finds far balls more exactly.** At 50 inches, one pixel of its picture is about 2 inches of the floor. Now the robot finds the middle of a ball
  between the pixels: in painted pictures 0.4 inches off instead of 0.9.
- **On a hub that needs long to think,** its next way begins where the robot really is by then.

**[How long do your rounds take?](docs/teleport.md#get-quicker)** After driver control, the page of the run shows for each round how many seconds went
into picking up balls, driving and launching. The Driver Station says it in one line at the next INIT.

**[Old batteries](docs/runs.md#what-it-finds):** the page after a run says how many ohms your battery and its wires have inside, and when it is worn
out.

**You have a `DriverControl.java` already?** Then write `teleport.finish()` instead of `teleport.park()` for the left trigger.

## 0.35.0, December 30, 2026

A new program finds loose cables and broken parts before a match. You don't have to tune again.

**[Lodestar 7: Check Robot](docs/check.md)** is on the Driver Station of every robot, and takes about a minute:

- **Put the robot on blocks and press START.** It turns every motor for a moment, moves every servo, and looks at every sensor and every camera.
  You watch, and turn the odometry wheels with a finger. At the end, one page says what to fix.
- **It names the cable:** of a motor without power, of an encoder that doesn't count, of two motors that have each other's, of an odometry wheel, a
  sensor or a camera that doesn't answer.
- **It notices what has changed since you tuned:** a drive wheel that rubs or is loose on its shaft, a launcher that needs more power or more time,
  a lift that is stuck.
- **Move each cable a little,** and the gamepad buzzes when one loses its contact.
- **There is nothing to set up,** with Java, FTC Blocks and OnBot Java. A mechanism that you have written yourself
  [gets its part](docs/check.md#your-own-mechanisms) with one method.
- We have broken all of this on simulated robots on purpose, but the check has not run on a real one yet.

**Fixed:** a launcher with two motors that rubs hard could be taken for one whose second motor has no power, also in a match.

## 0.34.0, December 30, 2026

Sensors come into `Robot.java`, with one line each. With one of them, a robot that has room for more than 4 balls keeps to the limit of rule G407. You
don't have to tune again.

**[Sensors](docs/mechanisms.md#sensors):** switches, break beams and distance sensors.

- **`add(new Sensor("beam"))`,** and `robot.beam.sees()` says whether something is there. Stop the intake with it, tell the driver, or find the bottom
  of a lift: `robot.lift.homeAt(robot.bottom, -0.3, 0)`.
- **[They count your balls](docs/teleport.md#count-them-with-a-sensor)** if you say where they sit: `.countsBalls()` for one that each ball passes, or
  `.atBall(4)`. Then the robot stops collecting after the fourth ball, with or without a webcam, and the smart autonomous launches as many as it has.
- **If a sensor fails,** the robot notices that after a few balls, goes by its webcam again, and the Driver Station says which one it is.
- **Each has a tile on the dashboard,** and a line in the charts of [the run page](docs/runs.md). In the simulator, the button **Cover** holds a hand
  in front of it. In a dry run on the robot, the real ones count.
- We have tried them on FIRST's own hub software, but not on a real robot yet.

**Four balls, not five.** In our simulated matches, a robot with room for 9 balls took more than 4 in every 4th round:

- With a break beam right behind the intake, it does that in every 16th. Is the intake a `Roller`, too? Then it turns around for a moment once the
  robot has four, while that already drives to its launch place. So a fifth ball is out again at once, and only 2 of 867 rounds were left. That robot
  also launches more: 50 balls per match instead of 42.
- It stops at once when it is full, and takes a fourth ball that has no other one right behind it.
- Balls that get in between two others count when it plans its way. So it no longer drives a loop for one that it has already.
- **Driver control knows how many balls the autonomous has left in the robot.**

A robot without a sensor that has room for only 4 launches about as many as before.

## 0.33.1, December 30, 2026

Update to this one if your robot picks up balls by itself. That is new in 0.33.0, and it made two serious mistakes. You don't have to tune again.

- **The robot remembers how many balls it has.** In 0.33.0 it forgot them when you let go of the button, and on its way to the HIVE. So it could take
  more than the 4 that the rules allow.
- **Does the same roller pick up the balls and push them into the launcher?** Then the launcher now stops while the robot collects, in driver control
  and in the smart autonomous. Since 0.29.0 it kept turning, so each new ball would have flown away at once.
- **For your own program** there is a new command, [`robot.launcher.brake()`](docs/mechanisms.md#one-roller-for-both). It stops a heavy wheel about as
  quickly as it has started, while `off()` lets it turn for seconds. Do you launch and collect with one roller? Then put it in between.
- **With 4 balls inside, the button doesn't get a fifth one.** The gamepad buzzes once. If the robot has miscounted, press again within 3 seconds.
- **It knows how many are left** when you stop a launch in the middle, or push balls out with the intake turning backward.
- **It counts better:** it also has a ball that its intake just touches when you let go. It doesn't take a ball for two any more because it has first
  seen it from far away. And a ball that is stuck between the robot and a wall can't roll away.
- **A `collect()` of your own may have several steps,** such as `intake.out().timeout(0.1).then(intake.in())`. So far, its last step went on after the
  fourth ball.
- [What it still doesn't know](docs/teleport.md#what-it-doesnt-know). Build your robot so that no more than 4 balls fit in.

## 0.33.0, December 30, 2026

Hold a button, and the robot picks up balls by itself. It sees them with the same webcam that looks out for other robots. You don't have to tune
again.

**[Picking up balls](docs/teleport.md#picking-up-balls),** in driver control for BIOBUZZ:

- **Hold the right bumper,** and the robot drives over the balls that its webcam sees, intake first, until 4 are in. It goes around the HIVE, the
  FLOWERs and other robots, and leaves the other alliance's NECTAR alone. If it sees no ball, it goes where it hasn't looked for a while. Push a
  stick, and you drive.
- **Hold the right trigger,** and it collects and launches, again and again. In simulated matches of two minutes it launched 46 balls when it was
  alone on the field, and 26 among three other robots. Nobody has tried it on a real robot yet.
- **Two lines in `Robot.java`** are all it needs: the webcam, and `intakeWidth(inches)`. Do you have a `DriverControl.java` of your own? Then add
  [two more lines](docs/teleport.md#in-your-own-driver-control) there.
- **It knows where a ball that rolls will stop,** also off a wall. It takes those first that lie still, and then waits for the others.
- **It counts the balls that it drives over,** and the Driver Station shows how many are in. If you have a sensor for that, override `held()`. If
  your robot can take the large balls, too, override `takesNectar()`.
- **In a program of your own:** [`robot.drive.overBalls(...)`](docs/paths.md#drive-over-balls), `robot.seenBalls()` and `robot.ballsInside()`.
- **See what it sees:** the [Camera Stream](docs/cameras.md#see-what-it-sees) on the Driver Station draws a green circle around each ball that it
  knows, and the dashboard shows where they are. The simulator has a new button, **Balls**, which puts 28 on the field. So you can try it on your
  laptop.
- [How it finds them](docs/how-it-works.md#how-does-it-find-balls), and which one it takes first.

**[Safe mode](docs/teleport.md#safe-or-aggressive) takes 0.1 to 0.3 seconds less per drive** among other robots, and runs into them as rarely as
before:

- It goes a long way around somebody only if they have stood there for a while. Most robots drive on soon.
- It passes floor that it can't see at 40 inches per second instead of 25, as long as it isn't right in front of it.
- **It knows when two robots stand side by side.** Close up, they look like one wide thing, and it took them for one. In 240 simulated drives with two
  of them across the straight way, it touched one of them in 37, and now in 12, mostly with a corner at walking pace.
- It doesn't give up a long drive any more only because it had to go slowly.

**When the robot finds its own way,** with `findWayTo(...)`, teleport or the smart autonomous:

- **A new way begins where the robot will be.** To work out a way takes a Control Hub some hundredths of a second, and the robot drives on meanwhile.
  So far, its new way began where it had been before that, and it had to swerve.
- **It keeps its distance from the HIVE also when it begins right next to something else,** such as another robot. Since 0.28.0, it could then come
  just as close to the HIVE's frame later on its way, and even cut a corner of it by up to 2.5 inches.
- **The FLOWERs have corners.** On the map they were round, and their corners stuck out by up to 0.8 inches.
- **It stays 3 inches away from corners** where it can, instead of 2. Where less than an inch is left, it goes slowly. In 192 simulated matches among
  three other robots, it touched the HIVE or a FLOWER 13 times instead of 28, and not as hard.
- **It takes more room to turn** when it isn't sure where exactly it is.
- **If you name something with `avoid(...)` right in front of a robot that drives,** it now brakes while it looks for another way.

**Cameras:**

- **A Limelight tells the time by another clock,** and since 0.3.0 Lodestar took all of its pictures for brand-new. That put the robot 1.4 inches off on
  average while it drove, and now 0.5, in simulation. Webcams never had this mistake.
- **If a camera sends no pictures,** the Driver Station says which one, also before START. Its cable may be loose. The robot goes on without it.
- **If something goes wrong with one picture of a webcam,** the robot goes on without that one. So far, FIRST's app would have stopped the whole
  program, even in a match.

**`brakesForObstacles()` only brakes for what you would hit.** Since 0.29.0 it also slowed down a driver who only wanted to pass the HIVE's frame,
for a moment from 58 to 28 inches per second at 4 inches beside it.

**Before you run Auto Tune,** the robot no longer says that a drive motor does nothing although it is fine, and no longer drives with three
wheels then. Since 0.16.0 that happened up to once a minute, most of all with slow motors or three odometry wheels.

**In the simulator,** two robots that hold each other up stand still. Before, the wheels of yours rolled on, and it lost its place.

**For next season:** list the balls of the game in `balls()`. [What a new season needs](docs/biobuzz.md#update-it-for-next-season)

## 0.32.0, December 28, 2026

A webcam that looks for other robots now finds gray ones, too, and is easy to set up and to check. And in the simulator, the field is as solid as the
real one. You don't have to tune again.

**Seeing other robots,** for [safe mode](docs/teleport.md#safe-or-aggressive) and the [smart autonomous](docs/smart-auto.md#seeing-other-robots). For
the first time we tried this with photos and videos of real fields and robots, and that changed a lot:

- **Gray and silver robots.** Aluminum has the color of the tiles, so parts of a robot looked like floor, and sometimes all of it. Now the robot also
  goes by how smooth the floor is. Where a robot stands in 15 of those pictures, it finds the end of the floor in 94 of 100 places instead of 57.
- **Balls and the HIVE are no robots.** On an empty field, a leg of the HIVE's frame looked like a robot in every 10th picture, and a few balls in front
  of a wall in up to every 7th. Now the robot knows which way the legs lean, and balls by their color. That leaves a few pictures in 1,000.
- **The camera's tilt only has to be right to about 5 degrees.** While it drives, the robot finds out the rest by the walls, also by clear ones. If you
  are far off, it says what to write into `Robot.java`.
- **See what it sees.** Between INIT and START, the Camera Stream on the Driver Station shows where the floor ends, what the robot takes for another
  one, and where the walls should begin. [How to check your camera with it](docs/cameras.md#see-what-it-sees)
- **It gets along with** shadows, yellow light, dark halls, a carpet, light that changes during a match, and a bit of your own robot in the picture.
- A robot that is only partly in the picture is placed right more often.
- **How safe is safe mode?** With the whole field in the simulated picture, it drove into a parked robot in 8 of 1,200 drives, and into one that drives
  around in every 12th. The numbers of 0.31.0, 4 and every 13th, were measured without the HIVE in the picture.

**A solid field in the simulator,** and in a [dry run](docs/dashboard.md#dry-run) on the robot's own page:

- The HIVE's frame and the FLOWERs stop the simulated robot, just as the walls do. Before, it drove through them, and a path that would hit the frame
  looked fine.
- At the end, the page and `gradlew simulator:autos` say what the robot drove into, how fast, when and where.
- The simulated camera sees the frame, the FLOWERs and other robots just as a real one does.

**For next season:** list what stands on the field in `solids()`, next to `obstacles()`.
[What a new season needs](docs/biobuzz.md#update-it-for-next-season)

## 0.31.0, December 28, 2026

Safe mode runs into others far less often, and a robot with a webcam gets through its loop quicker. You don't have to tune again.

**[Safe mode](docs/teleport.md#safe-or-aggressive),** the X button of the teleport and `.safe()` in your own code. All numbers are from simulated drives
among three other robots:

- **It drove into a parked robot in 0.3% of the drives with one webcam,** and in 0.7% with two. With 0.30.1 it was 24% and 15%. If the others drive
  around, too, it is 8% and 10% instead of 23% and 18%.
- **It looks before it sets off.** The robot turns until its camera has seen the floor on its way, and goes slowly where it can't look. That costs a
  few tenths of a second per drive.
- **It waits beside a place that somebody has taken,** and goes there once they are gone. For an autonomous, add a `.timeout(seconds)`.
- **It doesn't push back.** If somebody pushes the robot away, it looks for a new way from there.
- **It takes a narrow gap** if the way around is much longer.

**Seeing other robots,** also for the [smart autonomous](docs/smart-auto.md#seeing-other-robots):

- **The robot knows better where the others are.** It tells from a corner in the picture which way a robot is turned, and tells parked ones from those
  that drive. It remembers a parked one for 15 seconds.
- **A wall is no robot any more.** If the webcam points one degree beside what `Robot.java` says, 0.29.0 to 0.30.1 took a far wall for a robot in
  every seventh picture. Now it is one in 170.
- **The smart autonomous touches a parked partner in its way half as often,** 0.6 times a match instead of 1.1, and gets 1.5 points more.
- New in the guide: [how to set up a camera that looks for robots](docs/cameras.md#a-camera-that-sees-the-floor).

**Quicker loops with a webcam.** Control Hubs run Android 7.1, and that never compiles a method in which an array begins as `null` in a certain way.
Seven of Lodestar's were written like that, and ran 30 to 100 times slower than the others. On a computer with the same Android, looking for robots in a
picture now takes a 28th of the time, a loop with AprilTags a third on average, and the longest pause in which Auto Tune thinks a sixth.

**On the [dashboard](docs/dashboard.md):**

- It shows the other robots where a camera has seen them last. So you see whether yours works.
- The simulator has a new button, **Other robots**. It puts three of them on the field, and you can try safe mode on your laptop.

## 0.30.1, December 27, 2026

Four fixes. You don't have to tune again.

- **A robot that pushes into a corner keeps its heading.** While its own motors press a robot into a corner, it may slowly turn there without rolling
  its two odometry wheels. Lodestar took that for a mistake of the gyro, and "corrected" it from then on. In 2 of 400 simulated matches with a rough
  driver, the heading was up to 20 degrees off after that. Now nothing counts as a mistake of the gyro while the motors push.
- **No more false alarm.** The [smart autonomous](docs/smart-auto.md) of a robot without a launcher drove as it should, but the page about the run
  reported a drive that was held up.
- **Two laptops can take turns with Push.** With Windows on one of them, or with another version of Android Studio, the whole app went on the robot each
  time, although nothing had changed. If you have [added Push to your own project](docs/push.md#add-it-to-your-own-project), write `1.1` instead of
  `1.0` in its `TeamCode/build.gradle`.
- **The log is complete.** If very much happened at once, the page about the run could show a command that had long ended as if it still ran.
- Lodestar's own tests now also pass on Windows and on slow Macs.

## 0.30.0, December 27, 2026

The [smart autonomous](docs/smart-auto.md) works with more robots:

- **Your own way to launch.** If `Robot.java` says by itself how the robot launches, the launcher now goes on turning until the last ball is gone, as the
  guide has always said. In 0.29.0, the robot ended `getReady` right before it launched. A launcher that switches itself off then launched nothing.
  [How to say it](docs/smart-auto.md#if-your-robot-works-differently)
- **Slow launchers get their time.** `launch(4)` may take 10 seconds now. Before, the robot cut it off after 4 seconds the first time, and believed
  that all balls were gone. If the last balls jam near the end, it stops launching in time to park.
- **It launches all balls,** also those that can't tip the HIVE any more, because driver control goes on with them. Before, a robot without a camera
  that only collects in the corner parked after its first 4 balls, and left the other 4 on the floor.
- **Along the wall.** With `gardenAlongTheWall = true` in `SmartAuto.java`, the robot takes the 4 balls in the corner one after the other. That is for
  robots in which they jam when all 4 come in side by side.

Also new:

- **`finallyDo`:** code that runs when a command ends, also when a driver takes over in the middle of it. So a gate can't stay open.
  [How to use it](docs/mechanisms.md#however-it-ends)
- One of Lodestar's own tests failed on a Mac. That was a mistake in the test.
- You don't have to tune again.

## 0.29.0, December 27, 2026

For BIOBUZZ:

- **One button to launch.** The driver picks up balls and presses X. From wherever the robot is, it drives to its launch place, on the side where
  the HIVE is open now, and launches. If the HIVE tips on the way, it turns to the other side. A drives back for the next balls. When it is time to
  park, the gamepad buzzes four times, and the left trigger does that, too. All of it is in the ready-made `DriverControl.java`.
  [How to use it](docs/teleport.md)
- **Safe and aggressive.** With X, the robot stops for other robots that its camera sees, or goes around them. With B, it pushes them aside at full
  speed, and lets go after 2 seconds, so that it never pins anybody (rule G421). Both also work for any other place on the field:
  `findWayTo(...).safe()` and `findWayTo(...).aggressive()`
- **An autonomous that plans for itself.** There is nothing to write. The four programs that begin with **SMART** take the intake, the launcher and the
  cameras from `Robot.java`, and decide what to collect, where to launch and how to get there. A camera that looks up at the HIVE tells them which
  opening is really up. A second one, which looks at the floor, sees other robots. [How to use it, and what it scores in simulation](docs/smart-auto.md)
- **The frame of the HIVE is on the map exactly.** In driver control the robot now drives through underneath the HIVE when that is quicker, between the
  two sides of the frame. In an autonomous it goes around, because of rule G402.
- **When you drive by hand, it doesn't ram the HIVE any more.** It slows down right before the frame and the FLOWERs, and only in that direction.
  In your own driver control, `brakesForObstacles()` [does that](docs/paths.md#driver-control).

Less to set up:

- **Push: your edit is on the robot within seconds.** The new button in Android Studio only sends your own code, and the robot's app doesn't have to
  start again. On an emulated Control Hub, which is slower than a real one, an edit took 10 to 13 seconds instead of 90.
  [How to use it](docs/push.md)
- **Motor names in any order.** With odometry wheels, Auto Tune finds out which motor sits at which wheel. If the names in `Robot.java` are in another
  order, it only asks you twice which way it has just driven. Before, it stopped, and you had to try. [How that works](docs/tuning.md#if-the-motor-names-are-in-another-order)
- **Names don't have to match letter by letter.** `"leftFront"` also finds a motor that is called `Left_Front` in the robot configuration. If the
  robot has only one Pinpoint, OTOS, webcam or Limelight, any name finds it.
- **No launcher speeds to write down.** Without a `.shot(...)`, a launcher begins with a guess. Press up or down on the second gamepad's D-pad until the
  balls go in, and the robot remembers it, for the autonomous as well. [How that works](docs/teleport.md#how-fast-the-launcher-turns)
- **Whatever you have changed last counts.** If you change a number in your code, the robot forgets the one that you had saved for it on the dashboard.
  Before, the saved one won forever, and the change in the code did nothing.

Better in a match:

- **Other robots no longer make it doubt its cables.** When one pushed yours in the first seconds of driver control, and no autonomous had run
  before, yours could stop for a second to [try its motors](docs/how-it-works.md#when-cables-are-mixed-up). In simulated matches full of contact, that
  happened in 10 of 100, now in 3 of 100, and never twice. While it only holds its place, it doesn't do that at all any more.
- **The page after a run knows a match.** Two robots that push each other looked like a robot that shakes, and the page told you to lower its
  responsiveness. Now it knows the difference, and it says when a drive took longer because safe mode waited for somebody.

Also new:

- **Compared with Road Runner, too.** The [comparison](docs/comparison.md) now has Road Runner 1.0.1 next to Pedro Pathing. [Performance](PERFORMANCE.md)
  has the most important numbers on one page, with what a real robot has done so far.
- **For your own programs:** `robot.drive.secondsTo(place)` says how long a drive would take. `robot.buzz(2)` and `robot.longBuzz()` tell the driver
  something. `robot.launcher.correct(50)` and `robot.saveNumbers(robot.launcher)` make a launcher faster for good. `Hives.of(robot)` knows how the
  HIVEs are tipped, and `robot.traffic()` where other robots are.
- **The simulator on your laptop goes on** when an autonomous has used up its 30 seconds. Since 0.24.0, it ended with an error then.
- **Tested in simulation:** 7,500 matches of the smart autonomous, 800 minutes of driver control with buttons pressed at random, 8,910 drives of
  the comparison, and all tests. Push ran with FIRST's own Robot Controller app on an emulated Control Hub. Nothing of this has been on a real robot yet.
- You don't have to tune again.

## 0.28.0, December 27, 2026

- **The robot finds its own way.** With `robot.drive.findWayTo(44, -12.75, 180)` on a button, it drives to its launching place from wherever it is:
  around the HIVE, past the FLOWERs, and away from a wall. Nobody has to draw a path for that. It leaves 2 inches of room, and takes the quickest
  way that it can find. [How to use it](docs/paths.md#let-the-robot-find-its-own-way), and
  [how it works](docs/how-it-works.md#how-does-it-find-its-own-way)
- **It gets around other robots.** When it runs into something that is not on its map, it looks for a way around that. And if your code knows where
  another robot is, for example from a camera, `robot.drive.avoid(...)` says so at any time. The robot then drives around it, or waits in front of it.
- **In an autonomous it stays on your side of the field,** as BIOBUZZ's rule G402 wants it.
- **In the ready-made driver control, X now goes around the HIVE.** If you have written your own, change `goTo` to `findWayTo` there. `goTo` still
  goes straight, whatever is in between.
- **With FTC Blocks, too:** there is a new block, `findWayTo`, and the program `Drive RED` uses it.
- **You see why it took another way.** The [Runs page](docs/runs.md) says where something stood in its way, and the
  [dashboard](docs/dashboard.md) draws everything that it stays away from.
- **Every path is planned in about half the time.** Before a robot follows a path, Lodestar works out how fast it can be at each point. That is a lot
  of work for a Control Hub: in the logs of the first real robot, the first loop of a path took 12 to 34 milliseconds longer than the others. For a way
  around the HIVE, a computer with the Android version of a Control Hub now needs 1.1 milliseconds instead of 1.9. The robot is just as fast as before.
- **Driver control starts in the right place again with odometry wheels on a hub.** When an autonomous is cut off in the middle of a drive, the
  robot rolls on for a few inches. Since 0.19.0, Lodestar only noticed that with a Pinpoint or an OTOS. With odometry wheels, or with the encoders
  of the drive motors, driver control began 6 inches off then, sometimes 10. Now it is about 0.2 inches.
- **You may press INIT while the robot still rolls.** The next program waits for the moment until it stands. Before, a Pinpoint calibrated while it
  still turned, and driver control began up to 4 inches and 11 degrees off.
- **The path maker shows the right time for paths with bends.** It said up to a quarter of a second too little.
- **Paths from your own points:** if a program of yours works out where to drive, `Path.along(x, y, headings)` makes a path of that.
- **Tested in simulation:** 12,000 random pairs of places, with a way for each of them, and 3,200 whole drives. All of these robots arrived, and one
  of them touched something, by 0.3 inches. Not on a real robot yet.
- Everything else drives as before. You don't have to tune again.

## 0.27.0, December 27, 2026

- **Calmer motors with odometry wheels on a hub.** Now and then the robot's app is busy for a few milliseconds while it reads them. The speed was
  wrong for one loop then, and all four motors jumped, at worst from full power ahead to full power back. Lodestar now notices when a reading
  took long, and [believes it less](docs/how-it-works.md#where-will-i-be). That goes for two and three odometry wheels and for the encoders of the
  drive motors. In simulation, the motors go back and forth a third less often.
- **Uneven readings cost less time.** When many of them came 2 milliseconds early or late, the robot took a good floor for a slippery one and drove
  4% slower. Now it loses less than 2%.
- **Calmer motors with a Pinpoint, too.** A hub can't brake a motor just a little. So at full speed, a correction that hardly mattered could cost a
  hard brake for one loop. Such a correction now waits until it is worth that. The robot drives as exactly as before: in the
  [comparison with Pedro Pathing](docs/comparison.md) nearly all numbers are the same.
- **Launchers that nobody has tuned keep their speed.** A launcher finds out by itself how fast its motor can turn it. But after 10 to 30 seconds at
  one speed, a light wheel could suddenly believe in a wrong answer, and be hundreds of RPM off for a moment. That happened to 95 of 400 simulated
  launchers with light wheels, and now to none. Launchers that you have tuned never had this problem.
- **A launcher that still turns when a program starts** goes on from the speed that it has, such as from the autonomous to driver control. It gets
  to its new speed a fifth sooner. Before, `ready()` could also be true for a moment while it was still 150 RPM off.
- **The robot practices as soon as it is switched on,** and not only between INIT and START. So its
  [first loops are quick](docs/how-it-works.md#why-is-it-quick-from-the-first-loop), also when START comes right after INIT. It matters most with FTC
  Blocks and OnBot Java. In the first program after the robot had been switched on, the app still loaded parts of the library while the robot was
  driving already. On an emulated Control Hub, which is slower than a real one, the robot went far past its goal then. Now an autonomous waits
  until that is over.
- **One long loop doesn't look like mixed-up cables any more.** When the app hung for 0.1 to 0.6 seconds just as the robot set off, in every fourth
  simulated drive it stopped for three seconds and tested its motors, although nothing was wrong with them. And if the app hung for a whole second,
  the robot gave up its path. Now it does neither.
- **Tested in simulation:** 5,940 drives of the comparison, 6,000 random programs with healthy robots and robots with broken parts, 52 logs of a real
  robot, and all tests. Not on a real robot yet.
- You don't have to tune again.

## 0.26.0, December 26, 2026

- **Dry run: the program drives a simulated robot, and the real one stands still.** Open the [dashboard](docs/dashboard.md#dry-run) on the robot's Wi-Fi,
  choose a program, and click **Dry run**. You see on the field what an autonomous does after your last change, with its lifts and launchers, before
  anything can hit a wall. The gamepads drive the simulated robot, too. It works with every program on the robot: for Lodestar, in your own way, with
  OnBot Java or with FTC Blocks. Two locks keep the real motors still, and INIT on the Driver Station always means the real robot.
- **The simulated robot is yours.** It is made from your tuning, so it is as heavy and as quick as your robot, and so are its lifts, arms and
  launchers. The [simulator](docs/dashboard.md#the-simulator) on a computer does the same once your tuning is in `Robot.java`.
- **The web pages open with the robot.** The dashboard, the path maker and the Runs page are there as soon as the robot has started. Nobody has to
  press INIT first any more.
- **At a competition, switch the pages off.** FIRST's rule R704 doesn't allow dashboards on a robot's Wi-Fi there. The new program
  **Lodestar 6: Web Pages On or Off** on the Driver Station does that without any change in the code, until you run it again.
  [How](docs/dashboard.md#open-the-dashboard)
- **Numbers that you have saved on the dashboard always count.** With `noDashboard()` in `Robot.java`, the robot used the numbers in the code instead,
  so it could drive differently in a match than in practice. It still says at INIT how many numbers differ from the code.
- **Save on robot works after STOP.** The page said "Saved", but nothing was saved any more. It also says so now if something went wrong. And it only
  saves the numbers of the program that has just run: until now, saving in driver control forgot those that belong to your autonomous.
- **What is saved stays saved.** You can turn the robot off right after Auto Tune, or right after a match. Before, the last file could get lost if
  that happened within a few seconds.
- **A wrong name in your own code is easier to find.** In a dry run, the page lists every motor, servo and sensor that a program asks for and the robot
  configuration doesn't have.
- **Tested in simulation:** dry runs and the switch ran in FIRST's own Robot Controller app in an emulator with the Android version of a Control Hub,
  with programs from Android Studio and from FTC Blocks, and with a make-believe robot. Not on a real robot yet.
- Everything else drives as before. You don't have to tune again.

## 0.25.0, December 26, 2026

- **Lodestar works with FTC Blocks.** Teams that snap their programs together in the browser upload one file, and the editor has 62 new blocks:
  what the robot is made of, driving, paths, driver control, launchers, lifts, arms, turrets and cameras. It is the same library, so the robot
  tunes itself and drives as exactly as with Java. [One download and a guide with pictures](docs/blocks.md)
- **Paths without numbers.** Blocks teams draw a path in the [path maker](docs/blocks.md#5-draw-your-paths) on the robot and press Save. The block
  `driveDrawn` drives it, and there is nothing to build.
- **Four programs to begin with:** what the robot has, a base autonomous for each side of the BIOBUZZ field, and driver control.
- **Mistakes come up at INIT, not in the match.** If a block asks for a path, a launcher or a lift that is not there, the Driver Station names it
  and says what there is instead.
- **One download for FTC Blocks and OnBot Java:** [lodestar.zip](https://github.com/rejatkrishnan/lodestar/raw/main/download/lodestar.zip). The one that
  was only for OnBot Java is gone. The files are the same.
- **Aiming begins at once.** After `goTo`, a robot holds its place until the driver moves a stick. If it was told to aim meanwhile, with `aimAt`, it
  did nothing until then. Now it turns.
- **The robot stays where it is when you correct its heading.** While it held its place after `goTo`, the **BACK** button of the driver control
  program, which says "my front points straight away from the driver", made it turn by as much as its heading had been off. The same goes for
  your own `setHeading(...)` and `setPose(...)`.
- **Two wrong warnings are gone.** After a program with `robot.waitForStart()`, FIRST's app sometimes said "The OpMode which was just initialized ended
  prematurely as a result of not monitoring for the start condition". And when the robot's app was busy for half a second right after START,
  Lodestar sometimes said "The Control Hub had no power for a moment". Nothing was wrong either time.
- **A lift that isn't tuned yet says so** when a program of your own asks it to move. Before, it only stayed where it was.
- **The [Runs page](docs/runs.md) leaves out programs that were stopped before START,** unless something was wrong with them.
- **Tested in simulation:** all blocks and all four programs ran in FIRST's own Robot Controller app and its Blocks editor, in an emulator with the
  Android version of a Control Hub, with a simulated robot.
- Everything else drives as before. You don't have to tune again.

## 0.24.0, December 26, 2026

- **Lodestar fits into the OpModes you already have.** Two calls, `robot.init(this, start)` and `robot.update()`, and it drives. Your state
  machine, your buttons, and your own motors, servos and sensors stay as they are. In a `LinearOpMode`, `robot.runAndWait(...)` drives and then
  goes on with your next line. [The same autonomous before and after](docs/own-opmodes.md)
- **It works together with SolversLib and NextFTC,** if your code is written with one of them. [How](docs/own-opmodes.md#with-solverslib-or-nextftc)
- **Your code may take its time.** When a program sleeps, or waits for a slow sensor, a second thread now runs the robot's loops: the robot stays on
  its path, and lifts and launchers go on. Only commands have to wait. In driver control, the robot stops after 0.3 seconds. Until now, the
  motors kept the power that they had just then, with nobody steering. That goes for `LodestarAuto` and `LodestarTeleOp`, too, and the Driver
  Station names the code that took so long. [How it works](docs/how-it-works.md#what-if-your-code-takes-its-time)
- **You may ask for the same thing in every loop,** as in `if (gamepad1.right_bumper) robot.run(robot.intake.in());`. Until now, each time was a new
  beginning: the intake stuttered, a launcher was never ready, a blocked lift pushed with all of its power for good, and a path with stops never
  ended. Now Lodestar sees that it is doing that already.
- **A wrong name in `Robot.java`** now gives one message with all names that the robot configuration doesn't have, and with those it has instead.
  For a mechanism, the Driver Station only said "NullPointerException" before.
- **The driver always gets the robot back.** Moving a stick ends a drive, even while a button is still held that asks for it.
- **The [simulator](docs/dashboard.md#the-simulator) runs all OpModes** that use your `Robot.java`, no longer only those that extend `LodestarAuto`
  or `LodestarTeleOp`. If you have copied its folder into your project, copy it again.
- **A number that is none does no harm any more.** Java says `NaN`, "not a number", for zero divided by zero. If a calculation of yours sent a
  lift or a launcher there, nothing on the robot moved until the next INIT. Now the lift stays where you sent it last, and the Driver Station
  says which number it was. A path to such a place ends the program at once and says why.
- **`robot.drive.goTo(() -> place)`** ends if your code says `null`, because there is nowhere to go. That ended the whole program before.
- **`robot.intake.off()`** turns a roller off. It does that by itself when its command ends, but in an OpMode of your own this reads better.
- **What may be different in your code:**
  - A command that you keep in a variable and start in every loop now runs once, and no longer again and again. If you want that, write
    `launch.repeatedly()`.
  - `robot.launcher.ready()` is false as soon as you have asked for another speed. `spinUp(...)` ends at once if the wheel has that speed
    already.
  - Your own `Robot`, commands and mechanisms can't have methods called `init`, `update`, `status`, `doing` or `letGo` with other meanings any
    more. If Android Studio marks one of them, give it another name.
- **Tested in simulation:** 240 random autonomous programs that sleep twice a second stay as close to their paths as those that never do. 1,200
  random commands do the same to the last digit, whether a program asks for them once or in every loop. 36 programs with `loop()` or line by line
  ran with FIRST's own OpMode and hub software on a computer, with hubs that lose their power, swapped cables, errors, and STOP while they sleep.
- Everything else drives as before. You don't have to tune again.

## 0.23.0, December 26, 2026

- **Robots without odometry wheels find out which cables are mixed up, too.** Somebody repairs the robot, and afterwards two drive motors have
  each other's encoder cables, or each other's power cables. Now such a robot stops after a few inches, pushes back and forth for about a
  second, finds out which ones, and drives on. The Driver Station names them. Robots with odometry wheels, a Pinpoint or an OTOS have done
  that for their motors since 0.18.0. [How it finds out](docs/how-it-works.md#when-cables-are-mixed-up)
- **If two motors have changed places with both of their cables,** nothing on such a robot can tell for certain which two. So it stops and names
  the ones that are most likely. It does not always notice that, so let it drive Test Path once after a repair.
- **Tested in simulation:** 240 different robots without odometry wheels drove 5,760 times with one such exchange. 5,683 times they found out
  which cables it was, and 67 times they stopped and said that something is wrong. In 1,440 of these drives we also tried the version
  before: 137 ended within 3 inches of the right place, and now 1,310 do. With the right cables, no robot believed in other ones in 7,800
  drives, many of them with walls, shoves, slippery floors or a dead motor.
- **A drive motor without power is found sooner** on a robot without odometry wheels, typically after 0.4 seconds instead of 1.8, and in three
  of four drives within 0.6 seconds instead of 7. From then on it drives with the other three.
- **After you have put the cables back,** the next program notices that a little sooner, with every kind of odometry.
- Everything else drives as before. You don't have to do anything for this, and you don't have to tune again.

## 0.22.0, December 26, 2026

- **Quick from the first loop.** A robot is switched on right before its match, and Android is slow at first with code that it has never run.
  So the first seconds of an autonomous had the slowest loops of all. Now the robot practices between INIT and START: a simulated robot
  drives 200 very short programs in the background, and the real one tells its drive motors over and over to stay off. In the first half
  second after START, Lodestar's and FIRST's own work took 0.9 milliseconds in each loop instead of 1.4, and with a lift and a launcher 1.3
  instead of 1.8. That was on a computer with the Android version of a Control Hub. The Control Hub itself is several times slower, so it
  should save several times as much there. You don't have to do anything for it.
  [How it works](docs/how-it-works.md#why-is-it-quick-from-the-first-loop)
- **The [page after a run](docs/runs.md)** no longer says "No runs yet" while it is still reading one.
- **The [guide for OnBot Java](docs/onbot-java.md)** has now been tried from start to end in FIRST's own Robot Controller app, in an emulator
  with the Android version of a Control Hub. The library has a slightly different name after the upload, and the guide now says so.
- The robot drives as before. You don't have to tune again.

## 0.21.0, December 26, 2026

- **Lodestar works with OnBot Java.** Teams that write their code in the browser, without Android Studio, upload one file and have everything:
  tuning, paths, mechanisms, cameras, the dashboard, the path maker and the page after a run.
  [One download and a guide](docs/onbot-java.md)
- **The path maker saves right on the robot.** With OnBot Java, your files are on the robot, and <http://192.168.43.1:8888/paths> finds them
  there. Drag a point, click **Save and build**, and the robot builds your code. If there is a mistake in it, the page names the file and
  the line.
- **All tests now also pass on Android 7.1,** the version on a Control Hub: once with the library as Android Studio puts it on the robot,
  and once as OnBot Java does. That was on a computer, too. Until now, the tests had only run on ordinary Java.
- **The robot's pages only open by its address,** such as `http://192.168.43.1:8888`, and no longer by a name that somebody gave it. This
  way no web site that is open on your laptop can talk to the robot.
- The robot drives as before. You don't have to tune again.

## 0.20.0, December 26, 2026

- **Lifts, arms, turrets and launchers work before you tune them, with any motor, gearbox and encoder.** Until now, Lodestar took their top
  speed from the kind of motor in the robot configuration. That is wrong for a launcher with a gearbox, and 50 times too low for a lift with
  a REV Through Bore Encoder on its spool. Now they find it out while they move for the first time. Write down how many ticks make an inch,
  a degree or one turn, and that is all. [How it works](docs/how-it-works.md#mechanisms)
- **Tested in simulation:** of 240 lifts with such an encoder that nobody had tuned, 100 ran into one of their ends with the version before,
  and 58 never got to a goal. Now none of them does either. Launchers with a gearbox, whose top speed nobody had written down, were 58 RPM
  off on average, and 428 of 1,161 balls left them slow for good. Now they are 3.5 RPM off, and always get their speed back.
- **Something blocks a lift at its very first move, and then lets go.** The version before often took that for a broken encoder and gave the
  lift up. Now it goes on.
- **One of two motors without power.** When several motors turn a lift, an arm or a launcher, and the cable of one of them comes off, the
  others go on without it, only weaker. Until now nobody noticed that. Now the Driver Station names the motor.
- **`.speed(0.5)`** makes a lift, an arm or a turret half as fast as it could be. The dashboard has a slider for that, as long as nobody has
  tuned it. A top speed that you have saved on the dashboard for one that is not tuned no longer counts, so write it in the code, or use the
  new slider.
- **The dashboard ignores saved numbers that can't be right,** because they are further away than the slider for them reaches.
- **The [page after a run](docs/runs.md)** no longer says that a healthy drive wheel hardly pushed after a hub did not answer. That happened
  in 8 of 3,000 such runs.
- Everything that is tuned works as before. You don't have to tune again.

## 0.19.1, December 25, 2026

- **Please use this version instead of 0.19.0.** With two or three odometry wheels at a hub that lost its power for a moment, 0.19.0 did not
  always notice that. On a straight path, one of the wheels hardly rolls, so its count looks the same before and after. The robot then
  believed that it was back where it began, and drove up to 3 feet too far. That happened in 52 of 1,440 simulated drives, and now it
  happens in none of them. Lodestar leaves a number at the hub, and a hub that had no power has forgotten it.
  [How it works](docs/how-it-works.md#where-am-i)
- **Fine encoders.** A hub can only say speeds of up to 32,767 ticks per second. If an encoder is faster, it sends a wrong number. A launcher
  with a REV Through Bore Encoder gets there at 240 RPM, and an odometry wheel with one at 17 inches per second. Lodestar now finds out the
  right speed. Until now, such a launcher ran up to 230 RPM too fast for a moment after its hub had failed, and Tune Mechanisms did not
  wait until it had come to a stop.
- **The guide says [how to use another encoder](docs/mechanisms.md#what-each-one-can-do)** than the motor's own for a launcher, and what to
  write if there is a gearbox or a belt.

## 0.19.0, December 25, 2026

- **A hub that loses its power or its cable for a moment no longer ruins your match.** A hit loosens one of the two cables of an Expansion
  Hub, and everything that is plugged into it stops. If it was the power, the hub then counts from zero again. Until now, a lift that was
  up then thought that it was down and drove into its upper end, a claw stayed limp, and odometry wheels on that hub sent the robot into a
  wall. Now Lodestar notices it, works out where the robot and its mechanisms are by then, tells every motor and servo again what they
  should do, and goes on. The Driver Station says which cable to check.
  [What happens to each part of the robot](docs/mechanisms.md#when-a-hub-fails)
- **You don't have to do anything for this,** and you don't have to tune again. But you can make it rare: plug the drive motors and the
  odometry into the Control Hub.
- **When a lift, an arm or a turret isn't sure where it is,** it comes close to its ends slowly, and the Driver Station says how far off it
  may be. Send it to 0 once, and it knows its place again.
- **A Pinpoint that loses its power for a moment** no longer needs the encoder cables of the drive motors to go on. The robot goes by the
  Pinpoint's own wheels and the Control Hub's gyro, until the Pinpoint's gyro has calibrated again. And until now, nobody noticed when the
  power was back within a hundredth of a second, so the robot never found the end of its path. That is fixed.
- **Heavy lifts and arms work without tuning,** even if nobody has written down how heavy they are. Until now, they came late or never when
  it took more than 2 volts to hold them. Now 6 volts are fine, too.
- **`dontStop()` no longer ends at a wall.** If no other path followed, for example because an action came next, the robot rolled on at full
  speed. Now it stops, and comes back to the end of its path.
- **Auto Tune, Tune Mechanisms, Calibrate Camera and the ten-turn check** stop when a cable comes loose in the middle of them, and say which
  one. Before, some of them could end with wrong numbers.
- **Robots without odometry wheels** no longer take a hard stop for mixed-up encoder cables. That made 2 of 240 simulated robots stop in the
  middle of a program.
- **The [page after a run](docs/runs.md)** names the hub that failed, and leaves out what only came of it.
- **If you have written a mechanism of your own,** the Driver Station now shows what its `problem()` returns for as long as you return it.
- **Tested in simulation:** in 240 random programs, the hub of all mechanisms lost its power once, for up to 5 seconds. With the version
  before, nearly nine of ten moves after that ended in the wrong place. Now nearly nine of ten end in the right one. In 240 other programs
  it was the hub of two odometry wheels. Half of the robots ended within 0.5 inches of their place, instead of 14 inches away. This version
  changes how every motor and servo gets its orders. So a whole robot has also driven with FIRST's own hub software, on make-believe hubs
  that failed in 36 different ways. It finished every program, 0.1 to 2.2 inches off. Nobody has tried it on a real hub yet.
- Everything else drives as before.

## 0.18.0, December 25, 2026

- **Mixed-up motor cables no longer send the robot away.** Somebody changes a drive motor between two matches, and afterwards two of them
  have each other's cables. Such a robot slid away from its path, corrected that in the wrong direction, and ran into a wall. Now it
  notices within a few inches that it goes somewhere else than its motors push it. It stops, tries its wheels for about a second, finds out
  which motor turns which wheel, and drives on. The Driver Station says which cables to put back.
  [How it finds out](docs/how-it-works.md#what-must-each-wheel-do)
- **The same for a motor that turns the other way round** than in Auto Tune, because the two wires of its cable have changed places.
- **Odometry wheels, too.** If two of them have each other's cables, or one counts backward since a repair, the robot can't see where it goes.
  Now it stops, says which wheel it is, and only follows the sticks until that is right. It also notices an odometry wheel that does not
  roll from the start, even without the encoder cables of the drive motors.
- **You don't have to do anything for this,** and you don't have to tune again. It works with a Pinpoint, an OTOS, and two or three odometry
  wheels. It does nothing before START.
- **You may see it once although your cables are right,** when something holds the robot, for example on a stand. The
  [page after a run](docs/runs.md) says so. If your robot does it without a reason, write `noCableCheck();` into `Robot.java`, and please
  [send us the run](https://github.com/rejatkrishnan/lodestar/issues).
- **Tested in simulation:** 2,300 robots with mixed-up cables drove the loop of Test Path. 2,259 of them found out how their motors were
  plugged in, mostly within two seconds, and ended in the right place. The others could not tell, so they stopped and said that. With the
  right cables, no robot in 8,400 random programs and drives ever believed in other ones. If you want to see it on your robot, exchange two
  cables: [how](docs/first-test.md#10-let-something-break-if-you-like).
- **The [comparison with Pedro Pathing](docs/comparison.md#when-two-motor-cables-are-mixed-up)** has drives with mixed-up cables, too.
- Everything else drives as before.

## 0.17.0, December 25, 2026

- **The robot takes its exact place from a wall.** After a hard hit or a few minutes of driving, every robot is a little off. Put
  `robot.drive.squareUp()` on a button, and it drives to the nearest wall and lays itself flat against it. Then it knows again how far it
  is from this wall, and which way it faces. `squareUpInCorner()` does that at both walls of a corner, and then it knows its whole place.
  That takes no camera, and works with every kind of odometry. [How to use it](docs/paths.md#take-the-exact-place-from-a-wall)
- **Measure your robot before you use it.** Until now, `size(length, width)` in `Robot.java` was only for the dashboard. At a wall the robot
  goes by it, so measure to the outside of what touches the wall.
- **Balls that lie at the wall** rarely fool it. The robot feels when it leans on something that is not a wall, and looks for the wall again
  beside it. [How it feels that](docs/how-it-works.md#where-am-i)
- **`turnTo(...)` and `face(...)` work right at a wall, too.** There was no room for the corners of the robot, so it got stuck and gave up
  most of these turns. Now it moves away from the wall as far as its corners need, if `Robot.java` says how large it is.
- **The [page after a run](docs/runs.md)** says how far off the robot had been when it lay against a wall, or why it did not find one.
- **Tested in simulation:** 240 different robots tried it five times each, about an inch and a degree away from where they thought they
  were. All 1,200 tries worked, in 1.8 seconds on average, and in 3.1 seconds in a corner. With a ball in the way it was 1,197. Nobody has
  tried it on a real field yet. If you do, please [tell us](https://github.com/rejatkrishnan/lodestar/issues) how it goes.
- Everything else drives as before, and you don't have to tune again.

## 0.16.0, December 25, 2026

- **A drive motor whose cable comes off no longer ends your autonomous.** Before, the robot drifted, thought that the floor was slippery,
  and gave up steps of its program. Now it mostly knows within half a second which motor does nothing, makes sure of it by its current,
  and drives on with the other three. That takes about a third longer. The driver can go on, too, and the robot still goes where the stick
  points. The Driver Station says which motor to check. [How it finds out](docs/how-it-works.md#what-must-each-wheel-do)
- **The same for** a set screw that gets loose, a motor that burns out, and a plug that only slips for a moment. Once the motor works again,
  the robot uses it again, mostly within 0.2 seconds.
- **You don't have to do anything for this,** and you don't have to tune again. It works with every kind of odometry.
- **Auto Tune notices it, too.** If a drive motor stops working while it tunes, it stops and names the motor. Before, it could finish with
  wrong numbers.
- **The [page after a run](docs/runs.md)** says which motor did nothing and for how long, and does not blame the floor or another robot for
  what came of it. The log has three new columns for it.
- **Tested in simulation:** in 480 random programs a motor died on the way. The robots gave up 31 steps of these programs, and 177 with the
  version before. In 60 hours in which simulated drivers rammed walls, slipped and got shoved, it took three good motors for dead, two of
  them only for a moment. If you want to see it on your robot, pull out one cable:
  [how](docs/first-test.md#10-let-something-break-if-you-like).
- **Lifts, arms and turrets with a far too high `stiffness(...)`** in `Robot.java` no longer shake, or run to their end at full power. More
  than the motor can follow now counts as the most that it can. Those that you have tuned move as before.
- **The [comparison with Pedro Pathing](docs/comparison.md#when-a-drive-motor-fails)** has drives in which a motor dies, too.
- Everything else drives as before.

## 0.15.0, December 24, 2026

- **An odometry wheel that jams no longer sends the robot into a wall.** A string gets caught in it, its spring breaks, or the robot drives
  onto something and the wheel hangs in the air. Nothing reports that, so the robot thought that it stood still, and pushed harder. Now it
  compares the odometry with its drive wheels, and with what its motors should do. Mostly within a tenth of a second and a few inches it
  knows which wheel has stopped. Then the drive wheels count in its place, and it makes up for what it has missed. The Driver Station says
  which wheel to check. [How it tells that from a wall](docs/how-it-works.md#where-am-i)
- **To get this,** plug in the encoder cables of all four drive motors. If you have not run Auto Tune since 0.12.0, run it once more.
- **Tested in simulation:** we let a wheel jam on the way in 1,920 random programs, and half of the robots knew their place to within 0.8
  inches at the end. In 53 hours in which simulated drivers rammed walls, slipped and got shoved, it blamed one wheel that did nothing
  wrong. We also put 658 jams into the recordings of a real robot, and it noticed 656. If you want to see it on your robot, tie one
  odometry wheel up and drive around: [how](docs/first-test.md#10-let-something-break-if-you-like).
- **The same for an OTOS** that counts too little without knowing it, because it hangs too high above the floor.
- **The [comparison with Pedro Pathing](docs/comparison.md#when-the-pinpoint-fails)** has drives with a jammed wheel, too.
- Everything else drives as before.

## 0.14.0, December 24, 2026

- **It reads a SparkFun OTOS.** This sensor looks at the floor like a computer mouse, so a robot with one needs no odometry wheels. Write
  `otos("sensor_otos");` in `Robot.java`, and run Auto Tune. The sensor may sit anywhere under the robot and point any way, because Auto
  Tune finds that out. It only needs you to measure one distance and to line the robot up with a strip of tape once.
  [Setup](docs/setup.md#sparkfun-otos)
- **An OTOS that fails in a match** does not end your autonomous. When its cable comes off, when it loses its power for a moment, or when it
  cannot see the floor, the drive wheels stand in for it, just as for a Pinpoint. We let it fail on the way in 2,880 random programs, and
  every robot finished its program.
- **Has it calibrated wrong,** because somebody touched the robot, then the robot notices that before START, and takes it out.
- **We have only simulated this.** If you have an OTOS on a robot, please
  [tell us](https://github.com/rejatkrishnan/lodestar/issues) how it goes.
- Robots with other odometry drive as before, and you do not have to tune them again.
- **The [race on a real robot](docs/race.md)** now lets Pedro Pathing brake the way that was best for it in the newest comparison. If you
  have copied the race into your project, copy it again.

## 0.13.0, December 24, 2026

This version is about lifts, arms, turrets and launchers. We built 240 different simulated robots with one of each, tuned them the way a
person would, and sent them around with random programs. These change their minds on the way, block the mechanisms, push them, give them
something to carry, and pull out their cables. Whatever went wrong is fixed.

- **Run "Lodestar 5: Tune Mechanisms" once more** for each lift, arm, turret and launcher. The new tuner measures how strong a motor is and
  how late it reacts much more exactly, and where the weight of an arm sits. After that, moves take 25% less time. Your old tuning still
  works, with the same speeds as before.
- **It stops where it should.** `to(18)` no longer counts as done when the lift only flies past 18 inches. When the driver lets go of the
  stick, a lift stops smoothly and stays there. Before, it sprang back. By hand, it also slows down before its ends.
- **A turret that follows a moving goal** moves along with it instead of running after it. It is 6 times less behind.
- **Loads and pushes.** When a lift carries something, or another robot leans on an arm, it notices that within a tenth of a second and
  makes up for it.
- **Something in the way** no longer keeps an autonomous waiting forever. `to()` ends when the mechanism could not move on for 1.5 seconds,
  and `spinUp()` when the wheel has not come closer to its speed for 2 seconds. Then the motor only pushes gently, so that it does not burn
  out. `isBlocked()` tells you about it. [More](docs/mechanisms.md#what-each-one-can-do)
- **Launchers are ready for the next ball after a third less waiting,** and `ready()` no longer flickers while the wheel holds its speed. A
  warm motor or a tired battery changes the speed by 7 RPM instead of 13.
- **A cable comes off, and the robot goes on.** Before, a launcher without its encoder ran away at full power, and most lifts ran into
  their end. Now Lodestar notices it, mostly within a second, says which cable to check, and goes on by what it knows about the motor.
  It also says when it is the motor that gets no power. [What happens then](docs/mechanisms.md#when-a-cable-comes-off)
- **An encoder that counts the wrong way** no longer makes a mechanism run away. Lodestar turns it around and says what to change. For one
  that you have not tuned, you can write the ticks with a minus: `ticksPerUnit(-50)` or `ticksPerTurn(-28)`.
- **Not tuned yet?** Lifts, arms and turrets for which only a few numbers are written in the code now move nearly as exactly as tuned ones.
  They find out how heavy they are while they move.
- **Driver control knows where autonomous has left the lift,** the arm and the turret, even if they sank in between or somebody moved them.
  And an autonomous says at INIT when one of them is still up from the last run.
- **Two false alarms are gone.** A robot that stood still for two seconds sometimes said that the encoder of a drive motor does not count.
  And the page of the run took gentle braking of an arm for shaking.
- **The comparison with Pedro Pathing is fairer to Pedro now.** Its best settings are chosen on the very days of the race. That makes
  Pedro a little quicker: on a rough day Lodestar arrives 13% sooner instead of 15%, and after a shove both are about equal. Lodestar
  still stays 3 to 4 times closer to the path. [All numbers](docs/comparison.md)
- **For your own mechanisms and commands:** let `problem()` in a `Mechanism` say what is wrong with it. `resume(seconds)` is called when
  driver control starts. And `failure()` in a `Command` tells the page of the run why it did not do its job.

## 0.12.0, December 24, 2026

- **When the Pinpoint fails in a match, the drive wheels stand in for it.** Its plug can come off in a crash, and static electricity can
  shut it down. Until now the robot stopped then. Now it goes on by the encoders of its four drive motors and the gyro of the Control Hub,
  until the Pinpoint answers again. We let the Pinpoint die on the way in 800 random programs. Every robot finished its program, and five
  seconds later they were 1.1 inches off on average. [What happens without that](docs/comparison.md#when-the-pinpoint-fails)
- **To get this,** plug in the encoder cables of all four drive motors, and run Auto Tune once more. It measures how they count, and says at
  the end whether the drive wheels can stand in. As long as the Pinpoint works, the robot drives as before.
- **A Pinpoint that does not answer at INIT** no longer ends the program. The Driver Station says what to check, and you can still plug it
  in before the match. If that does not help, the robot plays the match by its drive wheels.
- **The cable of an odometry wheel comes off at the Pinpoint.** The Pinpoint then says that it cannot see that wheel. Lodestar did not
  listen, thought that the robot no longer moved that way, and the robot ran away. Now the drive wheels stand in here, too.
- **It says more exactly what is wrong.** The Driver Station and the [page of the run](docs/runs.md) name the cable to check, for example
  "The Pinpoint cannot see the odometry wheel on its X port". In driver control the gamepad buzzes three times.
- **Without odometry wheels: mixed-up encoder cables.** If somebody plugs the encoder cables of the drive motors into the wrong ports after
  Auto Tune, the robot notices within a few inches, stops and says so. Until now it ran away from its path.
- **Without odometry wheels: a mistake is fixed.** When a program began while one encoder cable was off, the robot thought that it stood up
  to 28 inches from where it was.

Your tuning still works.

## 0.11.0, December 24, 2026

For this version a computer wrote thousands of random programs, for 240 different simulated robots on all kinds of floors, and another one
pushed the sticks at random. Whatever went wrong is fixed.

- **For drivers, the controller that keeps the robot on its paths now drives for them, too.** The robot goes 1.7 degrees beside the
  direction of the stick on average instead of 5.2. When the driver lets go, it stops within 60% of the way. And with `aimAt(...)` it looks
  0.2 degrees beside its point while it drives instead of 2.2. The sticks feel different again, so let your drivers try it before the next
  match. [How it works](docs/how-it-works.md#what-must-each-wheel-do)
- **No drive is given up in the open.** In 1 of 100 random programs a robot gave up a path or crept along at 3 inches per second. Most of
  these paths began somewhere else than where the robot was, because the drive before had been cut off by a `timeout`. Others turned
  straight back at the tip of a curve. In 6,400 programs with 44,800 drives and turns, none is given up any more.
- **It knows slippery floors sooner.** On a floor with half the usual grip, 1 in 10 robots slid 3 to 4 inches past every stop and never
  noticed why. Now the robot learns what a floor holds in bends and while it brakes, too, not only when it takes off. Slipping wheels at the
  first take-off are no longer taken for a wall, and heavy robots brake with all four wheels on dust. On such a floor, paths are 14% more
  exact.
- **Turns are exact and take 8% less time.** 1 in 20 went 2 to 21 degrees too far and came back. Now 19 of 20 go at most 0.2 degrees
  too far on their usual floor, and 0.7 on a slippery one. Robots can turn harder than Auto Tune thought, and they always begin to
  brake in time.
- **A `maxAcceleration` counts for sudden changes of direction, too.** When a driver threw the stick the other way at full speed, or with
  `goTo`, a robot braked up to 1.6 times as hard as its limit, because friction helps it to brake.
- **`goTo` with a turn on the way** stops in time on slippery floors. Before, a few robots went 2 to 4 inches too far and came back.
- **`gentle(0.3)`** makes a robot that strafes speed up 0.3 times as quickly as usual. Before, it only crept at 5 inches per second.
- **The planned time of a path** counts a turn at its start, too. It was 0.6 seconds too short for paths that begin with a big turn.
- **Auto Tune without odometry wheels** measures robots that only creep to the side at low power. 5 of 240 got wrong numbers before, or
  none. And if a measurement makes no sense, Auto Tune says so and does not use it.

Your tuning still works.

## 0.10.0, December 24, 2026

The recordings of the first real robot showed that its mecanum wheels do a few things that Lodestar and its simulator did not know
about. Now both do.

- **It stays closer to its path, most of all on slippery floors.** In 1,200 simulated drives with 240 different robots, it strayed 0.10
  inches from the path instead of 0.15, and was as quick as before. On floors with a third less grip it is 0.12 instead of 0.39, and the
  worst drive went 1.2 inches wide instead of 7.9. It now knows how the rollers of the wheels hold the robot back whenever it moves to
  the side, and which part of a push the motors need for themselves. When the wheels cannot hold everything, steering comes first.
  [How it works](docs/how-it-works.md#what-must-each-wheel-do)
- **For drivers, the robot goes where the stick points,** and equally fast in every direction. Before, a stick that pointed diagonally
  sent the robot up to 12 degrees beside it, and only half as fast. The sticks feel different because of that: a small push already moves
  the robot, and `speed(0.4)` really is 40% of the top speed. Let your drivers try it before the next match.
- **It leaves a wall quickly.** A robot that had pushed against a wall drove away slowly, because it still counted on the push of the
  wall. That cost 0.1 to 0.3 seconds each time. And while it pushes against a wall, `robot.drive.velocity()` is 0 now, as it should be.
- **It notices a slippery floor on the first drive,** also when the program says only after INIT where the robot stands, for example
  because a driver chooses the alliance. Lodestar took that for a bounce off a wall. With a third of the usual grip, the robot then slid
  8 inches past the end of its first path. Now it is 0.2.
- **Auto Tune notices every pair of drive motors with each other's names,** and almost every one without odometry wheels. It
  also measures very heavy robots, and robots with a very low `maxAcceleration`, more exactly.
- **The simulator is closer to a real robot.** Its wheels need as many volts to roll, strafe and turn as those of the first real robot,
  within 8%. So the times that it shows change a little. We measured the [comparison with Pedro Pathing](docs/comparison.md) again with
  it, and tried more settings for Pedro. Lodestar stays 3 to 4 times closer to the path, and arrives 3% sooner on a normal day.
- **The times of paths fit.** What the path maker says is right within 1% on average.
- **Programs whose loops become slow at START** no longer make the robot shake for a moment. Cameras and dashboards can do that.
- **Robots without odometry wheels** are gentler to their wheels, because each slip is a mistake for them.
- **The page of the runs** judges more exactly how hard each wheel pushes, and no longer writes "NaN degrees".

Your tuning still works. Does your `Robot.java` have a `maxAcceleration` below 100, and did you tune with 0.9.0? Then run Auto Tune once
more, and the robot becomes up to 15% quicker.

## 0.9.0, December 24, 2026

- **It drives without odometry wheels.** Write `driveEncoders();` in `Robot.java`, and the robot counts how far its drive motors turn.
  Auto Tune then asks you twice for a distance that you measure with a tape. It is less exact this way: after an autonomous with four
  paths, 24 simulated robots were 0.8 inches off on average, and 0.3 with a Pinpoint.
  [How to set it up](docs/setup.md#no-odometry-wheels).
- **Auto Tune needs less room:** a strip 3 tiles long and 2 tiles wide, instead of 3 by 3 tiles. So it fits beside the HIVE on a
  complete BIOBUZZ field. Put the robot in the middle, with its front looking along the strip.
- **Auto Tune notices motor names in the wrong order.** If the names of the left motors were exchanged with those of the right ones, or
  the front ones with the back ones, it finished without a word, and the robot then drove every path mirrored. Now it stops and says
  which names to swap.
- **It no longer takes slipping wheels for a wall.** On a floor with less grip than the one where it was tuned, a robot with a twisted
  frame sometimes believed that something was in its way. It then held back, and drove on up to 8 inches beside its path. Now it pushes
  gently for a moment when it is in doubt, and knows. In 3,600 simulated drives on such a floor, that happened 49 times before. Now it
  is 2 times, and the worst drive is 1.5 inches off.
- **It gets along walls better.** Weak robots that hit a wall at an angle could get stuck there. Now they push the way they slide.
- **Robots with a `maxAcceleration` know their grip.** Auto Tune took 1.3 times that limit for what the tires hold, on every floor. So on
  a slippery one, some of these robots went 1 to 2 inches wide in tight curves. Now it measures the grip, also with gentle pushes. If
  your `Robot.java` has a `maxAcceleration`, run Auto Tune once more.
- **Auto Tune works with a very low `maxAcceleration`,** too. Under about 80 it could not measure some robots, and others went a few
  feet too far.
- **Lodestar 4: Calibrate Camera** says right away if the robot has to be tuned first.

Your tuning still works.

## 0.8.0, December 24, 2026

- **It recovers better from other robots.** A shove in the middle of a path costs 0.09 seconds instead of 0.14. A robot whose motors
  react late no longer swings to the other side of its path on the way back. [All numbers](docs/comparison.md#being-shoved).
- **A hit no longer confuses it.** The robot learns while it drives how late its motors react. Each hit made it believe that they react
  10 to 25 thousandths of a second later than they do, and it corrected too carefully for a while after that.
- **Quick loops without a Pinpoint are as exact as slow ones.** With two or three odometry wheels on a hub and more than about 150
  loops a second, the measured speed got rough. At 180 loops a second, the robot strayed 0.24 inches from its path. Now it is 0.09 at
  every speed of the loops.
- **Auto Tune** measures the grip of the floor more exactly, on every robot.

Your tuning still works.

## 0.7.0, December 23, 2026

- **Check the comparison with Pedro Pathing on your own robot.** Two programs tune Pedro with its own tuner, and then drive the same path
  with both, in turns. The Driver Station shows who stayed closer to the line and who arrived sooner.
  [How to race](docs/race.md).
- **Choose something before START.** Write `beforeStart(telemetry)` in your OpMode, and the drivers can set a delay or a plan with the
  gamepad. [How to do that](docs/mechanisms.md#choose-something-before-start). In the BIOBUZZ autonomous that waits for your partner, the
  dpad now sets how long.
- **The Driver Station says what went wrong in the last run,** as soon as you press INIT again. You no longer need a laptop for the most
  important thing. `simulator:autos` says it for each autonomous, too.
- **The dashboard shows what your program writes on the Driver Station,** also in the simulator. "Running now" says what each group of
  commands is doing at the moment.
- **The simulator has two complete gamepads,** with triggers, dpad and all buttons, on the keyboard or plugged into your laptop.
  `aWasPressed()` and its relatives work there, too. `simulator:autos` also finds a mistake in `show(telemetry)`.
- **`robot.drive.wheelPowers(...)`** turns the wheels with numbers from a controller of your own.
- **A [cheat sheet](docs/cheat-sheet.md)** with everything a team writes, on one page.
- **The comparison is fairer.** Shoves now come from both sides, and Pedro Pathing's motors get their commands by exactly the rule in its
  own code. Lodestar stays 3.5 to 4 times closer to the path. [All numbers](docs/comparison.md).

## 0.6.0, December 23, 2026

The first real robot recorded its whole first evening. This version is what those recordings taught us. The numbers below come from
the simulator.

- **It stays closer to its path.** On a match day the furthest point of a drive is 0.11 inches off on average, instead of 0.15. For
  a tall robot that rocks it is 0.13 instead of 0.18. The motors run more smoothly at the same time.
  [All numbers](docs/comparison.md).
- **It starts straight.** Many robots turn a little whenever they start hard, always to the same side, because two of their wheels
  carry less weight than the others. Lodestar now knows what each wheel carries and steers against the turn before there is one. It
  was 1 degree, and is 0.2 now. The page of the run says which wheels it is, and here is
  [how to mend it](docs/tuning.md#if-it-says-that-two-wheels-carry-less-weight).
- **Slow programs drive well, too.** With 25 loops a second or fewer, the robot shook and gave up 1 of 3 drives. Lifts, arms,
  turrets and flywheels could shake as well. Now all of them stay calm down to 12 loops a second.
- **Loops are faster.** The computing takes half the time, the battery is read five times a second, and a motor only gets a new
  command when that changes something.
- **It no longer needs help against shaking.** The robot learns while it drives how late its motors react. If it shakes all the
  same, it notices that after a moment and corrects more gently. The page of the run then says which number would suit it.
- **A path may run an inch too close to a wall.** The robot leans on the wall gently and slides along. Before, it got stuck and gave
  up.
- **It judges the floor better.** It knows a slippery floor within a tenth of a second. It no longer takes a wall that it pushes
  into, slides along or bounces off for one.
- **`goTo` and `turnTo` stop closer to the place,** 0.07 inches off on average instead of 0.12.
- **Launchers keep their speed while the robot drives.** A wheel at 3150 RPM stays within 3 RPM on average, instead of 11. Light
  wheels no longer shoot hundreds of RPM past their speed when they start.
- **It brakes in one go.** Before, the end of a path could feel like braking twice. And when the battery cannot do everything at
  once, slowing down now comes first, so that a turn does not go too far.
- **A gyro that calibrated wrong is found at shorter stops.** Several short ones count together.
- **The simulator is closer to a real robot.** Walls push on the corners of the robot and turn it, and its Pinpoint is as quick and
  as exact as a real one.

Your tuning still works. When you have a minute, run **Lodestar 1: Auto Tune** once more, because it now also measures the weight on
the wheels, how well they hold and how far the battery drops. If `tuning().responsiveness` is in your `Robot.java`, take it out: 1.0
corrects more firmly than before, about as 1.6 did.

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
