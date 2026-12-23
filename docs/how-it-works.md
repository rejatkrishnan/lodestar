# How it works

You do not need any of this to use Lodestar. It is here for the curious, and for your engineering portfolio.

Every loop, about 100 times a second:

```
read sensors -> where am I? -> where will I be when this command lands? -> what must each wheel do? -> send
```

## Where am I?

**Odometry.** Two or three wheels and a gyro give a small move each loop. It is added up along an arc, not a straight line,
which matters when the robot turns while it drives.

**Three wheels.** The left and the right one tell the heading without a gyro, but a wheel slips a tiny bit while it rolls. If
one side slips by a hundredth of an inch, that looks like a turn of a twentieth of a degree, and such turns add up to half a
degree and more in an autonomous. So ten times a second Lodestar also asks the hub's gyro, and a Kalman filter weighs the two.
Whenever the robot stands still, it learns how quickly the gyro creeps.

If one of these two wheels jams, loses its cable or leaves the floor in a crash, that looks like a turn that starts in an
instant. No robot can do that. Lodestar then asks the gyro on every loop, finds out which wheel is wrong, and goes on with the
other wheels and the gyro. If it turns out that a turn never happened, it also corrects the way that it added up in that direction.
In 5,900 simulated drives with such a wheel, the heading was never more than 0.4 degrees off. The robot ended 0.2 inches from its
place on average when the wheel only stopped for a moment, 0.6 when it stayed stuck, and 1.9 in the worst case.

**Failed readings.** A loose cable or a busy hub makes a reading fail, and the FTC SDK then hands over zeros as if they had
been measured. Lodestar ignores those, and any jump that no robot could make. Meanwhile it goes by its motors. After a
quarter of a second without a reading it stops, and after two seconds it gives up the path.

A driver can go on without odometry. The hub's own gyro takes over, so "forward" on the stick stays the same direction on the
field. If that gyro does not answer either, the sticks count from the robot's own front. The gamepad buzzes, and the Driver
Station says what is wrong.

**A Pinpoint without power.** When its plug loosens for a moment, a Pinpoint forgets which way its wheels count and where they
sit. It starts again from zero, and it calibrates its gyro while the robot is still moving. Lodestar notices that its settings
are gone and stops the robot. It sets the Pinpoint up again, takes the heading from the hub's gyro, works out from the motors
how far the robot rolled in the meantime, and finishes the path. In 21 simulated power cuts the robot ended 1 to 4 inches from
its place, and lost 1 to 1.5 seconds.

**A gyro that creeps.** A gyro first has to learn what standing still looks like, which takes a quarter of a second. If someone
touches the robot just then, its heading creeps for the whole match. We have seen a quarter of a degree per second on a real
robot, which is 8 degrees by the end of an autonomous. A Pinpoint even hides it, because its heading stands still as long as the
robot does. Lodestar does two things about that.

- Between INIT and START it watches the odometry wheels and the gyro. Once nobody has touched the robot for 0.6 seconds, the
  Pinpoint's gyro calibrates. If all stays quiet for another half a second, the screen says READY. With two wheels and no
  Pinpoint, Lodestar watches the hub's gyro for a second instead, and learns how quickly it creeps.
- A robot cannot turn without rolling its odometry wheels. When the heading creeps although they stand still, that is the gyro's
  mistake. Lodestar measures it at every stop and leaves it out from then on. The gyro was like that on the way there as well,
  so when the robot drives on, Lodestar also takes out what the mistake did to its position and its heading. In the recording of
  that real robot, it finds the whole error at the first stop.

With two wheels and a hub gyro that creeps by 0.3 degrees per second, the simulated robot ends 0.3 degrees off, just as with a
perfect gyro. Without all this it would be 5 degrees.

**From one program to the next.** Between autonomous and driver control no program runs, but a Pinpoint goes on counting, and so
do the encoders of a hub. When driver control starts, Lodestar first asks them how far the robot has moved since autonomous last
looked. That matters when autonomous is cut off in the middle of a drive, because the robot rolls on. In 60 simulated tries it
then knew its place to 0.3 inches, and to 0.8 inches at worst. Going by the last known place, it would be up to 10 inches and 17
degrees off.

**Cameras.** An extended Kalman filter holds x, y and heading, and how unsure it is about them. The same filter also learns what
is slightly wrong with its own information: how each camera is really turned, tilted and placed, how late its pictures are,
whether its lens makes everything look too near or too far, and where each HIVE really rests.

Errors like these are the same in every picture. A filter that takes them for noise grows surer with each picture, and follows a
badly measured camera to the wrong place. This one looks for the explanation that fits everything the robot has seen, from
wherever it has been. That is why a ruler is enough.

- **A tag gives a direction and a distance.** Those are what a camera measures well, much better than how a single small tag is
  turned.
- **A picture shows the past.** It is 30 to 80 ms old when it arrives. So the tag is compared with where the robot was when the
  picture was taken, which the filter looks up in the last 256 steps of the odometry.
- **Bad sightings are thrown out.** Each tag may have several resting places, and its height picks one. A sighting that fits none
  of them, or is further off than the filter's own uncertainty allows, does not count (a Mahalanobis gate).
- **The heights give away a wrong tilt.** Every sighting votes for each tilt that would put its tag at one of its heights. The
  real tilt gets the votes of all tags, and a wrong one only those of some.
- **After a hit** good sightings keep pulling the same way. The filter then trusts the wheels less until they stop, and has caught
  up within about half a second. It goes on trusting the gyro, which a hit does not disturb.
- **An autonomous knows where it starts.** If the tags say something quite different there, the filter doubts the camera first and
  works out how it would have to be turned.
- **In driver control nobody may have said where the robot is.** Then two tags tell. The odometry knows how they lie relative to
  each other, and so does the map. There is only one way to turn and move one picture so that it fits on the other, and that
  gives the position and the heading. If a tag is suddenly somewhere else, somebody has lifted the robot, and the search starts
  again.

## Where will I be?

A command takes time to reach the wheels: the loop, the hub and the motor. Auto Tune measures that. The follower predicts the
robot ahead by that much with its motor model, and steers from there.

A small observer also estimates pushes the model does not explain, such as a sloped floor or a dragging wheel, and cancels them.

**Tall robots rock.** A robot that is pushed leans, and swings back and forth about ten times a second until that dies out.
The odometry wheels are on the floor, so they feel every swing. Correcting that as if the robot drove wrong comes half a swing
too late, and keeps the robot shaking. So the observer splits the measured speed in two, with a Kalman filter in each direction.
What swings that quickly is rocking and is left alone. The rest is driving. How quickly a robot rocks depends on its weight and
height, so six filters listen while it drives, each for another rate, and the one that foretells the readings best decides.

## What must each wheel do?

**The model.** For each of the three directions a mecanum robot can move:

```
volts = kS * sign(v) + kV * v + kA * a
```

Auto Tune fits these nine numbers, and how hard the tires can push and brake, from about 40 seconds of driving. It compares
the bend in the measured positions over a tenth of a second with what the volts did in that time. Speeds and accelerations
worked out from one reading to the next would be too noisy, and would make the robot look quicker than it is.

**Before the path.** Going backward from the end, Lodestar works out the fastest speed at every inch from which the robot can
still slow down for everything ahead. The limits are each wheel's voltage and grip, not one top speed for the whole robot.
This happens during INIT.

**Stops on the way.** Where a path turns back on itself, no speed above zero would do. Lodestar splits it there and plans each part
by itself. At such a point the robot comes to rest, turns if it has to, and drives on.

**On the path.** Each loop:

1. Find the closest point on the path.
2. Work out the acceleration to follow the bend (`speed² × curvature`), to turn with the path, and to close any error.
3. Reserve that at every wheel.
4. Ask how much is left. All eight limits, voltage and grip at four wheels, are straight lines in one unknown: the acceleration
   along the path. The answer is an exact interval, found with a few multiplications.
5. Speed up or brake with that, up to the planned speed.
6. Turn it all into volts, divide by the battery voltage, and send.

So the robot is always as fast as its wheels allow, and steering never has to compete with speed.

**Closing an error.** Close to the line, the correction is proportional. Far away, it is the highest speed from which the
robot can still stop on the line, `v = sqrt(2 a d)`. That is why big corrections do not overshoot.

**Turning on the spot, and driving straight to a place.** There is no path here, only a goal. The robot speeds up until it has to brake.
From then on it brakes just as hard as it takes to stop exactly there, `a = v² / 2d`, worked out again on every loop. If it has to
drive and turn, it splits the grip of its tires so that it is done with both at the same time. A quarter turn takes 0.6 seconds in
simulation and goes 0.1 degrees too far.

**Braking.** A motor driver in a REV hub does not brake a wheel that gets a little power in the direction it is turning
already. The wheel just coasts. Only zero power and reverse power brake it. When a wheel needs less braking than zero power
gives, Lodestar takes turns between coasting and braking from loop to loop, so that the average is right. The model of the
robot knows this too, and it knows how far the battery sags under the load of the moment.

**Stopping.** The motors go off as soon as the robot would roll to a stop within 0.04 inches of the right place. They come back on
only if it rests more than 0.12 inches away, or something pushes it. That is why it stands still and quiet at the end.

**Tall robots tip.** A robot with its weight high or far back lifts its wheels before its tires slip. In its fast runs, Auto Tune
watches the gyro inside the Control Hub. When the robot leans more than 3 degrees, it sets the robot back down, and repeats the
run with a third less push until all the wheels stay on the floor. From then on, the push along each axis of the robot is one
more limit in step 4, and the planned speeds use 70% of it. The rest is kept for corrections.

**Something in the way.** A robot that pushes against a wall shakes, so its measured speed says little. What counts is whether it
gets closer to where it is going. When it has not for a second, it gives up that drive, and the autonomous goes on. At the end of a
path it has 0.6 seconds to get exact, and more only while it still gets closer.

**Floors differ.** When the robot takes off, its wheels push about as hard as the tires can. Lodestar compares how quickly it really
gains speed with what Auto Tune measured. So it knows how much grip this floor has before it brakes for the first time. On a
slippery floor it plans with less, brakes earlier and corrects more gently. With a third of the usual grip, the simulated robot stops
0.1 inches past its goal. If it did not know, it would slide 1.5. A robot that touches a wall is slow for another reason, so what
happens there does not count.

## Mechanisms

Lifts, arms and turrets use the same idea: a measured model with gravity, a smooth plan that respects top speed and
acceleration, feedforward from the model, and a spring and damper whose stiffness follows from the measured delay. An arm's
gravity term changes with the cosine of its angle. A flywheel uses a speed observer, because the hub reports motor speed in
coarse steps.

Their motors coast at low power too. So a heavy lift on its way down, and a turret that slows down, also take turns between
coasting and braking. Otherwise the lift would drop, and the turret would swing past its goal. The tuner leaves out every
moment in which a motor coasted, because the volts say nothing about the mechanism then. Close to its speed, a flywheel may
coast. When it needs a much lower speed, it brakes.

**When was that?** A hub needs 2 or 3 milliseconds to answer, and now and then 10 more. In a single millisecond, a launcher
at 3000 RPM turns more than one tick of its encoder. So a reading counts for the moment in which the hub looked, and volts count
from the moment they were sent. A flywheel, lift, arm or turret leaves out a reading that took much longer than usual, because
nobody knows when in that time the hub looked. The model fills in for it.

**Launches.** One slow reading can be an accident, but two in a row mean that a ball took speed from the flywheel. Then it
follows the encoder three times as quickly, and pushes until the speed is back.

**Weight.** What the volts did not spend on friction and speed went into speeding the wheel up. A flywheel that nobody has tuned
adds that up while it starts, and so it knows how heavy it is before it gets to its speed.

**Not tuned yet.** Somebody has written down how many ticks make a degree, and nothing else. Then the kind of motor in the robot
configuration tells how fast the arm can go, and the arm finds out its own weight where it stops: as long as it hangs too low, it
pushes a little harder. Tuning makes it quicker and more exact.

## How does it know what went wrong?

The robot writes down about 40 numbers on every loop. After the run, the [page of the runs](runs.md) looks for things that a healthy
robot does not do.

- **A hit.** No motor can change the speed of a robot by 22 inches per second within a twentieth of a second. Something else did.
- **Shaking.** The robot swings, and its motors swing at the same rate. If only the robot swings, it is rocking or driving a curve.
- **A weak drive wheel.** All four wheels move the robot together. Which one does less? A least-squares fit finds how hard each one
  pushed, from the power that each got and how the robot gained speed with it.
- **Slow loops.** Each loop is timed in parts, so the page can name the part that took long, and the command that ran then.
- **One trouble explains another.** After a hit, the robot is off its path and arrives late. Then the page only tells you about the
  hit.

## How can a page change my code?

The path maker reads your Java file as text, much as a compiler does. It follows constants, helper methods and `alliance.path(...)`,
and builds each path with the same code the robot uses. For every number it also remembers where in the text it is written. Dragging
a point replaces those few characters and nothing else. The times come from the same plan the robot drives by.

## Where to look in the code

| File | What is in it |
|---|---|
| `control/PathFollower.java` | The loop above |
| `control/WheelSolver.java` | The exact interval |
| `control/SpeedPlan.java` | The backward pass |
| `path/PathBuilder.java` | Rounded corners, and stops where a path turns back |
| `control/MotionObserver.java`, `AxisFilter.java`, `RockFinder.java` | Prediction, disturbances and rocking |
| `control/MotorDriver.java`, `BatteryModel.java` | What a hub motor and the battery really do |
| `localization/PoseEstimator.java` | The Kalman filter for the position |
| `localization/WheelOdometry.java`, `HeadingFilter.java` | Two or three wheels, and one of them failing |
| `localization/SafeOdometry.java`, `JumpCheck.java` | Failed readings |
| `localization/ReadyCheck.java`, `SteadyGyro.java` | A gyro that creeps |
| `ftc/PinpointOdometry.java` | The Pinpoint, and what happens when it loses its power |
| `SpareGyro.java` | The hub's gyro, for when the odometry fails |
| `tuning/AutoTuner.java` | The tuning procedure |
| `ftc/HubLevel.java` | How far the robot leans |
| `mechanism/PositionMotorTuner.java`, `MotorFit.java` | Mechanism tuning |
| `mechanism/Flywheel.java`, `MotorObserver.java` | How fast a mechanism moves right now |
| `ftc/HubRead.java` | When the encoders were read |
| `sim/MecanumSim.java` | The simulated robot |
| `dashboard/PathCode.java`, `PathMaker.java` | How the path maker reads your code, and its times and warnings |
| `RunLog.java` | What is written down on every loop |
| `dashboard/RunReport.java`, `RunCheck.java`, `WheelCheck.java` | What the robot did in a run, and what went wrong |
