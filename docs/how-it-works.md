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

**No odometry wheels.** Then the encoders of the four drive motors tell how far the robot goes, and the hub's gyro tells how it turns.
How many ticks make an inch depends on the wheels, the gears, and how much the rollers give way when the robot slides to the side.
Nothing on the robot can see that, so Auto Tune asks somebody with a tape measure. Wheels that push always slip a little, and more so
the harder they push. So the robot starts and brakes more gently, and it is still less exact.

The two wheels at the ends of a diagonal roll alike, except for a turn, and the gyro knows that. When one of the two encoders stops
counting while the other goes on, its cable has come off. Lodestar then counts the other one for both, and puts in little by little
what it missed until it noticed.

**Mixed-up encoder cables** are worse, because all four go on counting. If somebody plugs them into the wrong ports after Auto Tune, the
robot thinks that it moves in ways in which it does not, and runs away. So in its first inches after START it looks whether it goes where
its motors push it. If two motors have each other's encoder cables, it finds out which ones and drives on. If more is mixed up, it stops
and says so. [How that works](#when-cables-are-mixed-up)

**A SparkFun OTOS** looks at the floor and counts how far it has moved along its own two axes. To make use of that, Lodestar has to know
where on the robot the sensor sits, which way it points, and how wrong its inches and degrees are. Auto Tune sees which way it points
while the robot drives a little ahead and to the left. It sees where it sits while the robot spins, because the sensor then draws a
circle around the point the robot turns around. For the inches and the degrees it asks a person with a strip of tape and a tape
measure, because the sensor cannot know that it is a little wrong.

The sensor itself is told nothing of all that. It would forget it whenever its cable comes off for a moment. Then it begins again at
zero, in the middle of a match. To notice that, Lodestar lets it begin 200 inches away from zero in both directions, and no robot gets
from there to zero on a field. When the sensor still says that it is near zero, it has lost its power.

**Failed readings.** A loose cable or a busy hub makes a reading fail, and the FTC SDK then hands over zeros as if they had
been measured. Lodestar ignores those, and any jump that no robot could make. Meanwhile it goes by its motors. If nothing can stand in for
the odometry, the robot stops after a quarter of a second without a reading, and gives up the path after two seconds.

**A hub that fails** takes everything with it that is plugged into it. An Expansion Hub hangs on two cables: the thick one brings its
power, and the thin one its orders from the Control Hub. Lodestar can tell which of them was loose. A hub that only lost the thin one has
counted all the time, so its encoders go on where they really are. One that lost its power starts again, and counts from zero. It has also
forgotten a number that Lodestar leaves there at the start: a target for one of its motors, which nobody uses. Should a hub not keep that
number, Lodestar compares what its encoders say with how fast they turned before, and whether its motors and servos are still on.

While the hub is silent, Lodestar goes by the last orders that its motors got. It knows what those make this robot do, so it works out how
the robot rolls on and comes to a stop. If some of the drive motors don't listen, the others brake. Once the hub is back, its odometry
wheels say how far they have rolled, unless they had no power. Then Lodestar only has to guess in which order that was. And it tells every
motor and every servo again what they should do, because the hub has not heard it, or has forgotten it.

In 240 random programs we took the power from the hub of two odometry wheels, for up to 5 seconds. Half of the robots ended within 0.5
inches of their place, nine of ten within 1.5, and none of them drove into a wall because of that. Without all this, half of them ended more
than 14 inches away, and 59 hit a wall. [What mechanisms do](mechanisms.md#when-a-hub-fails) when their hub fails is on another page.

**The drive wheels stand in for a Pinpoint** or an OTOS that fails in a match, because its plug has come off or static electricity has shut
it down. From one loop to the next, the robot then goes by the encoders of its four drive motors and the hub's gyro. Auto Tune measures
beforehand how these encoders count. While the Pinpoint works, the robot looks at them every 10 inches, to see that they still count
like that. Without the Pinpoint it starts and brakes more gently, because drive wheels that push hard slip. We let the Pinpoint die in
800 random programs, and every robot finished its program. Five seconds later they were 1.1 inches off on average. Three more failures
end the same way:

- **It is dead from the beginning.** The program starts anyway, and the robot plays that match by its drive wheels.
- **It works, but says that it cannot see one of its two wheels,** because that cable has come off. The robot would think that it no longer
  moves that way, and run away.
- **An OTOS says that it cannot see the floor** for a fifth of a second. It goes by its own accelerometer then, and that is only good for
  a moment.

**An odometry wheel that jams,** or that no longer touches the floor, is worse than a dead Pinpoint, because nothing reports a failure. The
robot thinks that it has stopped, pushes harder, and only a wall stops it. But it looks the same when there really is a wall: the robot
does not move, and its drive wheels may spin. To tell the two apart, Lodestar lets a second robot drive along that only exists in numbers.
It gets the same commands, and nothing is ever in its way. Once the odometry says that the real robot moves in another way than this one,
Lodestar also looks at the encoders of the drive motors. An odometry wheel gets the blame when three things come together:

- All four drive wheels turn faster than it says.
- They turn as fast as those of the robot that nothing can hold.
- They push no harder than that takes. Wheels that spin on the floor push hard, and still do not get any faster.

From then on the drive wheels count in its place, and Lodestar makes up for what the robot has missed until then. Once the odometry wheel
has rolled along properly for 6 inches, it counts again.

We put 658 jams into the recordings of a real robot. Lodestar noticed 656 of them, half within 0.13 seconds and 3 inches. The rest is
simulation. In 1,920 random programs with a jam on the way, half of the robots knew their place to within 0.8 inches at the end, and 19 of 20
to within 4 inches. In 53 hours in which simulated drivers rammed walls, slipped and got shoved, it blamed one wheel that did nothing
wrong. The hardest case is a robot that gets stuck on top of something, with less weight on its wheels. There it was wrong 8 times out of
800.

This works for a Pinpoint, for two or three wheels plugged into the hub, and for an OTOS that counts too little. It needs the encoder cables
of all four drive motors, like everything that the drive wheels stand in for.

**A Pinpoint that comes back.** When its plug only loosens for a moment, a Pinpoint forgets which way its wheels count and where they sit.
It starts again from zero, and it calibrates its gyro while the robot is still moving. Lodestar notices that its settings are gone, and
sets it up again. Its two wheels are fine, so from then on the robot goes by these wheels and the Control Hub's gyro. Once it has stood
still for half a second, the Pinpoint's gyro has calibrated again, and the Pinpoint takes over.

And before the power is back? Then the drive wheels count. If their encoder cables are not plugged in, the robot brakes, and works out from
its motors how far it rolls. In 240 random programs the Pinpoint had no power for up to 5 seconds. Half of the robots ended within 0.6
inches of their place, nine of ten within 1.6, and none of them gave up a step. Without the cables of the drive motors it is as good, as
long as the power is back within about a second.

An OTOS has no wheels of its own. With that one, the drive wheels finish the path. If they can't, the robot stops on the way until the OTOS
has calibrated.

**A driver can go on without any odometry.** The hub's own gyro takes over, so "forward" on the stick stays the same direction on the
field. If that gyro does not answer either, the sticks count from the robot's own front. The gamepad buzzes, and the Driver
Station says what is wrong.

**A gyro that creeps.** A gyro first has to learn what standing still looks like, which takes a quarter of a second. If someone
touches the robot just then, its heading creeps for the whole match. We have seen a quarter of a degree per second on a real
robot, which is 8 degrees by the end of an autonomous. A Pinpoint even hides it, because its heading stands still as long as the
robot does. An OTOS does not. Lodestar does two things about that.

- Between INIT and START it watches the odometry wheels and the gyro. Once nobody has touched the robot for 0.6 seconds, the
  gyro of the Pinpoint or the OTOS calibrates. If all stays quiet for another half a second, the screen says READY. With two wheels and
  no Pinpoint, Lodestar watches the hub's gyro for a second instead, and learns how quickly it creeps.
- A robot cannot turn without rolling its odometry wheels. When the heading creeps although they stand still, that is the gyro's
  mistake. Lodestar measures it at every stop and leaves it out from then on. A big mistake shows within a quarter of a second,
  and for a small one it puts several short stops together. The gyro was like that on the way there as well, so when the robot
  drives on, Lodestar also takes out what the mistake did to its position and its heading. In the recording of that real robot,
  it finds the whole error at the first stop. Nothing counts as a mistake while the motors push, because a robot that they press
  into a corner may slowly turn around the one point that two odometry wheels don't notice.

With two wheels and a hub gyro that creeps by 0.3 degrees per second, the simulated robot ends 0.3 degrees off, just as with a
perfect gyro. Without all this it would be 5 degrees.

**From one program to the next.** Between autonomous and driver control no program runs, but a Pinpoint goes on counting, and so
do the encoders of a hub. When driver control starts, Lodestar first asks them how far the robot has moved since autonomous last
looked. That matters when autonomous is cut off in the middle of a drive, because the robot rolls on. In 60 simulated tries it
then knew its place to 0.3 inches, and to 0.8 inches at worst. Going by the last known place, it would be up to 10 inches and 17
degrees off.

**A wall of the field** stays where it is. A robot that lies flat against one knows how far it is from the middle of the field, and which
way it faces. So `squareUp()` drives close to the nearest wall, and then pushes straight on with a few volts. Nothing steers any more, so
the wall turns the robot until one of its sides lies on it. When the robot gets no further, it tries for a moment to turn to the left, and
then to the right. A flat wall does not let it, and half way between the two tries is the heading of the wall.

But game pieces roll to the walls. A robot that leans on a ball turns further and further when it tries, so it steps back, goes past the
ball, and looks for the wall again. Two balls are worse, because the robot can lie flat on them. So whenever something holds it more than
half a ball too early, it only believes that if it finds the same line at a second place.

In simulation, 240 different robots each tried it five times. Before that, their place was about an inch off, and their heading a degree.
All 1,200 tries worked. Afterwards the robots knew how far they were from the wall to 0.04 inches on average and 0.12 at worst, and their
heading to 0.1 and 0.4 degrees. With a ball in the way, 1,197 of 1,200 found the wall, and 3 said that they could not. Two balls next to
each other fooled 6 of 1,200. A real wall is not that exact, because fields are built to about an inch.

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
  of them, or is further off than the filter's own uncertainty allows, does not count (a Mahalanobis gate). And now and then a single picture shows
  a tag several inches from where it is. So whatever is news only counts once a second picture shows it, too.
- **The heights give away a wrong tilt.** Every sighting votes for each tilt that would put its tag at one of its heights. The
  real tilt gets the votes of all tags, and a wrong one only those of some.
- **After a hit** good sightings keep pulling the same way. The filter then trusts the wheels less until they stop, and has caught
  up within about half a second. It goes on trusting the gyro, which a hit does not disturb.
- **An autonomous knows where it starts.** If the tags say something quite different there, the filter doubts the camera first and
  works out how it would have to be turned.
- **In driver control nobody may have said where the robot is.** Then two tags tell. The odometry knows how they lie relative to
  each other, and so does the map. There is only one way to turn and move one picture so that it fits on the other, and that
  gives the position and the heading. With more tags in view, all of them have to fit. If a tag is suddenly somewhere else,
  somebody has lifted the robot, and the search starts again.

**Where does the camera sit?** Nobody has to measure that. The robot works it out while somebody drives it around, as one large puzzle with all of its
pictures at once. There are 8 unknown numbers for the camera: where it sits, how it is turned, how far off its lens is, and how late its pictures are.
Each 4 inches of the drive add 3 more: where the robot was, and which way it faced. And each place where a row of tags can hang adds another 3,
because no HIVE hangs exactly where the drawing says. Every picture ties these together. So does the odometry, which ties each part of the drive to
the one before, as firmly as it is exact.

1. **First a rough look at all ways there are:** 24 directions, 11 tilts and 5 heights, upright, upside down and on either side. For each of these
   5,280 ways, it lays the path of the odometry onto the field so that the tags come out as well as they can.
2. **Then it goes downhill from the best six,** until nothing fits better (least squares with Levenberg-Marquardt steps, where a picture that fits
   nowhere hardly counts). Meanwhile it decides when each HIVE has tipped. That is the cheapest way through a table with one line for each picture
   (Viterbi).
3. **How far off may that still be?** That shows in how quickly everything gets worse around the answer. The robot goes on collecting if it may be off
   by more than 1.3 inches or 1.5 degrees, or if a quite different answer fits nearly as well.
4. **The next answer has to agree,** and it has to know more than this one. The newest pictures have to fit by themselves, too. Only then the robot
   believes it.

It does this about once per second while tags are in view, in the background.

**Does it still sit there?** Something may hit the camera, or somebody turns it between two programs. So the robot takes the newest pictures again and
again, up to five times per second, and lays the same puzzle with these alone: once with the camera where it has found it, and once with any other
place for it. They say by themselves where the robot is, so a robot that was pushed doesn't look like a camera that was moved. How much it has turned
meanwhile, the gyro knows. If the pictures fit much better with the camera somewhere else, the robot stops using it at once. It goes back to where it
was three good looks ago, and from there on by its odometry. After three bad looks and three seconds, the camera counts as moved, and the search
begins anew.

A camera that was turned by 2 or 3 degrees doesn't show in so few pictures. But then the newer half of all pictures says something else than all of
them together. So the robot forgets them all, and the next answer replaces the one before.

## Where will I be?

A command takes time to reach the wheels, because the hub and the motors need a moment. The follower predicts the robot ahead to the
moment when its next command arrives there, with its motor model, and steers from there.

A command then works until the next one takes over. So Lodestar works out what corrects an error over that whole time. The fewer
loops a program has per second, the gentler each correction becomes. In simulation the robot stays on its path with 12 loops a
second. If it corrected as firmly there as it does with 100, it would shake.

**How late is late?** Auto Tune measures it, and the robot goes on measuring while it drives. Whenever it really gets faster or
slower, it can see if the wheels did that sooner or later than foretold. If its motors answer 50 ms later than during Auto Tune, it
knows after the first path.

A small observer also estimates pushes the model does not explain, such as a sloped floor or a dragging wheel, and cancels them.

**A reading that comes late.** The hub counts how far the odometry wheels roll, and the robot's app asks for that in every loop. The answer
takes 2 to 4 milliseconds, and when Android is busy with something else, 5 or 10 more. In the logs of a real robot, that happened almost
three times a second. Nobody knows then when in that time the hub has looked at its encoders. At 60 inches per second, 3 milliseconds are
a fifth of an inch, so the speed seems to be wrong by 15 inches per second for one loop. A robot that corrects that makes its motors jump.
So Lodestar notes how long each answer took. After a long one, it knows by how much the speed may be wrong, and believes it only that
much. Together with the way in which the wheels [brake](#what-must-each-wheel-do), this made the motors go back and forth a third less often
in simulation. A Pinpoint measures its speed by itself, so it doesn't have this problem.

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

Auto Tune fits these nine numbers, and how hard the tires can push and brake, from about 30 seconds of driving. It compares
the bend in the measured positions over a tenth of a second with what the volts did in that time. Speeds and accelerations
worked out from one reading to the next would be too noisy, and would make the robot look quicker than it is.

**Rollers.** The rollers of a mecanum wheel do not turn easily, and they turn whenever the wheel moves to the side. That is why it takes
more volts to strafe than to drive ahead. In a turn the front wheels move to one side and the back wheels to the other, so the rollers
hold the robot back then, too. Lodestar works that out for the front and the back wheels by themselves. It matters in every bend,
because a robot that drives ahead and moves only a little to the side has almost all of that friction. The recordings of the first real
robot showed us this.

**Motors have weight, too.** A part of each push only makes the motor and its wheel turn faster. A robot that turns while it drives
needs that all the time, even at a steady speed, because each of its wheels has to go now faster and now slower. Lodestar gives each
wheel that much more.

**A robot in a mirror.** Auto Tune turns each wheel alone and watches the gyro, so it finds out by itself which motors run backward.
But if the names of the left motors are exchanged with those of the right ones, everything it measures still fits together, only for a
robot that is its own mirror image. Each path would then come out mirrored, too. The difference shows when a robot drives and turns
at the same time. Its wheels have to push it into the bend, and in a mirror that push goes the wrong way. Auto Tune looks at both
bends of its test path for that. With 240 simulated robots, each with the right names and with exchanged ones, it was never wrong, and
the recordings of a real robot show the same clear difference.

**Weight on the wheels.** A wheel can only push as hard as the robot's weight presses it on the floor, and the four wheels rarely
carry the same. A robot that speeds up leans back, so its front wheels carry less. In a frame that is twisted by as little as the
thickness of a coin, the front left and back right wheels carry less than the other two, or the other way round. And the closer a
push comes to what a tire can hold, the more of it is lost to slipping. The first real robot that Lodestar drove turned by about 4
degrees at every start, and always to the same side. Two wheels that carry less do just that.

Lodestar knows what each wheel carries at the moment, and so how much of its push will arrive. It gives the wheels that carry more a
bigger share, and steers against the turn before there is one. Three numbers describe how a robot stands on its wheels. Auto Tune
measures them, and the robot goes on learning them whenever it speeds up or brakes. In simulation, robots with a twisted frame stay
closer to their paths because of this, by a tenth on the usual floor and by a quarter on a slippery one.

**Before the path.** Going backward from the end, Lodestar works out the fastest speed at every inch from which the robot can
still slow down for everything ahead. The limits are what the battery can give to the wheels and what the tires can hold, not one top
speed for the whole robot. This happens during INIT.

**Stops on the way.** Where a path turns back on itself, no speed above zero would do. Lodestar splits it there and plans each part
by itself. At such a point the robot comes to rest, turns if it has to, and drives on.

**On the path.** Each loop:

1. Find the closest point on the path.
2. Work out the acceleration to follow the bend (`speed² × curvature`), to turn with the path, and to close any error.
3. Reserve that at the wheels.
4. Ask how much is left. All limits, the voltage and the grip, are straight lines in one unknown: the acceleration along the path. The
   answer is an exact interval, found with a few multiplications.
5. Speed up or brake with that, up to the planned speed.
6. Turn it all into volts, divide by the battery voltage, and send.

So the robot is always as fast as its wheels allow, and steering never has to compete with speed. When the floor turns out to be more
slippery than that, steering comes first: the robot gets faster or slower along its path only as quickly as it can without sliding off.

**Pairs of wheels.** Four wheels can share a push in many ways. When the front wheels push a little more and the back wheels as much
less, the robot does not notice. So no wheel has a limit of its own. What counts is what every two wheels can do together. The limits in
step 4 are those of all six pairs. In step 6, the wheels that can hold more get more to do.

**Closing an error.** Close to the line, the correction is proportional. Far away, it is the highest speed from which the
robot can still stop on the line, `v = sqrt(2 a d)`. That is why big corrections do not overshoot.

**Turning on the spot, and driving straight to a place.** There is no path here, only a goal. The robot speeds up until it has to
brake. From then on it brakes just as hard as it takes to stop exactly there, `a = v² / 2d`, worked out again on every loop. If it
has to drive and turn, it splits the grip of its tires so that it is done with both at the same time. A quarter turn takes 0.6
seconds in simulation and does not go too far. At a wall there is no room for the corners of a robot that turns. If it knows how large it
is, it moves away from the wall while it turns, by as much as they need.

**Braking.** A motor driver in a REV hub does not brake a wheel that gets a little power in the direction it is turning
already. The wheel just coasts. Only zero power and reverse power brake it. When a wheel needs less braking than zero power
gives, Lodestar takes turns between coasting and braking from loop to loop, so that the average is right. It begins with braking,
because a robot that brakes too late goes too far. Only the tiny corrections of every loop wait until they add up to something that is
worth a brake. At full speed, a brake is almost as much as the tires can hold, so the motors would twitch all the time. The model of the
robot knows all this too.

**The battery.** Its voltage drops by a volt or two whenever the robot speeds up, and comes back right after. Reading it takes 2 to
3 milliseconds, a quarter of a fast loop. So Lodestar reads it five times a second. In between it works the voltage out from what
all motors are told to do, and it learns how far this battery drops. That also shows how old it is: a good battery has about 0.1 ohms
inside, together with its wires, and an old one twice as many. [The page after a run](runs.md#what-it-finds) says how many yours has.

**Stopping.** The motors go off as soon as the robot would roll to a stop within 0.04 inches of the right place. They come back on
only if it rests more than 0.12 inches away, or something pushes it. That is why it stands still and quiet at the end.

**Tall robots tip.** A robot with its weight high or far back lifts its wheels before its tires slip. In its fast runs, Auto Tune
watches the gyro inside the Control Hub. When the robot leans more than 3 degrees, it sets the robot back down, and repeats the
run with a third less push until all the wheels stay on the floor. From then on, the push along each axis of the robot is one
more limit in step 4, and the planned speeds use 70% of it. The rest is kept for corrections. Friction helps a robot to brake, and that
counts, too.

**Something in the way.** A path can run an inch too close to a wall. A robot that pushes against the wall with all its strength
rubs along it so hard that it gets stuck. So it only leans on the wall, with 15% of its strength, and uses the rest to slide along.
It pushes the way it really slides, even where its path still leads into the wall. If it does not get closer to its goal for a
second, it gives up that drive, and the autonomous goes on. At the end of a path it has 0.6 seconds to get exact, and more only
while it still gets closer.

**Leaving a wall.** A wall holds the robot exactly as hard as the robot pushes. To the observer that looks like something that pushes the
robot away. But a wall lets go in the instant in which the robot does. So Lodestar counts on what holds the robot only as long as it
pushes against it, and drives away as quickly as if it had never been there.

**A wall, or no grip?** Wheels that slip look much like a wall at first. The robot pushes, and nothing happens. So after a moment of
that, it pushes with less than half its strength for 0.15 seconds. Wheels that slipped hold again then, and the robot moves. Only when
it still does not, something is in the way. While Auto Tune measures a robot that it does not know yet, it looks for neither.

**Pushed away.** A robot that was pushed off its path comes back with 40% of its strength. With the rest it goes on along the path,
so the push costs little time.

**Floors differ.** How quickly the robot speeds up, brakes and drives its bends shows how much grip a floor has. Lodestar follows 13
imaginary robots at the same time, each on another floor, from very slippery to the one where the robot was tuned. For each of them it
works out what every wheel does. The one that moves most like the real robot tells how much grip this floor has. When the robot takes
off, that takes about a tenth of a second, so it knows the floor long before it has to brake. On a slippery floor it plans with less,
brakes earlier and corrects more gently. With a third of the usual grip, 336 simulated drives of 70 inches ended in the right place, and
none went more than half an inch too far. If those robots did not know the floor, they would slide 7 inches past the end on average.

A robot that pushes into a wall, slides along one or bounces off it does not gain speed as it should, either. So while something may be
in its way, it learns nothing about the floor.

**Shaking.** A robot that corrects itself more firmly than it can react does too much, has to go back, does too much again, and so
it shakes. Lodestar knows its delay and corrects as firmly as that allows. For everything else, such as a loose odometry wheel, it
watches its own motors. When they go back and forth with more than half their strength, six times in a row and more than three times
a second, it corrects a fifth more gently, and again while that goes on. After about half a minute without shaking it is back to
normal.

**In driver control.** The controller that keeps the robot on its paths also drives for the driver. Only here the sticks say how fast to
go, and nothing says where to be. It knows what each wheel needs for that, and corrects whatever goes beside the direction of the stick.
So the robot goes where the stick points, equally fast in every direction, whichever way it faces. When the driver lets go, it brakes
until it stands. And while it aims at a point, it knows how quickly it is driving past it, and turns with it.

What if the robot does not do what the sticks say, because something is in its way or an odometry wheel is stuck? Then it goes less and
less by what it measures, until the sticks only say how many volts the motors get. So no sensor can take the robot away from its driver.

**A drive motor that does nothing,** because its power cable has come off, a set screw is loose or it has burned out. A robot can still go
everywhere on three wheels. But each of them has to do something else than before, or the robot turns and drifts. So Lodestar has to know
which one is missing. Each motor pushes the robot in its own way: ahead or back, to one side, and around. So Lodestar lets five robots
drive along that only exist in numbers. One of them has all its motors, and the other four each lack another one. Once one of these four
foretells the speed better than the first, that motor is a suspect, and Lodestar asks the hub how much current it draws. A motor that
should draw half an amp or more and draws nothing, twice, is dead. Such a question takes a third of a loop, so the robot only asks when it
suspects something. In a healthy one that happens a few times a minute at most.

A wheel that hangs in the air draws no current, either. A tall robot can push against a wall so hard that it tips. But then two of its
wheels hang in the air, and a dead motor is alone. So Lodestar also asks the motors next to it before it believes anything.

**On three wheels.** Four wheels can share a push in many ways, and three in only one. There is one diagonal that does not need the dead
wheel, and that way the robot is as strong as before. All other ways, two wheels do the work of four, so it speeds up about half as hard.
Lodestar plans the rest of the path anew with that, so that it brakes early enough. The wheel without a motor still gets a little power.
Once its plug sits tight again, that motor draws current, and from then on it counts again, mostly within 0.2 seconds.

All this is simulation so far. In 480 random programs a motor died on the way. Half of the robots noticed it within half a second, and nine
of ten within 1.1 seconds. All of them together gave up 31 steps of their programs, against 177 with the version before. In 60 hours in
which simulated drivers rammed walls, slipped and got shoved, it took three good motors for dead: two for a moment, and one as long as
the robot leaned on a wall. It needs no other cables than the ones that are there anyway, and works with every kind of odometry. But it
needs the numbers of your robot, so it only begins after Auto Tune, which tests each motor by itself.

### Which motor sits at which wheel?

A robot with odometry wheels finds that out in [Auto Tune](tuning.md#if-the-motor-names-are-in-another-order), whatever the names in `Robot.java` say.
It turns one wheel at a time. If it pushes the robot around to the left, a wheel on the right side also pushes it ahead a little, and one on the left
side pulls it back. A wheel at the front pushes it to its left, and one at the back to its right. The two odometry wheels see that. So Lodestar
knows which two motors belong to the same side, and which two to the same end.

What it can't see is which side is the left one, and which end is the front one. That leaves four orders. It takes the one that changes the fewest
names, drives 6 inches, and asks you which way it went, first ahead and then to the side. After that there is only one order left. We gave 192
simulated robots their names in all 24 orders. 184 of them drove as they should. The other 8 had the one order that nobody but you can notice,
and took their back for their front.

### When cables are mixed up

**The motors.** Somebody repairs the robot, and afterwards two of its drive motors have each other's cables. Such a robot still
turns as it should, because all four motors usually spin the same way for that. But when it should drive ahead, it slides to one side, goes
back, or stands still while its wheels push against each other. To the robot that looks as if something had pushed it off its path. It
corrects that, the correction goes the wrong way, too, and so it runs away.

There are 24 ways to plug in four motors. So Lodestar lets 24 more robots drive along that only exist in numbers, one for each of them. All
get the same commands as the real robot. Those that soon move in another way than the real one are out, and once only the one with the right
cables is left, the check is over. That takes about two seconds of driving. When a loop takes much longer than the others, nobody knows
exactly when the motors heard what to do, so then it begins to compare them anew.

If the real robot moves like one of the others instead, it stops and tries its wheels. The front wheels push ahead and the back wheels push
back, for an eighth of a second, and then the other way round. With the right cables, a robot does not move from that. With others it
moves a little, and which way it goes tells how they are plugged in. If that is not clear yet, a few other pushes follow: ahead, to the
left, or around. After about a second the robot knows which motor turns which wheel, goes by that, and drives on. The Driver Station names
the motors. The next program knows it from the start, and notices when somebody has put the cables back.

**Or is it the odometry?** If the two odometry wheels have each other's cables, or one of them counts backward since a repair, the robot also
sees itself go somewhere else than it should. Then it must not believe in other motor cables, or it would drive a perfect mirror image of its
path. The first push tells the two apart, because a robot with the right motor cables does not move from that, whatever its odometry wheels
count. So more robots drive along that have a wrong odometry, one for each mistake that is easy to make. If one of these is right, the real
robot can't see where it goes. It stops, says which odometry wheel to look at, and from then on only follows the sticks. An odometry wheel
that does not roll at all from the start is found in the same way, even without the encoder cables of the drive motors.

In simulation, 2,300 robots drove the loop of Test Path with mixed-up cables, 100 for each of the 23 ways to mix them up. 2,259 found out how
they were plugged in, half of them within 1.2 seconds and nine of ten within 1.8. Half of these strayed less than 1.9 inches from their path
meanwhile, the worst one 10.2, and all of them ended within 0.4 inches of the right place. The other 41 could not find out what was wrong,
so they stopped and said that.

With the right cables, no robot ever believed in other ones, in 8,400 random programs and drives. Many of those had walls, shoves, slippery
floors, dead motors or jammed wheels. But a robot that something holds may stop once and try its wheels, for example on a stand. In 24
recordings of a real robot, the check never suspected anything, and it was over after 13 to 15 inches.

In driver control, other robots push yours all the time. So there it looks for longer before it suspects anything, it tries its wheels only once,
and never while it only holds its place. After an autonomous with a few curves, the check is over before the match goes on. Without one, and with
three other robots that drove around everywhere, 12 of 400 simulated robots stopped for that second once.

**Without odometry wheels** the robot has nothing but the encoders of its drive motors, and their cables may be mixed up, too. So robots
with mixed-up encoder cables drive along as well. To tell all of them apart, the real one looks at something else: wherever a robot goes,
its two front wheels together roll as far as its two back wheels together. If they don't, some encoders count the wrong wheels. The rest is
the same. If the robot goes like one of the others, it stops, tries its wheels, and goes by the cables as they really are. It also corrects
where it is, because it has counted the wrong wheels until then.

That works if two motors have each other's encoder cables, or each other's power cables. In 5,760 simulated drives with 240 different
robots, 5,683 found out which ones, 67 stopped and said that something is wrong, and 10 went somewhere else without a word. Half of those
that found out strayed less than 1.7 inches from their path meanwhile.

But if two motors have changed places with both of their cables, nothing on such a robot can tell which two. It can't see which side is its
front. If its two left motors have changed places, it does just the same as if the two right ones had, only turned around. So it doesn't
guess. It stops, names both pairs, and from then on only follows the sticks. It does the same if more is mixed up. And sometimes it does
not even notice that: it drives a mirror image of its path, and to its encoders both look alike. It noticed it in 2,432 of 2,880 simulated
drives. So let it drive Test Path once after a repair, and see whether it goes where it should.

All this only happens after START, so nothing moves before that. A robot that is not tuned, or that has `noCableCheck()` in its
`Robot.java`, never does it. Without odometry wheels, such a robot only stops when its encoders don't count the way its motors push.

## How does it find its own way?

[`findWayTo(...)`](paths.md#let-the-robot-find-its-own-way) has to answer three questions: where along, how close to the corners, and how should the
robot face meanwhile?

**A rope.** Where the robot stays half of its own diagonal and 2 inches away from everything, it can turn any way that it likes. So imagine a round
post around each corner of the HIVE and of each FLOWER, just that thick. Now lay a rope from the robot to its goal, and pull it tight. That is the
shortest way: straight lines that touch the posts, and arcs around them. All the straight lines between the posts are worked out once, during INIT.
When the robot has to go somewhere, only those from the robot and from its goal join them. Then Lodestar looks for the shortest rope of them all.

**Exactly ahead is the quickest.** A mecanum robot is fastest when it drives exactly ahead, back or to a side. A few degrees off, its rollers have to
turn as well. A robot that does 58 inches per second ahead only does 51 when it faces 5 degrees beside its way. Turning costs volts, too. So Lodestar
cuts the rope into stages of 5 inches. At the end of each, the robot could face one of many ways, and for each of these Lodestar works out how soon
the robot can be there, whichever way it faced one stage before. At the goal it looks back at how the quickest of all these robots has turned. This
method is called dynamic programming.

**Closer to the corners.** A robot that passes a corner with one of its flat sides doesn't need room for its own corners. So Lodestar pulls the rope
closer to such a post, until 3 inches of room are left, and works out everything once more, three times altogether. With 2 inches it would arrive a
hundredth of a second sooner, but the robot may be an inch or two off, and others may push it. If it has to turn by more than 120 degrees, it tries
that both ways around. At the end it goes along each of these ways inch by inch, with the real outline of the robot, and takes the quickest one on
which nothing comes too close.

How good is that? For 40 ways around corners we let a search try 24,000 random changes to each way, for several seconds. It ended up only 1% quicker
on average than what Lodestar finds in half a millisecond on the same computer. For 8 of them it found nothing better, and in the worst case
something 11% quicker.

**Through underneath the HIVE.** Its frame has two sides, with 45 inches between them, and hangs higher than any legal robot. So on the map,
each side is a thing of its own. Its legs lean inward, so the taller a robot is, the closer it gets to them. That is why the map uses the place
where the legs are at a height of 29 inches, the most that FIRST allows. From one launch side to the other, the robot needs 2.6 seconds on
average, instead of 2.9 around the frame.

**While it looks for a way,** the robot must not drive on blindly. A Control Hub should need about 0.03 seconds for one, or two to three loops, and
about 0.1 for a way over four balls. That is an estimate, from how long the first real robot took to plan its paths. Meanwhile a
[second thread](#what-if-your-code-takes-its-time) runs the robot's loops. If a driver has moved the robot until now, it brakes. If it is on another
path, it goes on along that one, and in 0.1 seconds that can be 5 inches. So a new way doesn't begin where the robot is when it starts to think. It
begins where the robot will be when the way is ready, and the piece of the old way up to there belongs to it. If that took longer than ever before,
and the robot is an inch beside its new way by then, it thinks once more. The very first time takes much longer, so the robot
[practices](#why-is-it-quick-from-the-first-loop) that, too.

**Where there is little room.** If there is no way with 2 inches of room, it looks for one with less. A robot that stands at a wall can't turn there,
so it first drives away from the wall. And between two things that stand close together it may only fit if it faces just right. It takes such a gap
only if any other way is much longer, and if it knows exactly where the two things stand.

**The last inch.** Where the robot will come closer than an inch to something, it slows down before it gets there, down to 4 inches per second where
no room is left at all. For that it looks 14 inches ahead along its way. If another robot has just pushed it 2 inches to the side, it counts on
staying as far beside its way. So it also slows down when somebody pushes it toward the HIVE. But only what comes closer counts: beside a thing that
it already stands at, it goes on as usual. Otherwise anybody could hold it at the HIVE by leaning against it. In 192 simulated matches among three
other robots, it touched the HIVE or a FLOWER 13 times, at 11 inches per second on average. Without this and with 2 inches of room, that was 28
times, at 18 inches per second.

**On the way.** A robot at full speed needs 10 inches to stop, so its way first goes on in the same direction and then bends. When something pushes
the robot more than 6 inches off its way, it finds a new one. And when it pushes for half a second without getting any further, there has to be
something that is not on its map. It takes that for a round thing as thick as a robot, right in front of it, and finds a way around it. We put such a
thing in the way of 738 simulated drives. 737 of them arrived, after 6.4 instead of 2.6 seconds. If they know about it before, they need 3.6. And if
the program names it with `avoid(...)` while they drive, they don't touch it.

In 3,200 more drives between random places, half of them begun while the robot was driving somewhere else, all robots arrived. They were a quarter
of an inch off on average. One of them touched something on its way, by 0.3 inches.

**One of several places.** Some places are as good as others. For example, the robot can launch from anywhere around the opening of the HIVE, as long
as it is just as far away and points at it. So it works out how long it would take to each of these places, and drives to the one where it is
soonest. If another robot gets in its way, it asks again. But it only changes over if that saves 0.3 seconds or more. Otherwise it might turn back
and forth between two of them.

**In safe mode** it also looks out for other robots. A webcam that sees the floor finds things that stand on it and are taller than a ball. In the
picture, that is where the floor ends. The robot tries which way a square robot would have to be turned to end the floor just there. So it knows about
where the middle of the other one is, even if only a corner of it is in the picture. Then it follows each of them from picture to picture. One that
has stood still for a while is parked, and will still be there later. The robot remembers it for 15 seconds without seeing it, and one that drives
only for 2.

Two robots side by side are harder. Close in front of them, the picture shows one wide thing without an end. So it only tells how far away they are.
For the rest, the robot goes by what it has seen before. Once it knows well where one of them stands, anything more than 8 inches beside that is
another one.

**What is floor, and what isn't?** Tiles are gray, but so are many robots. What tells them apart is that tiles are smooth, and a robot with its wires,
holes and screws isn't. At INIT, the robot learns how bright the floor in front of it is, and which color the light in that hall gives it. From there,
it goes up the picture for as long as everything is smooth and looks like that. During the match it goes along with the light. Seams and tape are too
low for a robot, and so are balls, which it knows by their bright colors. We tried this with 15 photos and video pictures of real fields. Where a
robot stands in them, it finds the end of the floor in 94 of 100 places. Before, when it only went by the color, it was 57.

**Not all that stands on the floor is a robot.** The picture shows the walls, the FLOWERs and the HIVE's frame, too, and the legs of that frame hang
over the floor. The robot knows where all of them stand and which way they lean, so it leaves out what can be one of them. The walls even help it.
Where they begin in the picture depends on how the camera is tilted, and nobody measures that to half a degree. So after START, it tries which tilt
would put the walls just where the floor ends, and adds that up from picture to picture. If the walls are clear, it goes by the black rail at their
bottom. In simulation, a camera that points 2 degrees beside what `Robot.java` says puts a robot that is 5 feet away 13 inches off at first. After 2
seconds of driving it is 4 inches, and after 8 seconds 1.5.

It also remembers which parts of the floor it has seen empty, and when. In every loop it asks itself: if I brake now, do I still stop in front of
everything? As long as the answer is yes, it drives at full speed over floor that it has seen in the last 3 seconds. What it saw up to 8 seconds ago
is probably still empty, so it goes there at 30 inches per second. But where it hasn't looked for longer, or where another robot may have driven to
since then, somebody could stand. So it points the camera there and looks before it goes on.

Each time that it stops to look costs about half a second. So it mostly looks on the way: it turns so that the camera points at the place where it
will be 40 inches later, also around a corner. If it still can't see the floor right in front of it, it creeps, and beside its way it passes such
places at 40 inches per second at most.

**Around them, or wait?** Most robots drive on soon. So if somebody is in the way, the robot takes a way around them at once only if that costs less
than a second more. The longer they have stood there, the longer that way may be. While it waits, it also looks now and then whether those who block
the other ways are still there. If it has stopped where it has no room to turn, it goes back a few inches for that.
[What safe mode is worth](teleport.md#safe-or-aggressive)

## How does it find balls?

The driver only [holds a button](teleport.md#picking-up-balls). So the robot has to answer four questions by itself.

**What is a ball in the picture?** The webcam that looks out for other robots also sees the balls. Yellow, red and blue look different in every hall.
In warm light even the gray floor looks yellow. But the robot has learned from the floor which color the light has, and a yellow ball has much less
blue in it than that floor, in any light. A wall, a sign on a robot or a line of tape can have the same color. So a ball also has to be round, and
just as large as one on the floor would be at that place in the picture. Far away, one pixel of that is several inches of the floor. So the robot
takes the middle of all pixels that belong to a ball, which says more than any single one. In 400 painted pictures of a field, it found 98 of 100
clearly visible balls up to 5 feet away, and at 5 feet their places were off by half an inch on average. In dark pictures from a Limelight on a real
field, it found 15 of 16 clearly visible ones, but only 1 of 28 that were far away or half hidden.

**Which ones are still there?** The robot remembers a ball for 15 seconds without seeing it, and one that rolls for 3. Does it lie still, or does it
roll? One picture can't tell. So the robot has two guesses for each ball, and goes by the one that fits the pictures better. It also knows that a
rolling ball gets slower and slower, and that it bounces off a wall. So it drives to where the ball will stop, and waits in front of that place if it
is too early. From far away, a camera can't see exactly where a ball is. So such a look doesn't change what the robot has seen from nearby before.
When it pushes a ball away with its frame, it forgets it until a picture shows it again. When its intake has gone over a ball, that one counts as
inside. If it still lies there afterwards, it doesn't count. And one that shows up right behind the others of a row is a new one: until now, they
have hidden it.

**In which order?** The robot has to go straight over each ball with its intake in front, and it tries 16 directions for each of the nearest 12. Some
of them end in a wall, or take a ball along that it may not have. What is left are short pieces of a way, and now it strings them together, one ball
after the other. If the next one lies in front of its intake anyway, it just goes straight on. It keeps away from balls that only the end of its
intake would touch, because nobody knows whether these get in. There are far too many orders to try them all. So after each ball it goes on only with
the quickest few of these unfinished ways. In the end it puts the best three together for real, around everything on the field, and takes the quickest
one. How long it would take from the last ball to the launch place counts, too, and how far it would have to turn for that.
A ball that costs more than 3 seconds stays where it is, unless there is no other one. While the robot drives, it looks for a better way every
0.4 seconds. And in every loop it counts the balls that lie along its way. If one more has shown up there, it stops in front of the fifth.

**How far past a ball?** The camera can't see the last foot in front of the robot, and the place that it remembers for a ball is off by an inch or so.
Many intakes only get hold of a ball when that touches a roller behind the front edge of the robot. So the robot goes on until this edge is 1.5 inches
past the ball, or as far as a wall lets it. Until then it neither stops nor turns to the next one. In our simulations, that brought 6 more balls into
the HIVE in each match.

**Where to look?** It remembers when a camera has looked at each part of the floor. The longer ago that was, the more likely is a ball there by now.
When it knows of no ball, it goes to the place from which it sees the most of such floor for the time that it takes to get there. Often it only has
to turn.

## When does it have to go home?

In the last 30 seconds of a match, the robot works out ten times a second how long a way would take: home, to its launch place, or home from there. It
plans them just like ways that it really drives, around everything on the field.

**How long does it really take?** Others get in the way, and the robot stops to look. So each way takes longer than planned, and in some matches much
longer than in others. After each trip to its launch place, the robot compares the two times, and counts on the same for the last one. How long it
needs to launch a ball, it also knows by then.

**What now?** As long as there is time to fetch one more ball, to launch it and to drive home, it collects. After that it launches what it has, and
parks with a second to spare. Has somebody held it up, so that there is no time for both? Three balls or more bring more points than parking, and
fewer don't. If it can't be home in time any more, it launches as many as it still can.

## Mechanisms

**One model for all of them.** A motor that turns makes volts by itself, against the ones that it gets. What is left pushes. The gears
lose a part of that, gravity and friction take theirs, and the rest makes the mechanism faster. Lodestar measures these numbers for
every lift, arm, turret and flywheel, and also how late each motor reacts. For that the tuner records some moves, cuts them into short
pieces and lets the model repeat each of them. It changes the numbers until the model is where the encoder was, at every reading. For an
arm it also finds out where the weight sits, because gravity pulls hardest when the weight is level.

**A plan that begins now.** On every loop, a plan says where a lift, an arm or a turret should be at the moment in which this loop's power
reaches the motor. It speeds up as hard as the motor can at that speed, with the battery and the gravity of that moment, or as hard as
your limits allow. And it slows down in time. It always goes on from what the mechanism does right now. So it doesn't matter if the goal
changes on the way, or if a driver lets go of the stick. A turret that follows something moves along with it instead of running after it.

**What the plan does not know,** a spring and a damper correct. How firm they are follows from the weight and the delay: as firm as
possible without shaking. Like the drive, they correct more gently when the loops of a program are slow.

**Motors coast.** A hub lets go of a motor that turns faster than its power would make it. So a heavy lift on its way down, and a turret
that slows down, take turns between coasting and braking. Otherwise the lift would drop, and the turret would swing past its goal. Close
to its speed, a flywheel may coast. When it needs a much lower speed, it brakes.

**A load, a push or an obstacle.** When a lift moves slower than its volts should make it, something holds it back. Within a tenth of a
second Lodestar knows how many volts that takes, and adds them. So a lift with game pieces in it moves like an empty one. But when it
does not move at all, although it gets all that the battery can give, something is in its way. Then the plan waits there, and goes on
gently from that place when the way is free.

**When was that?** A hub needs 2 or 3 milliseconds to answer, and now and then 10 more. In a single millisecond, a launcher
at 3000 RPM turns more than one tick of its encoder. So a reading counts for the moment in which the hub looked, and volts count
from the moment they were sent. A flywheel, lift, arm or turret leaves out a reading that took much longer than usual, because
nobody knows when in that time the hub looked. The model fills in for it.

**How fast is a flywheel?** One reading of its encoder says little, because it can be a tick too early or too late. So a Kalman filter
follows the model of the motor. It knows how far off the model can be by now, and believes each reading as much as it deserves. That
way it finds the speed of the wheel, how heavy it is, and how many volts a warm motor costs. When a ball goes through the wheel, the
readings no longer fit the model. From then on it only believes the newest ones, until it knows the speed again.

**Not tuned yet.** Somebody has written down how many ticks make a degree, and nothing else. How fast can this arm go? The kind of motor
in the robot configuration tells that only if the encoder is the motor's own. One on the arm's axle may count 50 times as many ticks, and a
hub can't see which of them is plugged in. So the very first move begins with a steady push that takes about a tenth of a second.
Lodestar compares how the encoder counts during that push with 96 arms that only exist in numbers, each a little lighter or heavier,
quicker or slower than the next one. Those that count the same way tell how fast the real one can go.

Such a short push can't tell everything. A slow arm with a fine encoder looks almost like a quick one with the motor's own encoder. So 13
imaginary arms, each with another top speed, go on moving next to the real one. All of them get the same volts and the same readings, and
each has to say in advance what the next reading will be. The one that is off the least is right. That is mostly clear after one or two
moves, and until then the arm goes by the best one. A launcher does the same with 30 imaginary wheels while it speeds up for the first time.

How heavy an arm is, it finds out while it moves, by comparing how hard it was pushed with how much faster that made it. Tuning
measures all of this, and friction, too. That makes the first moves quicker and more exact.

In 240 random programs, lifts that nobody had tuned had a REV Through Bore Encoder on the axle of their spool. Version 0.19.1 went by the
kind of motor. 100 of these lifts ran into one of their ends, and 58 never got to a goal. Now none of them does either.

**Continuous servos** are motors with electronics of their own. A hub hears neither how fast they turn nor how much current each of them takes, and it
tells them only 50 times a second how fast to turn. Two things are different for each kind, and hardly anybody says so:

- They have their full speed long before the end of the range of these orders. The data sheets of goBILDA and Axon say two thirds and half of it.
- Their electronics may brake a sinking load, or let it roll, as a hub does with a motor.

So the tuning measures both. It looks how fast the servo gets with smaller and with larger orders, and compares its test runs with both ways to brake.

In simulation, 540 arms, lifts and turrets on continuous servos tuned themselves that way. The full speed that this found was 1% off on average, and
never more than 4%. It has not been tried on a real servo yet.

**Normal servos** go where they are told, as fast as they can. So they are told where the plan is, 50 times a second. That way they start and stop
gently, and several of them stay together.

**An encoder with a voltage** can't count from zero again, and it can't miss ticks. But its voltage always trembles a little, and it
jumps where a turn begins. So Lodestar works out how far it can have turned since the last loop, and believes a jump only if the next readings say
the same. Then its cable is loose, and the arm stops until it is where it can be again.

**A cable that comes off.** The encoder stands still, although the motor pushes. Has something blocked the lift, or has its encoder come
off? The current of the motor tells. A blocked motor draws a lot, one that turns draws little, and one without power draws nothing.
To ask for it takes as long as a third of a loop, so Lodestar only asks when ticks are missing. A mechanism without its encoder goes on by
the model alone, and Lodestar keeps track of how far off that can be by now.

A hub can't say how much current a single servo takes. So when a mechanism on continuous servos stands still, Lodestar pushes it back for 0.15
seconds. If the encoder shows that, something is in the way. Otherwise its cable is off, or the servo has no power.

When several motors turn the same axle, nobody would notice that one of them has lost its cable. The others move the lift without it, only
slower. So while all of them push hard, Lodestar asks each of them for its current now and then. One that draws next to nothing gets no
power.

**A hub without power.** The motor of a lift then gets nothing, and nobody counts how far the lift drops. Once the hub is back, its encoder
begins at zero, wherever the lift is. But how fast it was before and how fast it is now says a lot about the way in between, together with
its weight and its friction. Lodestar has learned these two while the lift moved: weight takes more volts on the way up than on the way
down, and friction takes the same both ways. So it lets 105 lifts drop that only exist in numbers, each a little heavier or lighter,
smoother or stiffer. It believes those most that are now as fast as the hub says. The further these are apart, the less sure it is, and
the slower the lift comes close to its ends. Once it rests at the lower one, it knows its place exactly again.

In 240 random programs with a power cut of up to 5 seconds, half of the tuned lifts knew their place to within 0.2% of their range, and
nine of ten to within 1.1%. For arms it was 0.9% and 2.7%.

## Why is it quick from the first loop?

Android translates code for the robot's processor only after it has run thousands of times. Until then, the same code takes two to three
times as long. The very first time takes longest, because the app has to load the code, and with FTC Blocks and OnBot Java it also checks all of
it. And a robot is switched on right before its match, so everything that its autonomous does is new to Android.

That is why Lodestar practices, as soon as the robot is switched on.

- **A simulated robot drives in the background,** with the same code as the real one: 200 programs of about a second each, with paths,
  turns, a driver's sticks, a lift and a launcher. They are so short because most of the new things happen right after START. This robot has
  a world of its own, so it never touches a real motor, and nothing that it does is kept. It only gets the time that nothing else needs. It
  stops when you press START, for any program, and goes on after STOP.
- **The real robot tells its drive motors to stay off,** on every loop between INIT and START. They are off already, so nothing moves. But the
  way from your code to a motor leads through a lot of FIRST's code, and that has to get quicker, too.
- **An autonomous waits for the first of these programs.** Until that is over, the app stops again and again to load something, and a robot that
  drives meanwhile gets far off its path. So right after the robot has been switched on, the Driver Station may say WAIT for a few seconds
  more. If you press START anyway, the robot begins to drive a moment later, after 5 seconds at most. A driver never has to wait.

On a computer with the Android version of a Control Hub, a whole autonomous ran with FIRST's own code and make-believe hubs. In its first half
second, everything besides waiting for the hubs took 1.4 milliseconds in each loop, and 0.9 with 20 seconds of practice. With a lift and a
launcher it was 1.8 and 1.3. A Control Hub is several times slower, so it should save several times as much there. Nobody has measured that on
a robot yet.

## What if your code takes its time?

A robot at full speed is 2 feet further after half a second. So when nobody steers it for so long, for example because a program sleeps, it
leaves its path or hits something.

With Lodestar, a second thread watches the first. When the program has not run a loop for 0.02 seconds, this thread runs the robot's loops: it
reads the sensors, follows the path and moves the mechanisms. The program can sleep anywhere for that, in an OpMode of your own, in a command
or in a mechanism.

- **The two never work at the same time.** When your code goes on, it first waits for the end of the loop that is running, a few milliseconds
  at most. Then it reads the sensors again, because everything has moved on.
- **No command begins or ends meanwhile.** Commands are your code, and that may be in the middle of something. So the robot stays on its path and
  holds the end of it, but the next step has to wait.
- **A driver's robot stops after 0.3 seconds,** because the sticks were looked at that long ago.
- **STOP and errors switch everything off,** even while your code still sleeps.

In the simulator, 240 random autonomous programs slept twice a second, for up to a second each time. Their robots stayed as close to their paths
as those of programs that never sleep.

## Why can't the robot move in a dry run?

In a [dry run](dashboard.md#dry-run), a program of the robot drives a simulated one. Two locks keep the real one still, and each would be
enough alone.

- **The program gets nothing real that could move.** FIRST's app gives every program a list of all devices, `hardwareMap`. Before the program's
  first line runs, Lodestar puts another list in its place. Its motors, servos and gyro are only pretended.
- **FIRST's app holds everything back.** It has a switch for the time between two programs. As long as it is on, no command that could move something
  gets to a hub. Lodestar leaves it on for the whole dry run, in case the program still has a motor from an earlier one. The next INIT turns it off.

And a match must never begin with a simulated robot. So a dry run is for one INIT of one program, and only the page can ask for it. If FIRST's app
gets to that only much later, somebody may have pressed INIT at the robot meanwhile. Then the program stops right away, and the Driver Station
says why. Many teams keep their motors in `static` variables, so the next program could still have the pretended ones. That does no harm: once the
dry run is over, each of them passes everything on to the real one.

The simulated robot is made from the numbers that Auto Tune has measured: how quickly each motor speeds it up, how the battery sags, where its weight
sits. On 300 paths, such a robot took as long as the one that had been tuned, to within 3% on nine paths out of ten. Both were simulated. Nobody
has compared a real one yet.

## How does it know what went wrong?

The robot writes down more than 40 numbers on every loop. After the run, the [page of the runs](runs.md) looks for things that a healthy
robot does not do.

- **A hit.** No motor can change the speed of a robot by 22 inches per second within a twentieth of a second. Something else did.
- **Shaking.** The robot swings, and its motors swing at the same rate. If only the robot swings, it is rocking or driving a curve.
- **A weak drive wheel.** This one still pushes, but less than the others. All four wheels move the robot together. Which one does less? A
  least-squares fit finds how hard each one pushed, from the power that each got and how the robot gained speed with it. If two wheels
  across from each other push less, the frame is twisted.
- **Slow loops.** Each loop is timed in parts, so the page can name the part that took long, and the command that ran then.
- **One trouble explains another.** After a hit, the robot is off its path and arrives late. Then the page only tells you about the
  hit.

## How can a page change my code?

The path maker reads your Java file as text, much as a compiler does. It follows constants, helper methods and `alliance.path(...)`,
and builds each path with the same code the robot uses. For every number it also remembers where in the text it is written. Dragging
a point replaces those few characters and nothing else. The times come from the same plan the robot drives by.

With OnBot Java, the files are on the robot. There the page writes into the same file that OnBot Java has open, and asks FIRST's app to build
everything, just as its own button does. The new file is complete on the robot's disk before it takes the place of the old one, so nothing
is lost if somebody turns the robot off right then. The page saves nothing if the file has changed since it was opened.

## Where to look in the code

| File | What is in it |
|---|---|
| `control/PathFollower.java` | The loop above |
| `control/WheelSolver.java` | The exact interval |
| `control/SpeedPlan.java` | The backward pass |
| `path/PathBuilder.java` | Rounded corners, and stops where a path turns back |
| `plan/WayFinder.java`, `Net.java`, `Rope.java`, `Turning.java` | The robot finds its own way |
| `control/MotionObserver.java`, `AxisFilter.java`, `RockFinder.java` | Prediction, disturbances and rocking |
| `control/MotorDriver.java`, `BatteryModel.java` | What a hub motor and the battery really do |
| `control/WheelLoads.java`, `LoadFinder.java` | How much weight each wheel carries, and how late the wheels react |
| `control/FloorFinder.java`, `BounceFinder.java` | How much grip the floor has |
| `control/ShakeFinder.java` | When the robot shakes |
| `control/MotorFinder.java`, `tuning/MotorCheck.java` | A drive motor that does nothing, in a match and during Auto Tune |
| `localization/PoseEstimator.java` | The Kalman filter for the position |
| `localization/CameraFinder.java`, `MountSearch.java` | Where a camera sits, found out from the tags that it has seen |
| `localization/WheelOdometry.java`, `HeadingFilter.java` | Two or three wheels, and one of them failing |
| `localization/DriveWheelOdometry.java`, `CableCheck.java` | Robots without odometry wheels, and encoder cables that come off or are mixed up |
| `localization/StandIn.java` | The drive wheels stand in when the Pinpoint fails |
| `localization/RollCheck.java`, `control/FreeRobot.java` | An odometry wheel that jams or leaves the floor |
| `localization/SafeOdometry.java`, `JumpCheck.java` | Failed readings |
| `localization/ReadyCheck.java`, `SteadyGyro.java` | A gyro that creeps |
| `ftc/PinpointOdometry.java`, `localization/OtosOdometry.java` | The Pinpoint and the OTOS, and what happens when they lose their power |
| `localization/OwnWheels.java` | Goes by the wheels of a Pinpoint until its gyro has calibrated again |
| `localization/SpareGyro.java` | The hub's gyro, for when the odometry fails |
| `hardware/Hub.java`, `Told.java` | When the encoders were read, and hubs that lose their cable or their power |
| `hardware/EncodedMotor.java`, `ServoMotor.java`, `AnalogEncoder.java` | Encoders of their own, continuous servos, and encoders that say with a voltage how they are turned |
| `control/GuessedWay.java` | The way that the robot went while nobody counted |
| `tuning/AutoTuner.java` | The tuning procedure |
| `tuning/Recording.java`, `EncoderFit.java`, `OtosFit.java` | How its test runs become numbers, how the encoders of the drive motors count, and how an OTOS sits on the robot |
| `ftc/HubLevel.java` | How far the robot leans |
| `command/Scheduler.java`, `Command.java`, `Groups.java` | Commands: what runs, what waits, and what the program asks for once more |
| `ftc/OwnOpMode.java` | Lodestar in an OpMode that you have written in your own way |
| `Relay.java`, `ftc/Guard.java` | Goes on while your code takes its time |
| `mechanism/PositionMotorTuner.java`, `FlywheelTuner.java`, `MotorFit.java` | Mechanism tuning |
| `mechanism/ServoTuner.java`, `ServoPlaces.java` | Servos that go to a place by themselves |
| `mechanism/MotorModel.java` | How a motor moves a mechanism |
| `mechanism/PositionMotor.java`, `MotionPlan.java` | Lifts, arms and turrets, and the plan they follow |
| `mechanism/MotorObserver.java`, `WheelObserver.java`, `MotorFilter.java` | How fast a mechanism moves right now, and what else pushes it |
| `mechanism/SpeedFinder.java`, `SpeedContest.java` | How fast a mechanism can go that nobody has tuned |
| `mechanism/WeightFinder.java` | How heavy it is |
| `mechanism/EncoderWatch.java`, `PowerCheck.java` | Encoders and motors whose cables have come off |
| `mechanism/UnseenWay.java`, `GravityFinder.java` | How far a mechanism drops or rolls while its hub has no power |
| `sim/MecanumSim.java` | The simulated robot |
| `dashboard/PathCode.java`, `PathMaker.java` | How the path maker reads your code, and its times and warnings |
| `dashboard/PedroFile.java` | How it makes Lodestar paths of a file from Pedro Pathing's visualizer |
| `hardware/CodeFolder.java`, `ftc/OnBotJava.java` | How it saves your code, and how the robot builds it |
| `lodestar/*.java`, `ftc/BlocksProgram.java`, `BlocksRobot.java`, `BlocksPaths.java` | The blocks for FTC Blocks and what they do, the robot that they describe, and the paths that a team has drawn |
| `RunLog.java` | What is written down on every loop |
| `WarmUp.java` | The practice before START |
| `dashboard/RunReport.java`, `RunCheck.java`, `WheelCheck.java` | What the robot did in a run, and what went wrong |
