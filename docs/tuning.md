# Tuning

Every part of the robot has a program on the Driver Station that tunes it. You answer a question or two, and the
robot measures the rest and saves it.

| Part | Program | Time | You do |
|---|---|---|---|
| Drivetrain and odometry | **Lodestar 1: Auto Tune** | 1 minute | Clear 3 by 2 tiles and press START. With [an OTOS](#with-a-sparkfun-otos), or [without odometry wheels](#without-odometry-wheels), also measure something |
| Flywheel | **Lodestar 5: Tune Mechanisms** | 20 seconds | Say if it spins the right way |
| Lift, arm or turret | **Lodestar 5: Tune Mechanisms** | 1 minute | Move it to its ends by hand |
| The same with servos | **Lodestar 5: Tune Mechanisms** | 1 minute | Move it to its ends with the stick |
| Claw or other servo | **Lodestar 5: Tune Mechanisms** | 1 minute | Nudge it with the D-pad |
| Intake or roller | **Lodestar 5: Tune Mechanisms** | 10 seconds | Say if it spins the right way |
| Camera that looks at tags | None. Any program in which somebody drives will do | 10 to 30 seconds | Drive around in front of the HIVE, and turn a little |

Results are saved on the robot and stay there when you download new code. **Tune again** after you change wheels, gears,
motors, odometry wheels or the weight by more than about 5 pounds, and after you plug an encoder into another port.

## Drivetrain and odometry wheels

1. Charge the battery. It should read over 12.5 V.
2. Clear a strip 3 tiles long and 2 tiles wide, on the same kind of floor you compete on. On a complete BIOBUZZ field, there is one
   on each side of the HIVE.
3. Put the robot in the middle of the strip, so that its front looks along it.
4. Run **Lodestar 1: Auto Tune** and press START.

It finds, in this order:

1. which way each drive motor turns and, if the robot has odometry wheels, which wheel it turns
2. which way each odometry wheel counts, or which way an OTOS points
3. where they are, by spinning on the spot
4. how the robot answers to power in all three directions: friction, speed, weight, reaction time, and how far the battery drops
5. how hard the tires can push and brake before they slip, or before a tall robot lifts its wheels
6. how much of the robot's weight each wheel carries, so that it can steer against the turn that comes with every hard start
7. how the encoders of the drive motors count, if they are plugged in
8. how well it all works, by driving a short path

**It is good when** the line about the test path says that it strayed less than 1 inch. With a Pinpoint or an OTOS, the last lines also
say what the robot does if that fails in a match: the drive wheels stand in for it, or it stops.
[Which cables that takes](setup.md#odometry-wheels)

The robot goes on learning while it drives: how much grip this floor has, how its weight stands on the wheels, how late its
motors react and how strong the battery is. Those start again from the tuning with each OpMode.

One of the automatic tests runs it on 60 different simulated robots: 15 to 42 pounds, 223 to 537 RPM motors, on grippy and
slippery floors, and wired in every way.

### If the motor names are in another order

The names in `motors(...)` should come in this order: front left, front right, back left, back right. If the robot has odometry wheels, there is
nothing to correct when they don't. Auto Tune turns one wheel after the other, and [the odometry wheels show where each one
sits](how-it-works.md#which-motor-sits-at-which-wheel).

Only you can see where the front is. So it then stops after the first few inches and asks **WHICH WAY DID IT GO?** Stand behind the robot, look the
same way as its front, and press that way on the D-pad. After a short drive to the side it asks once more. From then on, all programs know which
motor sits at which wheel. You may also put the names in `Robot.java` in the right order later on. The tuning still counts then.

**One mistake it can't notice:** names that take the back of the robot for its front. So look at its very first inches. If its back goes first, swap
two pairs of names in `motors(...)`, front left with back right, and front right with back left. Then tune again.

With an OTOS or without odometry wheels, the names have to be in the right order. Auto Tune says so if they are not.

### Without odometry wheels

Nothing on the robot can tell how far it goes while its drive wheels turn. So Auto Tune asks you, and waits as long as you need.

1. Near the beginning it stops and says **MEASURE 1 OF 2**. Put a strip of tape on the floor along the back edge of the robot, step
   back, and press **A** on the gamepad. The robot drives about 3 feet ahead.
2. Measure from the tape to the back edge of the robot. The Driver Station already shows about the right number. Change it with the
   D-pad, up and down by a tenth of an inch, right and left by an inch, and press **A**.
3. The same again for sliding to the left. This time the tape goes along the right side of the robot.

If the robot goes anywhere else, press **B**. Then two motors have each other's names.

The next time, it offers to keep both numbers. Press **B** for that. Measure again after you change the wheels or the motors, or if the
robot always stops too early or too late.

### With a SparkFun OTOS

An OTOS counts its inches and its degrees up to a few percent wrong, and each one differently. Only a person can see by how much. So Auto
Tune stops twice and asks you, and waits as long as you need.

1. **MEASURE 1 OF 2:** put a strip of tape on the floor, exactly along the back edge of the robot. It has to stay there until the end.
   Step back and press **A** on the gamepad. The robot drives about 3 feet ahead.
2. Measure from the tape to the back edge of the robot. The Driver Station already shows about the right number. Change it with the
   D-pad, up and down by a tenth of an inch, right and left by an inch. Then step back and press **A**. The robot drives back and turns
   around 5 times next to the tape.
3. **MEASURE 2 OF 2:** turn the robot with the D-pad until its back edge is exactly in line with the tape again. Whenever you change the
   direction, the steps get smaller. A gap between the robot and the tape does not matter. Then step back and press **A**.

The next time, it offers to keep both numbers. Press **B** for that. Measure again after you have changed how high the sensor sits, or
when the robot always stops too early or too late.

### If it says that two wheels carry less weight

Four wheels only share the weight evenly while the frame is flat. If it is twisted by the thickness of a coin, the robot stands
mostly on two wheels, one in front and one at the back on the other side. The other two slip first, so the robot turns a little
each time it speeds up. Lodestar measures that and steers against it, but a flat robot still drives more exactly.

1. Put the robot on a flat, hard floor and slide a sheet of paper under each wheel. Where it slides easily, there is too little
   weight.
2. Loosen the screws that hold the frame together, press all four wheels down, and tighten the screws again.
3. Run Auto Tune again. The sentence should be gone.

### Correct the distance

Odometry wheels are made very precisely, so most teams can skip this. (With an OTOS, or without odometry wheels, you have already
measured it in Auto Tune.) Open **Lodestar 2: Test Drive**, press **INIT but not START** so that the motors stay off, and wait for
**READY**. Then push the robot exactly 48 inches forward along a tape measure. If **y** went up by 47.4 instead of 48, write that in
`Robot.java`:

```java
pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR.corrected(48, 47.4));   // real inches, then what the robot said
```

Then run Auto Tune again.

### Make the heading exact

Every gyro counts a little too much or too little. An error of 0.2% is 7 degrees after ten turns. This takes a minute, in
**Lodestar 2: Test Drive**:

1. Line the robot up with a seam between tiles and press **B**.
2. Turn it ten times with the right stick, all in one direction. The screen counts along.
3. Line it up with the seam again, as exactly as you can, and press **Y**.

The correction is saved on the robot and works right away. Auto Tune keeps it. Do it again only after you replace the
Pinpoint, the OTOS or the Control Hub.

### If you want to change how it drives

The defaults suit almost every robot. These are the only numbers to think about. Try them on the
[dashboard](dashboard.md), then write the good value in `Robot.java`.

| Number | Default | Change it when |
|---|---|---|
| `tuning().responsiveness` | 1.0 | The robot shakes. It notices that and corrects more gently by itself, and the [page of the run](runs.md) says which number to write here. |
| `tuning().grip` | 0.65 | You want to save the last tenth of a second and it stops well: up to 0.8. It slides past the end of paths: try 0.5. |
| `tuning().maxAcceleration` | What Auto Tune found, or no limit. Without odometry wheels 110 | The robot still lifts its wheels when it starts, stops or changes direction: try 160, and lower it until all wheels stay down. In inches per second squared. Auto Tune, paths and the sticks all respect it. |
| `tuning().positionTolerance` | 0.5 in | A path should count as finished sooner (bigger) or only when closer (smaller). |
| `tuning().headingTolerance` | 1.5° | The same, for the heading. |
| `tuning().settleTimeout` | 0.6 s | At the end of a path the robot takes this long to get exact, and longer only while it still gets closer. Make it smaller if it waits too long there. |

## Mechanisms

1. In `Robot.java`, add the mechanism:

   ```java
   public final Flywheel launcher = add(new Flywheel("launcher"));
   public final PositionMotor lift = add(PositionMotor.lift("lift"));
   public final PositionMotor arm = add(PositionMotor.arm("arm"));
   public final PositionMotor turret = add(PositionMotor.turret("turret"));
   public final Positions claw = add(new Positions("claw").at("open", 0.2).at("closed", 0.55));
   public final Roller intake = add(new Roller("intake"));
   ```

   Two motors on one mechanism? List both: `PositionMotor.lift("liftLeft", "liftRight")`. It does not matter if they face
   opposite ways, or if the lift is so heavy that it needs both. If one of them does not help, the screen names it.
2. Press Run, or [Push](push.md). Put the robot on blocks, or hold it.
3. Run **Lodestar 5: Tune Mechanisms**. Choose with the D-pad and press **A**. If something stops the mechanism on its way, the tuning ends about a
   second later and says where that was.

The encoder cable must be in the same port as the first motor you list. Only [an encoder of its own](mechanisms.md#an-encoder-of-its-own) has a port
for itself.

### Flywheel

1. It spins slowly and asks if that is the way that launches. Press **A** for yes or **B** to turn it around.
2. It spins up to full speed. From that it works out its friction, its top speed, how heavy it is, and how late its motor reacts.
3. It tests itself at a launching speed.

**It is good when** it holds within about 50 RPM. Then find out how fast it has to be for the balls to go in. The ready-made driver control makes
that easy: launch, look, and press up or down on the D-pad of the second gamepad, 50 RPM at a time. The robot remembers it, so you don't have to
write anything down. [How that works](teleport.md#how-fast-the-launcher-turns)

If you know some speeds already, or launch from more than one distance, put them in `Robot.java`:

```java
new Flywheel("launcher").shot(28, 2600).shot(60, 3300)   // 28 inches away: 2600 RPM. 60 inches away: 3300 RPM.
```

It fills in the distances between. `launcher.trackDistance(...)` then sets the speed as the robot drives.

**No time to tune it?** It works anyway. While it speeds up for the first time, it finds out how heavy it is and how fast it can turn.
If there is a gearbox or a belt, or another encoder than the motor's own, only write down
[how many ticks one turn of the wheel makes](mechanisms.md#what-each-one-can-do).

### Lift

1. Move it by hand to its lowest place and press **A**, then to its highest and press **A**.
2. Set how many inches apart those are with the D-pad. Measure with a ruler.
3. Put it where it is when you press INIT before a match, and press **A**.
4. Let go, press **A**, and it moves by itself for about half a minute. A heavy lift sinks a little first, while the robot
   finds out which way each motor turns.

From then on the bottom is 0 and everything is in inches: `robot.lift.to(18)`.

Is it too stiff to move by hand? Push the left stick gently instead.

### Arm

The same, in degrees. **0 is level with the floor and 90 is straight up.** Hold it level, then straight up, then at the
lowest and highest places it should go, then where it starts. It learns how hard gravity pulls at each angle.

### Turret

The same, in degrees. **0 is straight ahead and left is positive.** Point it straight ahead, then a quarter turn left,
then as far right and left as it may go, then where it starts.

**A lift, arm or turret is good when** the last screen says it stopped within about half an inch or 2 degrees.

If it swings past its goal in the test, it makes itself gentler and tries again. We tuned the lifts, arms, turrets and flywheels
of 240 different simulated robots this way, from light to heavy and from smooth to stiff. It worked for every one of them, and the
strength that it found for each motor was within 6% of the real one.

**No time to tune it?** Write how many encoder ticks make one degree or one inch, and how far it may go. It then works calmly, only a
little slower and less exact than a tuned one. Its very first move begins with a short, steady push. From that it finds out how fast it
can go, with any motor, gearbox and encoder. How heavy it is, it finds out while it moves, and driver control still knows both after your
autonomous. If the encoder counts down while the motor pushes up, write the ticks with a minus. For an arm behind a 312 RPM goBILDA
motor (537.7 ticks a turn) and a 4 to 1 gear:

```java
PositionMotor.arm("arm").ticksPerUnit(537.7 * 4 / 360).limits(-20, 100).startsAt(-20)   // add .reversed() if it goes the wrong way
```

With a REV Through Bore Encoder on the arm's own axle, it is `ticksPerUnit(8192 / 360.0)`. Plug the motor and this encoder into port 0 or
3, because the other two ports can lose ticks when an encoder counts that fast.

Is it heavy? Then also write the power that just holds it: `.gravity(0.15)` for a lift, and `.armGravity(0.2)` for an arm that is level.
That makes its first moves more exact.

### With servos

Do servos move the lift, the arm or the turret? [What to write for which servo](mechanisms.md#moved-by-servos)

**Normal servos** go to a place by themselves, so you can't turn them by hand. You move the arm with the left stick instead:

1. When you press **A**, the first servo turns to the middle of its range, as fast as it can. Keep your hands away.
2. Move the arm to two places that are easy to see: level, and then straight up. For a turret, these are straight ahead and a quarter turn left, and
   for a lift its lowest and its highest place.
3. Is there a second servo? Bring the arm to the same two places with that one alone. Then both of them take turns. Push the stick gently until the
   arm stands still when they change. This way, they won't push against each other later.
4. Move it to its lowest and its highest place, and then to where it starts.
5. It goes to each end as fast as it can. Press **A** in the moment when it stops.
6. It shows how it will move from now on. **A** saves that, and **B** makes it slower.

**Continuous servos** are tuned like a motor: hold the arm at its places by hand, let go, and it does the rest by itself. If its gears are too stiff
for that, push the left stick gently.

If you have mixed up the two kinds, the screen says what to change.

**No time to tune it?** For normal servos, write [where they go](mechanisms.md#moved-by-servos). Continuous ones need the ticks of their encoder, as
[above](#turret). An encoder with a voltage has 1024 of them in one turn, so that is `ticksPerUnit(1024 / 360.0)` if it sits on the arm's own axle.

### Claw and other servos

It moves to each position you named. Nudge it with the D-pad and press **A** when it is right.

### Intake and rollers

It spins in, then out. Say if the direction is right and choose the power.

### After tuning

Fine-tune on the [dashboard](dashboard.md) while the robot runs: top speed, acceleration, stiffness and gravity each have
a slider. A mechanism that nobody has tuned has **Speed** instead of the first two. 0.5 is half as fast as it could be. Press
**Save on robot** to keep them.

You can still set limits in the code, and they win over what was measured:

```java
PositionMotor.lift("lift").limits(0, 20).speed(25, 100)   // never above 20 in, never over 25 in/s
PositionMotor.arm("arm").speed(0.5)                       // half as fast as it could be
```

**B** in the list forgets a mechanism's tuning.

## Camera

Write its name in `Robot.java`, and drive around in front of the HIVE. The robot
[finds out by itself where the camera sits and how it points](cameras.md#it-finds-its-camera-by-itself), and keeps that for all of your programs. If
somebody moves the camera later, it notices that, too. Is there no room to drive around? [**Lodestar 4: Calibrate Camera**](cameras.md#calibrate) does
the same in one place.

## Keep a copy of your tuning

The dashboard shows a **Calibration** line. Press **Copy the line** and paste it into the constructor of `Robot.java`.
A new Control Hub, or a second robot built the same way, then starts with those numbers.

The saved file is `/sdcard/FIRST/lodestar/calibration.properties` on the Control Hub. Delete it to start over.
