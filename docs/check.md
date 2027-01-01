# Check the robot before a match

A cable comes loose in one match, and you notice it in the next one. **Lodestar 7: Check Robot** on the Driver Station finds that in about a
minute, in the pit. It turns every motor for a moment, moves every servo, looks at every sensor and every camera, and says at the end what to fix:

```
2 THINGS TO FIX

1. The back left drive motor ("bl") does nothing. Check its cable.
2. launcher's motor "launcher2" gets no power. Check its cable.

Fine: odometry (its wheels count), Webcam 1 (25 pictures per second), intake (turns in and out),
lift (goes from 0.0 to 3.0 and back), cables (keep their contact).
```

There is nothing to set up. It knows from your `Robot.java`, or from **Robot Setup** in FTC Blocks, what your robot has.

> This is new in 0.35.0. So far, only simulated robots have been checked with it, with each of these faults on purpose.

## What you do

You need gamepad 1, and something to stand the robot on, so that its wheels turn freely.

1. Put the robot on it, take out all balls, and put lifts and arms where they are before a match.
2. Choose **Lodestar 7: Check Robot** in the TeleOp list and press **INIT**. The screen now says how full the battery is, whether the odometry
   answers, and how many pictures each camera sends. A cable that is off already shows here.
3. Press **START**. Before anything moves, the screen says what it will be. **A** begins with it, and **B** leaves it out.
4. Do what the screen says: watch the wheels, turn the odometry wheels with a finger, hold a hand in front of a sensor, move the cables.
5. If something is wrong, the screen says so at once. Fix it and press **B** to check it once more, or press **A** to go on. At the end, everything
   is on one page.

Run it when the robot is built, after each repair, and before a match. Whoever knows the robot needs about a minute, and longer the first time.

## What it finds

| | What happens | What it finds |
|---|---|---|
| Drive wheels | Each turns forward, and then backward | A motor without power. A loose encoder cable. Two motors with each other's cables. A wheel that is blocked, that rubs, that turns the wrong way, or that is loose on its shaft |
| Odometry wheels | You turn each one with a finger, about once around | One that doesn't count. Two with each other's cables |
| Pinpoint, OTOS | Nothing moves | One that doesn't answer |
| Cameras | Nothing moves | One that sends no pictures |
| `Flywheel` | Each of its motors turns it alone for a moment. Then it spins up to your fastest shot and keeps that speed | A motor without power, or one that pushes against the others. An encoder that doesn't count. A wheel that rubs, or takes longer than it did when it was tuned |
| `Roller` | It turns in, and then out | A motor without power. For anything else it asks you whether it turned |
| `Positions` | The servo goes to each of its places | It asks you, because a servo can't say whether it moves |
| `PositionMotor` | It moves by a seventh of its way, and comes back | A motor without power. An encoder that doesn't count, or counts the wrong way. A lift or an arm that is stuck. With normal servos, it asks you whether it moved |
| `Sensor` | You hold something in front of it, or press the switch | One that always says the same |
| Cables | Nothing turns any more. You move each cable a little, at both of its ends | The gamepad buzzes when an Expansion Hub, the odometry or a camera loses its contact |

If the robot stands on the floor by mistake, the first wheel turns it a little. Then it stops at once and asks you to put it on something. And if
you say that a wheel has turned, but the encoders say something else, it turns that wheel once more by itself and asks again.

## What it doesn't find

- **The cable between the battery and the Control Hub.** Without power, the program is gone, too. If the Driver Station loses the robot while you
  move a cable, it was that one.
- **A motor's or a servo's cable that only comes off when somebody pulls at it.** While you move the cables nothing turns, so nobody notices. Pull
  at those a little before you begin. Then the check sees which one is off.
- **Whether it still launches and drives as well as before.** For that, there is **Lodestar 3: Test Path**, and
  [the page after each run](runs.md).

## Your own mechanisms

Something that [you have written yourself](mechanisms.md#a-mechanism-of-your-own) gets its part in the check, too. Say what it has to do:

```java
@Override
protected String check(TuningConsole console) {
    console.announce("HOPPER", "Its gate opens and closes.");        // A begins, B leaves it out
    gate.setPosition(0.7);
    console.show(0.5, "HOPPER", "", "Watch its gate.");              // for half a second
    gate.setPosition(0.2);
    if (console.ask("HOPPER", "", "Did its gate open and close?", "", "A: yes", "B: no")) return "opens and closes";
    throw new TuningConsole.Problem("The hopper's gate doesn't move. Check the cable of its servo.");
}
```

What it returns is on the last page behind its name. A `Problem` is on the list of what to fix. The robot goes on meanwhile: each of the calls that
show something runs `update()` of all mechanisms again and again.

Without a `check`, the last page says that it was left out.
