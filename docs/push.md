# Push: code edits on the robot within seconds

With Android Studio's **Run**, each edit installs the whole robot app and starts it again, even if you have changed one number. **Push** only
sends your own code to the app that is already running. The app doesn't start again, so you can press INIT right away.

> **New in 0.29.0.** Nobody has tried it with a real Control Hub yet. FIRST's own Robot Controller app ran on a computer instead, in Google's
> emulator with the Android version of a Control Hub. If something is different on your robot,
> [tell us](https://github.com/rejatkrishnan/lodestar/issues).

## Use it

1. Connect the laptop to the robot: with a USB cable, or by joining the robot's Wi-Fi. Push finds the robot by itself.
2. In Android Studio, choose **Push** in the list next to the green arrow. **TeamCode** was there before.
3. Click the green arrow. The window at the bottom says when your code is on the robot, and so does the Driver Station.
4. Press INIT.

After the next edit, only steps 3 and 4 are left. New programs show up on the Driver Station by themselves, and deleted ones go away.

The first push installs the whole app, because it has to be made for this. Without Android Studio, `./gradlew push` does the same (on
Windows, `gradlew push`).

> **Before a competition, use Run once.** Then the robot has one complete app from one build.

## How long it takes

A small edit takes 2 to 3 seconds to build on a quick computer. After that, the robot translates your code. On the emulated Control Hub, which is
much slower than a real one, a push took 9 to 14 seconds in all. Installing the whole app took 85 to 180 seconds there.

## Add it to your own project

It needs Lodestar 0.29.0 or newer. The [project from GitHub](setup.md) already has it. In another project, put this at the very top of
`TeamCode/build.gradle`:

```groovy
buildscript {
    repositories { maven { url = 'https://raw.githubusercontent.com/rejatkrishnan/lodestar/main/maven' } }
    dependencies { classpath 'io.github.rejatkrishnan:lodestar-push:1.1' }
}
```

and this at the very end of the same file:

```groovy
apply plugin: 'io.github.rejatkrishnan.lodestar-push'
```

Then click **Sync Now**. **Push** appears next to the green arrow. That is the new file `.run/Push.run.xml` in your project. Commit it, so that
your teammates have it, too.

## When the whole app goes on the robot

Some edits need more than your code. Push notices that by itself and installs the whole app, which takes about as long as Run. It does that after a
change to

- the libraries, or the `.gradle` files
- anything in `TeamCode` that isn't code, such as pictures, sounds and settings
- a sensor driver that your team has written, or a method that you offer to FTC Blocks, and to classes that these use
- code in a module of your own beside TeamCode

## Good to know

- **It stays.** The robot also has your code after you have switched it off and on. The next Run replaces it.
- **One robot at a time.** If two robots are connected with your laptop, Push takes the first one that it finds.
- **Several laptops can take turns.** One may have Windows and another one be a Mac, with different versions of Android Studio. Only if their projects
  differ in more than your code, the whole app goes on the robot each time.
- **It doesn't disturb a program.** If one is running, your code comes in as soon as it stops. A program that waits for START was made from the old
  code, and the Driver Station says so. Press STOP, then INIT.
- **The INIT screen says it.** "Your code is from your push at 2:32:10 PM." is the time on your laptop's clock.
- **Static variables of your classes start over** with each push, just as when the app starts again.
- **FTC Dashboard and Panels** show your numbers from the last Run. Changing them there doesn't reach code that you have pushed. Numbers on
  [Lodestar's dashboard](dashboard.md) do.
- **Pedro Pathing 3 brings a library along that also reloads code**, [Sloth](https://github.com/Dairy-Foundation/Sloth). If your project has it, Push
  hands your code over to it, because two of them would get in each other's way. Then code outside the package
  `org.firstinspires.ftc.teamcode` needs the whole app, and your code comes in after STOP, also if a program has only waited for START.

## If something goes wrong

| It says | What to do |
|---|---|
| There is no robot | Connect the cable to the Control Hub's USB-C port, or join the robot's Wi-Fi. Is the robot switched on? |
| … (allow USB debugging on its screen) | That is a robot phone. Tap **Allow** on it, and push again |
| The app is on the robot, but it does not answer | Is Lodestar 0.29.0 or newer in `build.dependencies.gradle`? Then use Run once |
| The robot can't use this code (…) | The robot keeps the code that it had. The words in brackets name the reason. Use Run, which says more |
| The app could not be installed | Use Run. Android Studio then says what is in the way, and can remove the old app |
| The app has ended 3 times right after it took in the code from your last push | The robot goes back to the code from the last Run. Look for something that ends the app when it starts, and push again |

## How it works

The build notes in the app what it was made of. When you push, the laptop asks the app on the robot for that note through `adb`, the same way that
Android Studio uses. If it fits, only the compiled classes of your project travel, about 150 KB instead of 50 MB. The app loads them next to the
ones that it came with, and exchanges the programs on the Driver Station's list. Everything else in the app stays as it was, also what the app has
already [practiced](how-it-works.md). Nothing of this is on the robot's Wi-Fi for others: only `adb` gets there.

If the app ended three times in a row within 10 seconds after it took in a push, it leaves that code alone at the next start and says so.
