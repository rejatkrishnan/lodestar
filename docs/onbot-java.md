# Lodestar with OnBot Java

[OnBot Java](https://ftc-docs.firstinspires.org/programming_resources/onbot_java/OnBot-Java-Tutorial.html) is FIRST's code editor in
your browser. It runs on the robot, so there is nothing to install, and a Chromebook is enough. Lodestar works there, too: tuning,
paths, mechanisms, cameras, the dashboard, and the path maker, which changes your code right on the robot.

> **New in 0.21.0.** Nobody has tried it on a real Control Hub yet. Instead, FIRST's own Robot Controller app ran on a computer, in Google's
> emulator with the Android version of a Control Hub. Everything on this page worked there, with a simulated robot. If something is
> different on your robot, [tell us](https://github.com/rejatkrishnan/lodestar/issues).

## Set it up

You need a Control Hub, or a robot phone with Android 7 or newer. Its Robot Controller app has to be version 12.0 or newer.
[How to update it](https://ftc-docs.firstinspires.org/ftc_sdk/updating/rc_app/Updating-the-RC-App.html)

1. **Download** [lodestar-onbotjava.zip](https://github.com/rejatkrishnan/lodestar/raw/main/onbotjava/lodestar-onbotjava.zip) and unzip it.
   Then connect to the robot's Wi-Fi.
2. **Open OnBot Java.** Go to <http://192.168.43.1:8080>, and click **OnBotJava** at the top.
3. **Upload the library.** Click **Upload** and choose the file `lodestar-….jar`. The robot has to translate it, which can take a few
   minutes. Wait until the **Close** button appears. The folder `ExternalLibraries` on the left now has it, with a slightly different name:
   `lodestar_….jar`.
4. **Upload your files.** Click **Upload** again, open the folder `team files`, and choose all five files in it. They appear on the left
   without another word.
5. **Describe your robot** in `Robot.java`. The names in quotes are the ones in your robot configuration.
   [What each line means](setup.md#describe-your-robot)
6. **Build Everything.** That is the button with the wrench. It says **Build SUCCESSFUL!** at the end.

The TeleOp list on the Driver Station now has a **Lodestar** group. Go on with [Auto Tune](first-test.md#4-auto-tune-1-minute). From here
on, everything in the guides is the same for you.

| File | What it is |
|---|---|
| `Robot.java` | Your robot: motors, odometry, mechanisms |
| `Tuning.java` | Puts the tuning programs on the Driver Station. There is nothing to change in it |
| `DriverControl.java` | Driver control for red and for blue |
| `autos/ClosedSideAuto.java`, `autos/OpenSideAuto.java` | The base autonomous for each side of the [BIOBUZZ](biobuzz.md) field |

## Draw your paths on the robot

The [path maker](paths.md#draw-it-in-your-browser) finds your files by itself, because they are on the robot.

1. After you have turned the robot on, press INIT once for any program that uses Lodestar. That starts Lodestar's web pages.
2. Press STOP, and open <http://192.168.43.1:8888/paths>.
3. Choose your autonomous at the top, and drag its points.
4. Click **Save and build**. The robot builds your code. If there is a mistake in it, the page names the file and the line.
5. Press INIT on the Driver Station, then START.

> **Is the same file open in OnBot Java?** Then load that page again before you do anything there. Each time you click **Build Everything**, it
> first saves the file that you see. Without the new version, that would put your old paths back.

The other two pages are there as well: the [dashboard](dashboard.md) at <http://192.168.43.1:8888>, and
[what the last runs did](runs.md) at <http://192.168.43.1:8888/runs>.

## Update to a newer version

1. In OnBot Java, click the old `lodestar_….jar` in the folder `ExternalLibraries`, then click **Delete**.
2. Upload the `.jar` from the [newest download](https://github.com/rejatkrishnan/lodestar/raw/main/onbotjava/lodestar-onbotjava.zip).
   **Leave out the `team files`**, or they replace yours.
3. Click **Build Everything**.

Your tuning stays on the robot. [What is new](../CHANGELOG.md) says when it is worth running Auto Tune again.

## What is missing

- **The simulator.** It runs on a computer with Android Studio. A Chromebook can't use it, but the path maker already shows how long each
  path takes and what the robot would touch.
- **A copy of your code.** It is only on the robot. So download it from time to time: in OnBot Java, click the top folder with the right
  mouse button, then **Download**.

**Do you write code with an AI assistant?** It doesn't know Lodestar yet. [This file](../AGENTS.md) tells it everything, so
[attach it to your question](setup.md#if-you-write-code-with-an-ai-assistant).

You can move to Android Studio at any time. Your files stay the same, so copy them into
[a project with Lodestar in it](setup.md).

## If it does not work

| You see | Do this |
|---|---|
| The library is not in `ExternalLibraries` after the upload | An older version is still there. Delete it, then upload again. |
| `package io.github.rejatkrishnan.lodestar does not exist` | The library is not on the robot. See step 3. |
| The Lodestar programs have vanished from the Driver Station | After you have deleted or uploaded a library, click **Build Everything** once. |
| "This page is missing from this build." | The `.jar` is no longer in `ExternalLibraries`. Upload it again. |
| <http://192.168.43.1:8888> does not open | Press INIT for a program that uses Lodestar. The pages start with the first one after the robot was turned on. |
| "Press STOP on the Driver Station first, then save again." | The robot does not build while it drives. |
| "Nobody has built it. Press Build Everything in OnBot Java" | Your change is saved, but the robot did not begin to build. Do it by hand. |
