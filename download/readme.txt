Lodestar for teams that use FTC Blocks or OnBot Java
====================================================

lodestar.zip has everything in it: the library, which is the file that ends with .jar, and first programs for both.


With FTC Blocks

1. Unzip it, connect to the robot's Wi-Fi, open http://192.168.43.1:8080 and click OnBotJava. The library goes there, although you use Blocks.
2. Click Upload and choose the .jar. Wait until the Close button appears, which can take a few minutes.
3. Click Blocks, then Upload OpMode, and choose "Robot Setup.blk" in the folder "for Blocks". Do the same with the other three files there.
4. Open "Robot Setup", write the names of your motors into it, and click Save OpMode.
5. On the Driver Station, press INIT for "Robot Setup". It says what comes next.

The whole guide: https://github.com/rejatkrishnan/lodestar/blob/main/docs/blocks.md


With OnBot Java

1. and 2. as above.
3. Click Upload again and choose all files in the folder "for OnBot Java".
4. Write the names of your motors into Robot.java, then click Build Everything.
5. Run "Lodestar 1: Auto Tune" on the Driver Station.

The whole guide: https://github.com/rejatkrishnan/lodestar/blob/main/docs/onbot-java.md


To update later, click OnBotJava, delete the old .jar in the folder ExternalLibraries, and upload only the new .jar. Your own programs stay as
they are. With OnBot Java, click Build Everything afterwards.
