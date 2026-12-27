package io.github.rejatkrishnan.lodestar.push;

import java.io.DataInputStream;
import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/** A robot as the laptop's adb shows it. */
final class PretendRobot extends Adb {
    static final String HUB = "0123456789ABCDEF       device usb:1-1 product:rk3328_box model:Control_Hub_v1_0 device:rk3328_box transport_id:1\n";

    /** What is connected with the laptop. */
    String connected = HUB;

    /** The robot's Wi-Fi is there, and the laptop has joined it. */
    boolean hasWifi;

    boolean hasTheApp = true, isRunning = true, knowsPushes = true, isSilent, canInstall = true;

    /** What it answers to a laptop that asks who is there: with 5, what the app was made with. */
    String here = "5\n";

    /** What the app on the robot was made with. */
    String parts = "libraries 1";

    /** What it answers to a push. */
    String answer = "1\nYour code is on the robot.";

    /** What it was made with if somebody installs the app from this laptop. */
    String fromHere = "libraries 2";

    /** What somebody has done with it, and the last file that has arrived. */
    final List<String> happened = new ArrayList<>();
    byte[] got;

    private ServerSocket door;

    PretendRobot(File adb) {
        super(adb);
    }

    @Override
    boolean isThere(String host, int port) {
        return hasWifi;
    }

    @Override
    String run(long seconds, String... words) {
        String all = String.join(" ", words);
        if (all.equals("devices -l")) return "* daemon started successfully\nList of devices attached\n" + connected + "\n";
        if (all.startsWith("connect ")) {
            happened.add(all);
            connected += "192.168.43.1:5555      device product:rk3328_box model:Control_Hub_v1_0 device:rk3328_box transport_id:2\n";
            return "connected to 192.168.43.1:5555\n";
        }
        if (all.startsWith("forward --remove ")) return close();
        if (all.startsWith("forward ")) return open(Integer.parseInt(words[1].substring(4)));
        if (all.startsWith("install ")) {
            happened.add("install");
            if (!canInstall) return "Performing Streamed Install\nadb: failed to install: Failure [INSTALL_FAILED_INSUFFICIENT_STORAGE]\n";
            parts = fromHere;
            knowsPushes = true;
            isRunning = isSilent = false;
            here = "5\n";
            return "Performing Streamed Install\nSuccess\n";
        }
        if (all.startsWith("shell pm path ")) return hasTheApp ? "package:/data/app/com.qualcomm.ftcrobotcontroller-1/base.apk\n" : "";
        if (all.startsWith("shell pidof ")) return isRunning ? "4084\n" : "\n";
        if (all.startsWith("shell tail ")) return knowsPushes ? "1\n" : "0\n";
        if (all.startsWith("shell monkey ")) {
            happened.add("start");
            isRunning = true;
            return "Events injected: 1\n";
        }
        throw new AssertionError(all);
    }

    private String open(int port) {
        try {
            door = new ServerSocket(port, 5, InetAddress.getLoopbackAddress());
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
        ServerSocket its = door;
        Thread thread = new Thread(() -> {
            try (Socket laptop = its.accept()) {
                if (isRunning && knowsPushes && !isSilent) hear(laptop); // otherwise adb hangs up
            } catch (IOException e) {
                // The laptop has gone away.
            }
        });
        thread.setDaemon(true);
        thread.start();
        return "";
    }

    private void hear(Socket laptop) throws IOException {
        DataInputStream in = new DataInputStream(laptop.getInputStream());
        StringBuilder line = new StringBuilder();
        for (int c; (c = in.read()) != '\n'; line.append((char) c)) if (c < 0) return;
        byte[] file = new byte[Integer.parseInt(line.toString())];
        in.readFully(file);
        if (file.length > 0) {
            got = file;
            happened.add("push");
        }
        laptop.getOutputStream().write((file.length == 0 ? here + parts : answer).getBytes(StandardCharsets.UTF_8));
    }

    private String close() {
        try {
            door.close();
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
        return "";
    }
}
