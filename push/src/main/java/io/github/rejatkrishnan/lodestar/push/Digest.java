package io.github.rejatkrishnan.lodestar.push;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.Enumeration;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.zip.CRC32;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

/** A short text that stands for the contents of many files. If anything in them changes, it is another one. */
final class Digest {
    /** FIRST's project writes the time of each build into some of its own classes. That is no reason for another text. */
    private static final Pattern FIRSTS = Pattern.compile("(com/qualcomm/ftcrobotcontroller|org/firstinspires/ftc/robotcontroller/internal)/.*"),
            TIME = Pattern.compile("\\d{4}-\\d\\d-\\d\\dT\\d\\d:\\d\\d:\\d\\d\\.\\d{3}[+-]\\d{4}");

    private final TreeSet<String> lines = new TreeSet<>(); // in an order of their own, because Gradle may change that of the files

    void add(String line) {
        lines.add(line);
    }

    /** Whether there is a file with this name. */
    boolean has(String name) {
        String next = lines.higher(name + " ");
        return next != null && next.startsWith(name + " ");
    }

    /** A library or a folder with compiled classes. */
    void addClasses(File its) throws IOException {
        if (its.isDirectory()) {
            addFiles(its, its, "");
        } else if (its.isFile()) {
            try (ZipFile zip = new ZipFile(its)) {
                for (Enumeration<? extends ZipEntry> all = zip.entries(); all.hasMoreElements(); ) {
                    ZipEntry each = all.nextElement();
                    String name = each.getName();
                    if (each.isDirectory() || name.startsWith("META-INF/")) continue;
                    if (FIRSTS.matcher(name).matches()) add(name, sum(zip.getInputStream(each).readAllBytes()));
                    else add(name, each.getCrc());
                }
            }
        }
    }

    /** A file, or everything in a folder. */
    void addFiles(File its, String as) throws IOException {
        if (its.isDirectory()) addFiles(its, its, as);
        else if (its.isFile()) add(as, sum(Files.readAllBytes(its.toPath())));
    }

    private void addFiles(File root, File folder, String as) throws IOException {
        File[] all = folder.listFiles();
        if (all == null) return;
        for (File each : all) {
            if (each.isDirectory()) addFiles(root, each, as);
            else add(as + root.toPath().relativize(each.toPath()).toString().replace('\\', '/'), sum(Files.readAllBytes(each.toPath())));
        }
    }

    private void add(String name, long sum) {
        lines.add(name + " " + sum);
    }

    /** The checksum of these bytes, without the time of a build in them. */
    static long sum(byte[] all) {
        String text = new String(all, StandardCharsets.ISO_8859_1);
        Matcher time = TIME.matcher(text);
        CRC32 sum = new CRC32();
        int from = 0;
        while (time.find()) {
            sum.update(all, from, time.start() - from);
            from = time.end();
        }
        sum.update(all, from, all.length - from);
        return sum.getValue();
    }

    String text() {
        try {
            MessageDigest digest = MessageDigest.getInstance("SHA-256");
            for (String line : lines) digest.update((line + "\n").getBytes(StandardCharsets.UTF_8));
            StringBuilder text = new StringBuilder();
            for (byte each : digest.digest()) text.append(String.format("%02x", each));
            return text.substring(0, 32);
        } catch (NoSuchAlgorithmException e) {
            throw new IllegalStateException(e); // every Java has this one
        }
    }
}
