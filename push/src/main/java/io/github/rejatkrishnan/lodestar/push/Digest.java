package io.github.rejatkrishnan.lodestar.push;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.Enumeration;
import java.util.TreeSet;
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
                    if (FIRSTS.matcher(name).matches()) add(name, sumOfClass(name, zip.getInputStream(each).readAllBytes()));
                    else add(name, each.getCrc());
                }
            }
        }
    }

    /**
     * A module of the project itself: what it was made of, instead of what Java has made of it.
     *
     * @param its the library that the build has made of it, which knows what is in it
     */
    void addModule(File its, File module) throws IOException {
        if (!its.isFile()) {
            addClasses(its);
            return;
        }
        Sources sources = new Sources(module);
        try (ZipFile zip = new ZipFile(its)) {
            for (Enumeration<? extends ZipEntry> all = zip.entries(); all.hasMoreElements(); ) {
                ZipEntry each = all.nextElement();
                String name = each.getName();
                if (each.isDirectory() || name.startsWith("META-INF/")) continue;
                byte[] bytes = zip.getInputStream(each).readAllBytes();
                boolean isClass = name.endsWith(".class");
                String source = isClass ? sources.of(name, ClassTexts.source(bytes)) : null;
                if (source == null) add(name, isClass ? sumOfClass(name, bytes) : sum(bytes));
                else if (!has(source)) for (File file : sources.files(source)) addFiles(file, source);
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

    /** The checksum of a file. If it is a text, Windows may end its lines in its own way, and that doesn't count. */
    static long sum(byte[] all) {
        for (byte each : all) if (each == 0) return sumOf(all); // no text
        return sumOf(new String(all, StandardCharsets.ISO_8859_1).replace("\r\n", "\n").getBytes(StandardCharsets.ISO_8859_1));
    }

    /** The checksum of a .class file. If FIRST has written it, the time of the build doesn't count. */
    static long sumOfClass(String name, byte[] all) {
        if (!FIRSTS.matcher(name).matches()) return sumOf(all);
        return sumOf(TIME.matcher(new String(all, StandardCharsets.ISO_8859_1)).replaceAll("").getBytes(StandardCharsets.ISO_8859_1));
    }

    private static long sumOf(byte[] all) {
        CRC32 sum = new CRC32();
        sum.update(all);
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
