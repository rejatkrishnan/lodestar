package io.github.rejatkrishnan.lodestar.push;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;

import java.io.ByteArrayInputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.Base64;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.zip.ZipEntry;
import java.util.zip.ZipInputStream;
import org.junit.Test;

/** The file that goes to the robot. */
public class CodePackTest {
    /** Its name is so long that the file needs two bytes to say how long it is. */
    private static final String LONG = "ANameThatIsSoLongThatAndroidNeedsTwoBytesToSayHowLongItIs"
            + "BecauseOneByteIsOnlyEnoughForOneHundredAndTwentySevenLetters";

    /**
     * Made with Android's own tools from: package com.example; class Robot { static class Arm {} interface Gr\u00f6\u00dfe {}
     * interface ANameThat... {} final Runnable what = () -> {}; }
     */
    private static final byte[] DEX = Base64.getDecoder().decode(
            "ZGV4CjAzNwDiY4or9euZLnxUNLJzpuZhJasT+BA+JPUEBwAAcAAAAHhWNBIAAAAAAAAAAEAGAAAXAAAAcAAAAAsAAADMAAAAAQAAAPgAAAABAAAABAEAAAYAAAAMAQ"
            + "AABQAAADwBAAAoBQAA3AEAAGoCAAByAgAA6QIAAO4CAAACAwAACwMAADoDAADGAwAA3wMAAPwDAAARBAAANQQAAFUEAAB4BAAAjAQAAKIEAAClBAAAsgQAAMAEAADG"
            + "BAAAywQAANIEAADYBAAABQAAAAYAAAAHAAAACAAAAAkAAAAKAAAACwAAAAwAAAANAAAADgAAAA8AAAAPAAAACgAAAAAAAAAEAAkAFQAAAAAAAAAAAAAAAAAAABMAAA"
            + "ACAAAAAAAAAAQAAAAAAAAABAAAABEAAAAIAAAAAAAAAAAAAAAREAAACAAAAGQCAAADAAAAAAAAAKgFAAAAAAAAAQAAAAAGAAAIAAAAAAAAAP////8ABgAAAAAAAAAA"
            + "AAACAAAAAAAAAAgAAAAAAAAA/////xAGAAC2BQAAAAAAAAMAAAAABgAACAAAAAAAAAD/////IAYAAAAAAAAAAAAABAAAAAAAAAAIAAAAAAAAAP////8wBgAAwAUAAA"
            + "AAAAABAAEAAQAAAF4CAAAEAAAAcBAFAAAADgABAAEAAAAAAF4CAAAEAAAAcQAEAAAADgABAAEAAQAAAAAAAAAEAAAAcBAFAAAADgACAAEAAQAAAAAAAAALAAAAcBAF"
            + "AAEAIgAAAHAQAAAAAFsQAAAOAAAAAAAAAAAAAAAAAAAAAQAAAA4AAAAOAAAAAQAAAAkABjxpbml0PgB1QU5hbWVUaGF0SXNTb0xvbmdUaGF0QW5kcm9pZE5lZWRzVH"
            + "dvQnl0ZXNUb1NheUhvd0xvbmdJdElzQmVjYXVzZU9uZUJ5dGVJc09ubHlFbm91Z2hGb3JPbmVIdW5kcmVkQW5kVHdlbnR5U2V2ZW5MZXR0ZXJzAANBcm0AEkQ4JCRT"
            + "eW50aGV0aWNDbGFzcwAFR3LDtsOfZQAtTGNvbS9leGFtcGxlL1JvYm90JCRFeHRlcm5hbFN5bnRoZXRpY0xhbWJkYTA7AIkBTGNvbS9leGFtcGxlL1JvYm90JEFOYW"
            + "1lVGhhdElzU29Mb25nVGhhdEFuZHJvaWROZWVkc1R3b0J5dGVzVG9TYXlIb3dMb25nSXRJc0JlY2F1c2VPbmVCeXRlSXNPbmx5RW5vdWdoRm9yT25lSHVuZHJlZEFu"
            + "ZFR3ZW50eVNldmVuTGV0dGVyczsAF0xjb20vZXhhbXBsZS9Sb2JvdCRBcm07ABlMY29tL2V4YW1wbGUvUm9ib3QkR3LDtsOfZTsAE0xjb20vZXhhbXBsZS9Sb2JvdD"
            + "sAIkxkYWx2aWsvYW5ub3RhdGlvbi9FbmNsb3NpbmdDbGFzczsAHkxkYWx2aWsvYW5ub3RhdGlvbi9Jbm5lckNsYXNzOwAhTGRhbHZpay9hbm5vdGF0aW9uL01lbWJl"
            + "ckNsYXNzZXM7ABJMamF2YS9sYW5nL09iamVjdDsAFExqYXZhL2xhbmcvUnVubmFibGU7AAFWAAthY2Nlc3NGbGFncwAMbGFtYmRhJG5ldyQwAARuYW1lAANydW4ABX"
            + "ZhbHVlAAR3aGF0AJ4Bfn5EOHsiYmFja2VuZCI6ImRleCIsImNvbXBpbGF0aW9uLW1vZGUiOiJyZWxlYXNlIiwiaGFzLWNoZWNrc3VtcyI6ZmFsc2UsIm1pbi1hcGki"
            + "OjI0LCJzaGEtMSI6ImFiYWFiNDY5YjVlYmQ0ZGQyYmI5MWJhMGVkNmY0NTI3N2ZhYWU0Y2EiLCJ2ZXJzaW9uIjoiOC42LjItZGV2In0AAgUBFBgEAgYCECQIBhIXAQ"
            + "IGAhAECBIXAgIGAhAkCAYSFwQCBwEUHAMYARgDGAIAAAEBAIGgBNwDARH0AwAAAQACgIAEjAQAAQIAABADgIAEpAQBiCDMBAAAAAIAAAB5BQAAfwUAAAIAAAB5BQAA"
            + "iQUAAAIAAAB5BQAAkgUAAAEAAACcBQAA1AUAAAAAAAAAAAAAAAAAAOAFAAAAAAAAAAAAAAAAAADsBQAAAAAAAAAAAAAAAAAA+AUAAAAAAAAAAAAAAAAAABAAAAAAAA"
            + "AAAQAAAAAAAAABAAAAFwAAAHAAAAACAAAACwAAAMwAAAADAAAAAQAAAPgAAAAEAAAAAQAAAAQBAAAFAAAABgAAAAwBAAAGAAAABQAAADwBAAABIAAABQAAANwBAAAD"
            + "IAAAAQAAAF4CAAABEAAAAQAAAGQCAAACIAAAFwAAAGoCAAAEIAAABQAAAHkFAAAAIAAAAwAAAKgFAAADEAAABAAAANQFAAAGIAAABAAAAAAGAAAAEAAAAQAAAEAGAA"
            + "A=");

    private static Map<String, byte[]> open(byte[] file) throws IOException {
        Map<String, byte[]> all = new TreeMap<>();
        try (ZipInputStream zip = new ZipInputStream(new ByteArrayInputStream(file))) {
            for (ZipEntry each; (each = zip.getNextEntry()) != null; ) all.put(each.getName(), zip.readAllBytes());
        }
        return all;
    }

    @Test
    public void hasTheCodeAndAList() throws IOException {
        Map<String, byte[]> file = open(CodePack.of(List.of(DEX, DEX), "FIRST 12, Lodestar 1", Collections.emptySet(), "2:32:10 PM"));
        assertEquals("[classes.dex, classes2.dex, lodestar-push.txt]", file.keySet().toString());
        assertArrayEquals(DEX, file.get("classes2.dex"));
        String names = "class com.example.Robot$$ExternalSyntheticLambda0\nclass com.example.Robot$" + LONG + "\nclass com.example.Robot$Arm\n"
                + "class com.example.Robot$Gr\u00f6\u00dfe\nclass com.example.Robot\n";
        assertEquals("format 1\nparts FIRST 12, Lodestar 1\ntime 2:32:10 PM\n" + names + names, new String(file.get(CodePack.LIST), StandardCharsets.UTF_8));
    }

    @Test
    public void leavesOutWhatComesFromTheApp() throws IOException {
        // The compiler has made a class out of the () -> {} in Robot. It goes where Robot goes.
        byte[] file = CodePack.of(List.of(DEX), "1", new HashSet<>(Arrays.asList("com.example.Robot", "com.example.Robot$" + LONG)), "noon");
        assertEquals("format 1\nparts 1\ntime noon\nclass com.example.Robot$Arm\nclass com.example.Robot$Gr\u00f6\u00dfe\n",
                new String(open(file).get(CodePack.LIST), StandardCharsets.UTF_8));
    }

    @Test
    public void refusesSomethingElse() {
        assertThrows(IOException.class, () -> CodePack.of(List.of(new byte[200]), "1", Collections.emptySet(), "noon"));
    }
}
