package io.github.rejatkrishnan.lodestar.push;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/** Reads the names of the classes in a .dex file, Android's own kind of Java code: https://source.android.com/docs/core/runtime/dex-format */
final class DexNames {
    private DexNames() {}

    static List<String> in(byte[] file) throws IOException {
        ByteBuffer dex = ByteBuffer.wrap(file).order(ByteOrder.LITTLE_ENDIAN);
        if (file.length < 112 || file[0] != 'd' || file[1] != 'e' || file[2] != 'x' || dex.getInt(40) != 0x12345678) throw new IOException("This is not a .dex file");
        int texts = dex.getInt(60), types = dex.getInt(68), count = dex.getInt(96), classes = dex.getInt(100);
        List<String> all = new ArrayList<>();
        for (int i = 0; i < count; i++) {
            int type = dex.getInt(classes + 32 * i), text = dex.getInt(types + 4 * type), at = dex.getInt(texts + 4 * text);
            while (file[at++] < 0) {} // the text's length, in one to five bytes
            int end = at;
            while (file[end] != 0) end++;
            String its = new String(file, at, end - at, StandardCharsets.UTF_8); // such as Lcom/example/Robot;
            all.add(its.substring(1, its.length() - 1).replace('/', '.'));
        }
        return all;
    }
}
