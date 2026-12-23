package io.github.rejatkrishnan.lodestar.dashboard;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Reads JSON as a browser does: into maps, lists, texts, numbers and booleans. It refuses what a browser would refuse. */
final class ReadJson {
    private final String text;
    private int i;

    private ReadJson(String text) {
        this.text = text;
    }

    static Object read(String text) {
        ReadJson r = new ReadJson(text);
        Object value = r.value();
        if (r.i != text.length()) throw r.wrong();
        return value;
    }

    private IllegalArgumentException wrong() {
        return new IllegalArgumentException("not JSON at " + i + ": " + text.substring(Math.max(0, i - 20), Math.min(text.length(), i + 20)));
    }

    private boolean skip(char c) {
        if (i >= text.length() || text.charAt(i) != c) return false;
        i++;
        return true;
    }

    private Object value() {
        if (skip('{')) {
            Map<String, Object> all = new LinkedHashMap<>();
            while (!skip('}')) {
                if (!all.isEmpty() && !skip(',')) throw wrong();
                String key = quoted();
                if (!skip(':') || all.put(key, value()) != null) throw wrong();
            }
            return all;
        }
        if (skip('[')) {
            List<Object> all = new ArrayList<>();
            while (!skip(']')) {
                if (!all.isEmpty() && !skip(',')) throw wrong();
                all.add(value());
            }
            return all;
        }
        if (text.startsWith("\"", i)) return quoted();
        int from = i;
        while (i < text.length() && ",]}".indexOf(text.charAt(i)) < 0) i++;
        String word = text.substring(from, i);
        if (word.equals("true") || word.equals("false")) return word.equals("true");
        if (word.equals("null")) return Double.NaN;
        if (!word.matches("-?\\d+(\\.\\d+)?([eE][-+]?\\d+)?")) throw wrong();
        return Double.parseDouble(word);
    }

    private String quoted() {
        if (!skip('"')) throw wrong();
        StringBuilder all = new StringBuilder();
        while (!skip('"')) {
            char c = text.charAt(i++);
            if (c < ' ') throw wrong();
            if (c == '\\') {
                c = text.charAt(i++);
                if (c == 'n') c = '\n';
                else if (c == 'u') c = (char) Integer.parseInt(text.substring(i, i += 4), 16);
                else if (c != '"' && c != '\\') throw wrong();
            }
            all.append(c);
        }
        return all.toString();
    }
}
