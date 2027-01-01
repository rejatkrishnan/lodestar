package io.github.rejatkrishnan.lodestar.dashboard;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Reads JSON. Objects become maps, lists stay lists, and everything else becomes a String, a Double, a Boolean or null. */
final class JsonReader {
    /** Nobody nests things deeper than this. Without a limit, a broken file could use up the memory of its thread. */
    private static final int DEEPEST = 60;

    private final String text;
    private int at, depth;

    private JsonReader(String text) {
        this.text = text;
    }

    /** @throws IllegalArgumentException if this is no JSON */
    static Object read(String text) {
        JsonReader r = new JsonReader(text);
        Object all = r.value();
        if (r.next() != 0) throw r.wrong();
        return all;
    }

    private IllegalArgumentException wrong() {
        return new IllegalArgumentException("This is no JSON. Something is wrong at character " + (at + 1) + ".");
    }

    /** The next character that is not white space, or 0 at the end. */
    private char next() {
        while (at < text.length() && (text.charAt(at) <= ' ' || text.charAt(at) == '\uFEFF')) at++;
        return at < text.length() ? text.charAt(at) : 0;
    }

    private boolean takes(char c) {
        if (next() != c) return false;
        at++;
        return true;
    }

    private Object value() {
        char c = next();
        if (c == '"') return string();
        if (c == '{' || c == '[') {
            if (++depth > DEEPEST) throw wrong();
            at++;
            Object it = c == '{' ? object() : list();
            depth--;
            return it;
        }
        int from = at;
        while (at < text.length() && (Character.isLetterOrDigit(text.charAt(at)) || "+-.".indexOf(text.charAt(at)) >= 0)) at++;
        String word = text.substring(from, at);
        if (word.equals("null")) return null;
        if (word.equals("true") || word.equals("false")) return word.equals("true");
        try {
            if (!word.isEmpty() && "-0123456789".indexOf(word.charAt(0)) >= 0) return Double.valueOf(word);
        } catch (NumberFormatException e) {
            // Said below.
        }
        at = from;
        throw wrong();
    }

    private Map<String, Object> object() {
        Map<String, Object> all = new LinkedHashMap<>();
        if (takes('}')) return all;
        do {
            if (next() != '"') throw wrong();
            String key = string();
            if (!takes(':')) throw wrong();
            all.put(key, value());
        } while (takes(','));
        if (!takes('}')) throw wrong();
        return all;
    }

    private List<Object> list() {
        List<Object> all = new ArrayList<>();
        if (takes(']')) return all;
        do all.add(value()); while (takes(','));
        if (!takes(']')) throw wrong();
        return all;
    }

    private String string() {
        StringBuilder s = new StringBuilder();
        for (at++; at < text.length(); at++) {
            char c = text.charAt(at);
            if (c == '"') {
                at++;
                return s.toString();
            }
            if (c != '\\') {
                s.append(c);
                continue;
            }
            if (++at == text.length()) break;
            c = text.charAt(at);
            int known = "\"\\/bfnrt".indexOf(c);
            if (known >= 0) {
                s.append("\"\\/\b\f\n\r\t".charAt(known));
            } else {
                int code = 0;
                for (int i = 1; i <= 4; i++) {
                    int digit = c == 'u' && at + i < text.length() ? Character.digit(text.charAt(at + i), 16) : -1;
                    if (digit < 0) throw wrong();
                    code = code * 16 + digit;
                }
                s.append((char) code);
                at += 4;
            }
        }
        throw wrong();
    }
}
