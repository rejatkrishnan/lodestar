package io.github.rejatkrishnan.lodestar.dashboard;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * A piece of Java code, split into words and signs. It knows which bracket closes which, where each name gets its value, and what the
 * classes and methods are. This is as much Java as {@link PathCode} needs, and no more.
 */
final class JavaCode {
    /** A name that gets a value, or a method that returns one. */
    static final class Named {
        String name;
        /** The word in front of it, such as "double". Null where a name that is known already gets a new value. */
        String type;
        /** The word with its name, and the first word of its value. The second is -1 if there is no value, or none to be seen here. */
        int token, value = -1;
        /** It is known between these two words. */
        int from, to;
        /** What stands in a method's parentheses, and the brackets around what it does. Null if this is not a method. */
        List<Named> parameters;
        int open, close;
        /** The method this is a parameter of, and which of them it is. */
        Named method;
        int index;
        /** Written as "this.name = ...". */
        boolean ofThis;
    }

    /** A class, an interface or an enum. */
    static final class Type {
        String name;
        /** What it extends and implements. */
        final List<String> parents = new ArrayList<>();
        int open, close;
    }

    private static final List<String> KEYWORDS = Arrays.asList("if", "for", "while", "switch", "catch", "synchronized", "try", "return",
            "new", "else", "throw", "case", "do", "this", "super");

    final String text;
    private final List<String> words = new ArrayList<>();
    private int[] begins = new int[256], ends = new int[256];
    /** For an opening bracket the one that closes it, for everything else -1. */
    private int[] closing;

    private final List<Type> types = new ArrayList<>();
    private final Map<String, List<Named>> names = new HashMap<>(), methods = new HashMap<>();
    /** Where a name changes in a way that is not looked into, such as {@code i++}. */
    private final Map<String, List<Integer>> changes = new HashMap<>();

    JavaCode(String text) {
        this.text = text;
        split();
        match();
        findTypes();
        findNames();
    }

    // ---- Words and signs -----------------------------------------------------------------------------------

    private void split() {
        int n = text.length(), i = 0;
        while (i < n) {
            char c = text.charAt(i);
            int begin = i;
            if (Character.isWhitespace(c)) {
                i++;
                continue;
            }
            if (text.startsWith("//", i)) {
                while (i < n && text.charAt(i) != '\n') i++;
                continue;
            }
            if (text.startsWith("/*", i)) {
                int end = text.indexOf("*/", i + 2);
                i = end < 0 ? n : end + 2;
                continue;
            }
            if (Character.isJavaIdentifierStart(c)) {
                while (i < n && Character.isJavaIdentifierPart(text.charAt(i))) i++;
            } else if (isDigit(c) || c == '.' && i + 1 < n && isDigit(text.charAt(i + 1))) {
                i++;
                while (i < n && (Character.isLetterOrDigit(text.charAt(i)) || text.charAt(i) == '.' || text.charAt(i) == '_'
                        || (text.charAt(i) == '-' || text.charAt(i) == '+') && "eE".indexOf(text.charAt(i - 1)) >= 0)) i++;
            } else if (c == '"' || c == '\'') {
                i++;
                while (i < n && text.charAt(i) != c && text.charAt(i) != '\n') i += text.charAt(i) == '\\' ? 2 : 1;
                i = Math.min(n, i + 1);
            } else {
                i++;
                // Signs of two characters that would mean something else one by one.
                if (i < n && ("=!<>+-*/%&|^".indexOf(c) >= 0 && text.charAt(i) == '=' || c == '-' && text.charAt(i) == '>'
                        || c == text.charAt(i) && "+-&|:".indexOf(c) >= 0)) i++;
            }
            if (words.size() == begins.length) {
                begins = Arrays.copyOf(begins, 2 * begins.length);
                ends = Arrays.copyOf(ends, 2 * ends.length);
            }
            begins[words.size()] = begin;
            ends[words.size()] = i;
            words.add(text.substring(begin, i));
        }
    }

    static boolean isDigit(char c) {
        return c >= '0' && c <= '9';
    }

    int size() {
        return words.size();
    }

    boolean is(int token, String what) {
        return token >= 0 && token < words.size() && words.get(token).equals(what);
    }

    /** True for a name or a keyword. */
    boolean isWord(int token) {
        return token >= 0 && token < words.size() && Character.isJavaIdentifierStart(words.get(token).charAt(0));
    }

    String word(int token) {
        return token < 0 || token >= words.size() ? "the end" : words.get(token);
    }

    /** Where a word begins in the text, and where it ends. */
    int begin(int token) {
        return token < words.size() ? begins[token] : text.length();
    }

    int end(int token) {
        return ends[token];
    }

    /** The line a word is in, counted from 1. */
    int lineOf(int token) {
        int line = 1, end = begin(Math.max(0, token));
        for (int i = 0; i < end; i++) if (text.charAt(i) == '\n') line++;
        return line;
    }

    /** Pairs up all brackets. */
    private void match() {
        closing = new int[words.size()];
        Arrays.fill(closing, -1);
        List<Integer> open = new ArrayList<>();
        for (int i = 0; i < words.size(); i++) {
            String s = words.get(i);
            if (s.equals("(") || s.equals("{") || s.equals("[")) {
                open.add(i);
            } else if (s.equals(")") || s.equals("}") || s.equals("]")) {
                String wants = s.equals(")") ? "(" : s.equals("}") ? "{" : "[";
                while (!open.isEmpty()) {
                    int last = open.remove(open.size() - 1);
                    if (is(last, wants)) {
                        closing[last] = i;
                        break;
                    }
                }
            }
        }
    }

    /** The bracket that closes this one, or -1. */
    int closing(int token) {
        return token >= 0 && token < closing.length ? closing[token] : -1;
    }

    /** The next word that is not inside of brackets that open here. */
    int next(int token) {
        return Math.max(token, closing(token)) + 1;
    }

    /** What stands between two parentheses, separated by commas: the first word of each, and the one behind it. */
    List<int[]> arguments(int open) {
        List<int[]> all = new ArrayList<>();
        int close = closing(open), begin = open + 1;
        for (int i = begin; i <= close; i = next(i)) {
            if (i != close && !is(i, ",")) continue;
            if (i > begin) all.add(new int[] {begin, i});
            begin = i + 1;
        }
        return all;
    }

    // ---- Classes and names --------------------------------------------------------------------------------

    private void findTypes() {
        for (int i = 0; i < words.size(); i++) {
            if (!(is(i, "class") || is(i, "interface") || is(i, "enum")) || !isWord(i + 1) || is(i - 1, ".")) continue;
            Type t = new Type();
            t.name = word(i + 1);
            int k = i + 2, inside = 0;
            boolean parents = false;
            for (; k < words.size() && !is(k, "{"); k++) {
                if (is(k, "<")) inside++;
                else if (is(k, ">")) inside--;
                else if (is(k, "extends") || is(k, "implements")) parents |= inside == 0;
                else if (parents && inside == 0 && isWord(k) && !is(k + 1, ".")) t.parents.add(word(k));
            }
            t.open = k;
            t.close = closing(k);
            if (t.close > 0) types.add(t);
        }
    }

    private void findNames() {
        List<Integer> open = new ArrayList<>();
        for (int i = 0; i < words.size(); i++) {
            while (!open.isEmpty() && closing(open.get(open.size() - 1)) <= i) open.remove(open.size() - 1);
            if (closing(i) >= 0) open.add(i);
            if (!isWord(i) || KEYWORDS.contains(word(i))) continue;
            int around = open.isEmpty() ? -1 : open.get(open.size() - 1);
            int until = around < 0 ? words.size() : closing(around);
            boolean loop = is(around, "(") && is(around - 1, "for");
            if (loop) { // "for (int i = 0; ...": it is known in the loop as well
                int k = until + 1;
                while (k < words.size() && !is(k, "{") && !is(k, ";")) k++;
                until = Math.max(k, closing(k));
            }
            boolean typed = isWord(i - 1) && !KEYWORDS.contains(word(i - 1)) && isTypeName(word(i - 1));
            if (is(i + 1, "(")) {
                method(i, around, until);
            } else if (typed && (loop || !is(around, "("))) {
                declared(i, around, until);
            } else if (is(i + 1, "=") && !(is(i - 1, ".") && !is(i - 2, "this"))) {
                boolean plain = is(i - 1, ";") || is(i - 1, "{") || is(i - 1, "}") || is(i - 1, ".");
                if (typed || is(i - 1, ",")) continue; // done already, with the first name of the declaration
                if (plain && !is(around, "(")) add(names, i, null, i + 2, around, until).ofThis = is(i - 1, ".");
                else changed(i);
            } else if (is(i + 1, "++") || is(i + 1, "--") || is(i - 1, "++") || is(i - 1, "--")
                    || word(i + 1).length() == 2 && "+-*/%&|^".indexOf(word(i + 1).charAt(0)) >= 0 && word(i + 1).charAt(1) == '=') {
                changed(i);
            }
        }
    }

    private static boolean isTypeName(String word) {
        switch (word) {
            case "double": case "float": case "int": case "long": case "boolean": return true;
            default: return Character.isUpperCase(word.charAt(0));
        }
    }

    private Named add(Map<String, List<Named>> all, int token, String type, int value, int from, int to) {
        Named n = new Named();
        n.name = word(token);
        n.type = type;
        n.token = token;
        n.value = value;
        n.from = from;
        n.to = to;
        if (!all.containsKey(n.name)) all.put(n.name, new ArrayList<>());
        all.get(n.name).add(n);
        return n;
    }

    private void changed(int token) {
        if (!changes.containsKey(word(token))) changes.put(word(token), new ArrayList<>());
        changes.get(word(token)).add(token);
    }

    /** Everything in "double a = 1, b, c = 2;", beginning with a. */
    private void declared(int first, int from, int to) {
        String type = word(first - 1);
        for (int i = first; ; ) {
            if (!is(i + 1, "=") && !is(i + 1, ",") && !is(i + 1, ";")) return; // "class Robot extends LodestarRobot {"
            add(names, i, type, is(i + 1, "=") ? i + 2 : -1, from, to);
            int k = i + 1;
            while (k < to && !is(k, ",") && !is(k, ";")) k = next(k);
            if (!is(k, ",") || !isWord(k + 1)) return;
            i = k + 1;
        }
    }

    private void method(int token, int from, int to) {
        boolean constructor = false;
        for (Type t : types) constructor |= t.open == from && t.name.equals(word(token));
        boolean typed = isWord(token - 1) && !KEYWORDS.contains(word(token - 1)) || is(token - 1, ">") || is(token - 1, "]");
        int close = closing(token + 1), body = close + 1;
        if (close < 0 || !constructor && !typed) return;
        while (isWord(body) || is(body, ",") || is(body, ".")) body++; // "throws ..."
        if (!is(body, "{") || closing(body) < 0) return;
        Named m = add(methods, token, word(token - 1), onlyReturn(body), from, to);
        m.parameters = new ArrayList<>();
        m.open = body;
        m.close = closing(body);
        for (int[] each : arguments(token + 1)) {
            Named p = add(names, each[1] - 1, word(each[1] - 2), -1, body, closing(body));
            p.method = m;
            p.index = m.parameters.size();
            m.parameters.add(p);
        }
    }

    /** What a method returns, if it has only one "return" and always gets there. */
    private int onlyReturn(int body) {
        int found = -1, all = 0;
        for (int i = body + 1; i < closing(body); i++) if (is(i, "return")) all++;
        for (int i = body + 1; i < closing(body); i = next(i)) {
            if (is(i, "return") && (is(i - 1, "{") || is(i - 1, "}") || is(i - 1, ";"))) found = i + 1;
        }
        return all == 1 ? found : -1;
    }

    // ---- What a name means --------------------------------------------------------------------------------

    List<Type> types() {
        return types;
    }

    /** The classes around a word, from the inside to the outside. */
    List<Type> typesAround(int at) {
        List<Type> all = new ArrayList<>();
        for (Type t : types) if (t.open < at && at < t.close) all.add(0, t);
        return all;
    }

    private boolean isField(Named n) {
        for (Type t : types) if (t.open == n.from) return true;
        return n.from < 0;
    }

    private static List<Named> of(Map<String, List<Named>> all, String name) {
        List<Named> found = all.get(name);
        return found == null ? Collections.emptyList() : found;
    }

    /** Where a name is declared, as seen from a word: the nearest place around it. Null if it is not in this file. */
    Named declaration(String name, int at, boolean onlyFields) {
        Named best = null;
        for (Named n : of(names, name)) {
            if (n.type == null || at < n.from || at > n.to || onlyFields && !isField(n)) continue;
            if (best == null || n.from > best.from || n.from == best.from && n.token < at) best = n;
        }
        return best;
    }

    /** Where a name that is declared here gets the value it has at a word. */
    Named valueAt(Named declared, int at) {
        boolean field = isField(declared);
        Named last = null, only = null;
        int all = 0;
        for (Named n : of(names, declared.name)) {
            if (n.type != null || n.from < declared.from || n.to > declared.to || n.ofThis && !field) continue;
            all++;
            only = n;
            if (n.from <= at && at <= n.to && n.token < at) last = n;
        }
        if (last != null) return last;
        return declared.value < 0 && declared.method == null && all == 1 ? only : declared;
    }

    /** True for something like the counter of a loop. */
    boolean changes(Named declared) {
        List<Integer> places = changes.get(declared.name);
        if (places == null || isField(declared)) return false;
        for (int place : places) if (declared.from <= place && place <= declared.to) return true;
        return false;
    }

    /** The method with a name and a number of parameters that is meant at a word, or null. */
    Named method(String name, int count, int at) {
        Named best = null;
        for (Named n : of(methods, name)) {
            if (n.parameters.size() != count || at < n.from || at > n.to) continue;
            if (best == null || n.from > best.from) best = n;
        }
        return best;
    }

    /** The method that a word is in, or null. */
    Named methodAround(int at) {
        Named best = null;
        for (List<Named> all : methods.values()) {
            for (Named n : all) if (n.open < at && at < n.close && (best == null || n.open > best.open)) best = n;
        }
        return best;
    }

    /** The parentheses of every call of a method in this file. */
    List<Integer> callsOf(Named method) {
        List<Integer> all = new ArrayList<>();
        Type its = null;
        for (Type t : types) if (t.open == method.from && t.name.equals(method.name)) its = t;
        for (int i = 0; i + 1 < words.size(); i++) {
            if (!is(i + 1, "(") || i == method.token) continue;
            boolean plain = is(i, method.name) && !(is(i - 1, ".") && !is(i - 2, "this")) && !is(next(i + 1), "{");
            boolean own = its != null && is(i, "this") && its.open < i && i < its.close;
            boolean child = false;
            if (its != null && is(i, "super")) {
                List<Type> around = typesAround(i);
                child = !around.isEmpty() && around.get(0).parents.contains(its.name);
            }
            if (plain || own || child) all.add(i + 1);
        }
        return all;
    }
}
