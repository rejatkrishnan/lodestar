package io.github.rejatkrishnan.lodestar.dashboard;

/** Writes JSON quickly. The robot has slow storage and a small processor, so this avoids String.format. */
final class Json {
    private final StringBuilder out = new StringBuilder(2048);
    private boolean comma;

    Json open() {
        separate();
        out.append('{');
        comma = false;
        return this;
    }

    Json close() {
        out.append('}');
        comma = true;
        return this;
    }

    Json openList() {
        separate();
        out.append('[');
        comma = false;
        return this;
    }

    Json closeList() {
        out.append(']');
        comma = true;
        return this;
    }

    Json key(String name) {
        separate();
        quote(name);
        out.append(':');
        comma = false;
        return this;
    }

    Json text(String value) {
        separate();
        quote(value == null ? "" : value);
        comma = true;
        return this;
    }

    Json flag(boolean value) {
        separate();
        out.append(value);
        comma = true;
        return this;
    }

    /** A number with at most four decimals. */
    Json number(double value) {
        separate();
        comma = true;
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            out.append("null");
            return this;
        }
        if (Math.abs(value) > 1e12) {
            out.append(value);
            return this;
        }
        long scaled = Math.round(value * 10000);
        if (scaled < 0) {
            out.append('-');
            scaled = -scaled;
        }
        out.append(scaled / 10000);
        long part = scaled % 10000;
        if (part != 0) {
            out.append('.');
            for (long digit = 1000; digit > 0 && part > 0; digit /= 10) {
                out.append((char) ('0' + part / digit));
                part %= digit;
            }
        }
        return this;
    }

    private void separate() {
        if (comma) out.append(',');
    }

    private void quote(String s) {
        out.append('"');
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            if (c == '"' || c == '\\') out.append('\\').append(c);
            else if (c == '\n') out.append("\\n");
            else if (c < ' ' || c == '<') out.append("\\u00").append(Character.forDigit(c >> 4, 16)).append(Character.forDigit(c & 15, 16));
            else out.append(c);
        }
        out.append('"');
    }

    @Override
    public String toString() {
        return out.toString();
    }
}
