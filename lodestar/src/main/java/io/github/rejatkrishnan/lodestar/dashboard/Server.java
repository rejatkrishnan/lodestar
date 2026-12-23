package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.Lodestar;
import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.URLDecoder;
import java.nio.charset.Charset;
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.atomic.AtomicInteger;

/** A very small web server: the pages, the dashboard's live stream, and the addresses that take what the pages send. */
final class Server {
    interface Receiver {
        /** Takes a change. Returns what to tell the page, or null when all is well. */
        String receive(String action, String name, String value);

        /** Answers the path maker. */
        String paths(String what, Map<String, String> form) throws Refused;

        /** Answers the page about the last runs. It names one of them, or sends the log of a run itself. */
        String runs(String what, String name, String log) throws Refused;
    }

    /** Says why something was not done. */
    static final class Refused extends Exception {
        Refused(String message) {
            super(message);
        }
    }

    private static final Charset UTF8 = Charset.forName("UTF-8");
    private static final int MOST_CONNECTIONS = 24;

    /** So many bytes a page may send: a change, a whole file of code, or the log of a run. */
    private static final int CHANGE = 4096, CODE = 4 << 20, LOG = 12 << 20;

    private final ServerSocket socket;
    private final Hub hub;
    private final Receiver receiver;
    private final boolean thisComputerOnly;
    private final AtomicInteger open = new AtomicInteger();

    Server(int port, boolean thisComputerOnly, Hub hub, Receiver receiver) throws IOException {
        this.hub = hub;
        this.receiver = receiver;
        this.thisComputerOnly = thisComputerOnly;
        socket = thisComputerOnly
                ? new ServerSocket(port, 16, InetAddress.getByName("127.0.0.1")) : new ServerSocket(port, 16);
        start(this::acceptForever, "Lodestar dashboard");
    }

    private static void start(Runnable work, String name) {
        Thread t = new Thread(work, name);
        t.setDaemon(true);
        t.setPriority(Thread.MIN_PRIORITY); // the robot's loop always comes first
        t.start();
    }

    private void acceptForever() {
        while (true) {
            try {
                Socket s = socket.accept();
                if (open.get() >= MOST_CONNECTIONS) {
                    s.close();
                    continue;
                }
                open.incrementAndGet();
                start(() -> serve(s), "Lodestar dashboard page");
            } catch (IOException e) {
                if (socket.isClosed()) return;
            }
        }
    }

    private void serve(Socket s) {
        try {
            s.setSoTimeout(15000);
            s.setTcpNoDelay(true);
            InputStream in = new BufferedInputStream(s.getInputStream());
            String request = line(in);
            Map<String, String> headers = new HashMap<>();
            for (String h = line(in); !h.isEmpty(); h = line(in)) {
                int colon = h.indexOf(':');
                if (colon > 0) headers.put(h.substring(0, colon).trim().toLowerCase(Locale.US), h.substring(colon + 1).trim());
            }
            String[] parts = request.split(" ");
            if (parts.length < 2) return;
            String address = parts[1];
            int query = address.indexOf('?');
            if (query >= 0) address = address.substring(0, query);
            OutputStream out = s.getOutputStream();
            // Another web site can pretend to have the address of this computer. What it asks for then has its own name in it.
            String host = headers.getOrDefault("host", "");
            if (thisComputerOnly && !host.startsWith("localhost:") && !host.startsWith("127.0.0.1:")) {
                reply(out, "403 Forbidden", "text/plain", "Open http://localhost instead.".getBytes(UTF8));
            } else if (parts[0].equals("GET") && address.equals("/")) {
                reply(out, "200 OK", "text/html; charset=utf-8", page("dashboard.html"));
            } else if (parts[0].equals("GET") && address.equals("/paths")) {
                reply(out, "200 OK", "text/html; charset=utf-8", page("paths.html"));
            } else if (parts[0].equals("GET") && address.equals("/runs")) {
                reply(out, "200 OK", "text/html; charset=utf-8", page("runs.html"));
            } else if (parts[0].equals("GET") && address.equals("/events")) {
                stream(out);
            } else if (parts[0].equals("POST")
                    && (address.equals("/do") || address.startsWith("/paths/") || address.startsWith("/runs/"))) {
                // Browsers do not let other web sites add this header, so only our own pages can change things.
                if (!"1".equals(headers.get("x-lodestar"))) {
                    reply(out, "403 Forbidden", "text/plain", "Only the dashboard may do this.".getBytes(UTF8));
                    return;
                }
                boolean change = address.equals("/do"), log = address.equals("/runs/open");
                int length = Integer.parseInt(headers.getOrDefault("content-length", "0"));
                if (length < 0 || length > (change ? CHANGE : log ? LOG : CODE)) {
                    reply(out, "413 Too Large", "text/plain", "That is too much text.".getBytes(UTF8));
                    return;
                }
                String body = read(in, length);
                Map<String, String> form = form(log ? "" : body);
                try {
                    String answer = "ok";
                    if (change) {
                        String problem = receiver.receive(form.getOrDefault("action", ""), form.getOrDefault("name", ""),
                                form.getOrDefault("value", ""));
                        if (problem != null) throw new Refused(problem);
                    } else if (address.startsWith("/runs/")) {
                        answer = receiver.runs(address.substring("/runs/".length()), form.getOrDefault("name", ""), log ? body : "");
                    } else {
                        answer = receiver.paths(address.substring("/paths/".length()), form);
                    }
                    reply(out, "200 OK", "text/plain; charset=utf-8", answer.getBytes(UTF8));
                } catch (Refused e) {
                    reply(out, "409 Conflict", "text/plain; charset=utf-8", e.getMessage().getBytes(UTF8));
                }
            } else {
                reply(out, "404 Not Found", "text/plain", "Not found".getBytes(UTF8));
            }
        } catch (IOException | RuntimeException e) {
            // The page was closed or sent nonsense. Neither may matter to the robot.
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } finally {
            open.decrementAndGet();
            try {
                s.close();
            } catch (IOException ignored) {
                // Already closed.
            }
        }
    }

    private void stream(OutputStream out) throws IOException, InterruptedException {
        out.write(("HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\n"
                + "Connection: close\r\n\r\nretry: 700\n\n").getBytes(UTF8));
        out.flush();
        hub.watch(1);
        try {
            long seen = 0;
            StringBuilder text = new StringBuilder();
            while (true) {
                text.setLength(0);
                seen = hub.next(seen, text);
                if (text.length() == 0) text.append(": still here\n\n");
                out.write(text.toString().getBytes(UTF8));
                out.flush();
            }
        } finally {
            hub.watch(-1);
        }
    }

    private static String line(InputStream in) throws IOException {
        StringBuilder s = new StringBuilder();
        for (int c = in.read(); c >= 0 && c != '\n' && s.length() < 8192; c = in.read()) if (c != '\r') s.append((char) c);
        return s.toString();
    }

    private static String read(InputStream in, int length) throws IOException {
        byte[] body = new byte[length];
        int at = 0;
        while (at < length) {
            int n = in.read(body, at, length - at);
            if (n < 0) break;
            at += n;
        }
        return new String(body, 0, at, UTF8);
    }

    private static Map<String, String> form(String body) throws IOException {
        Map<String, String> out = new HashMap<>();
        for (String pair : body.split("&")) {
            int equals = pair.indexOf('=');
            if (equals > 0) {
                out.put(URLDecoder.decode(pair.substring(0, equals), "UTF-8"),
                        URLDecoder.decode(pair.substring(equals + 1), "UTF-8"));
            }
        }
        return out;
    }

    private static void reply(OutputStream out, String status, String type, byte[] body) throws IOException {
        out.write(("HTTP/1.1 " + status + "\r\nContent-Type: " + type + "\r\nContent-Length: " + body.length
                + "\r\nCache-Control: no-store\r\nX-Frame-Options: DENY\r\nConnection: close\r\n\r\n").getBytes(UTF8));
        out.write(body);
        out.flush();
    }

    private final Map<String, byte[]> pages = new HashMap<>();

    private synchronized byte[] page(String name) throws IOException {
        byte[] page = pages.get(name);
        if (page == null) {
            InputStream in = Server.class.getResourceAsStream("/lodestar/" + name);
            if (in == null) return "This page is missing from this build.".getBytes(UTF8);
            ByteArrayOutputStream all = new ByteArrayOutputStream();
            byte[] some = new byte[8192];
            for (int n = in.read(some); n > 0; n = in.read(some)) all.write(some, 0, n);
            in.close();
            page = new String(all.toByteArray(), UTF8).replace("{version}", Lodestar.VERSION).getBytes(UTF8);
            pages.put(name, page);
        }
        return page;
    }
}
