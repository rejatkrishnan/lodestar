package io.github.rejatkrishnan.lodestar.dashboard;

import java.io.BufferedInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.BindException;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.URLDecoder;
import java.nio.charset.Charset;
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.regex.Pattern;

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

    /** The name of the thread that waits for browsers. Never change it, see {@link #endAll}. */
    private static final String DOOR = "Lodestar dashboard";

    /** What browsers may call this computer, and a robot. */
    private static final Pattern THIS_COMPUTER = Pattern.compile("(localhost|127\\.0\\.0\\.1)(:\\d+)?");
    private static final Pattern NUMBERS = Pattern.compile("(localhost|[\\d.]+|\\[[\\da-fA-F:]+])(:\\d+)?");

    /** So many bytes a page may send: a change, a whole file of code, or the log of a run. */
    private static final int CHANGE = 4096, CODE = 4 << 20, LOG = 12 << 20;

    private final ServerSocket socket;
    private final Hub hub;
    private final Receiver receiver;
    private final Pages pages;
    private final boolean thisComputerOnly;
    private final AtomicInteger open = new AtomicInteger();

    Server(int port, boolean thisComputerOnly, Pages pages, Hub hub, Receiver receiver) throws IOException {
        this.hub = hub;
        this.receiver = receiver;
        this.pages = pages;
        this.thisComputerOnly = thisComputerOnly;
        ServerSocket made;
        try {
            made = listen(port, thisComputerOnly);
        } catch (BindException e) {
            if (!endAll()) throw e; // there was none, so some other program has the port
            made = listen(port, thisComputerOnly);
        }
        socket = made;
        start(new Door());
    }

    private static ServerSocket listen(int port, boolean thisComputerOnly) throws IOException {
        return thisComputerOnly ? new ServerSocket(port, 16, InetAddress.getByName("127.0.0.1")) : new ServerSocket(port, 16);
    }

    private static void start(Thread t) {
        t.setDaemon(true);
        t.setPriority(Thread.MIN_PRIORITY); // the robot's loop always comes first
        t.start();
    }

    /** Waits for browsers. Whoever interrupts this thread ends the server. */
    private final class Door extends Thread {
        Door() {
            super(DOOR);
        }

        @Override
        public void run() {
            acceptForever();
        }

        @Override
        public void interrupt() {
            try {
                socket.close();
            } catch (IOException ignored) {
                // Then it stays open, and the newer one has to do without the port.
            }
            super.interrupt();
        }
    }

    /**
     * Ends the server, also if it belongs to another copy of this library in the same app. There is one after a team has uploaded a newer version
     * with OnBot Java: the older one runs on until the app starts anew. The two know nothing of each other's classes, but both know threads.
     *
     * @return whether there was one
     */
    static boolean endAll() {
        ThreadGroup all = Thread.currentThread().getThreadGroup();
        while (all.getParent() != null) all = all.getParent();
        Thread[] threads = new Thread[2 * all.activeCount() + 20];
        int count = all.enumerate(threads);
        boolean found = false;
        for (int i = 0; i < count; i++) {
            if (!threads[i].getName().equals(DOOR)) continue;
            found = true;
            threads[i].interrupt();
            try {
                threads[i].join(1000);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return false;
            }
        }
        return found;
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
                start(new Thread(() -> serve(s), "Lodestar dashboard page"));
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
            boolean change = address.equals("/do"), log = address.equals("/runs/open");
            long rest = Long.parseLong(headers.getOrDefault("content-length", "0")); // so many bytes are still to come
            // Another web site can pretend to have the address of this computer or robot. What it asks for then has its own name in it.
            String host = headers.getOrDefault("host", "");
            if (!(thisComputerOnly ? THIS_COMPUTER : NUMBERS).matcher(host).matches()) {
                String right = "Open http://" + (thisComputerOnly ? "localhost" : "192.168.43.1") + ":" + socket.getLocalPort() + " instead.";
                reply(out, "403 Forbidden", "text/plain", right.getBytes(UTF8));
            } else if (parts[0].equals("GET") && address.equals("/")) {
                reply(out, "200 OK", "text/html; charset=utf-8", pages.read("dashboard.html"));
            } else if (parts[0].equals("GET") && address.equals("/paths")) {
                reply(out, "200 OK", "text/html; charset=utf-8", pages.read("paths.html"));
            } else if (parts[0].equals("GET") && address.equals("/runs")) {
                reply(out, "200 OK", "text/html; charset=utf-8", pages.read("runs.html"));
            } else if (parts[0].equals("GET") && address.equals("/events")) {
                stream(out);
            } else if (!parts[0].equals("POST") || !(change || address.startsWith("/paths/") || address.startsWith("/runs/"))) {
                reply(out, "404 Not Found", "text/plain", "Not found".getBytes(UTF8));
            } else if (!"1".equals(headers.get("x-lodestar"))) {
                // Browsers do not let other web sites add this header, so only our own pages can change things.
                reply(out, "403 Forbidden", "text/plain", "Only the dashboard may do this.".getBytes(UTF8));
            } else if (rest < 0 || rest > (change ? CHANGE : log ? LOG : CODE)) {
                reply(out, "413 Too Large", "text/plain", "That is too much text.".getBytes(UTF8));
            } else {
                String body = read(in, (int) rest);
                rest = 0;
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
            }
            if (rest > 0) {
                // The page may still be sending. If this hung up now, the answer could get lost, and the page would only see a broken connection.
                s.shutdownOutput();
                s.setSoTimeout(2000);
                ignore(in, Math.min(rest, LOG));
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
            while (!socket.isClosed()) {
                text.setLength(0);
                seen = hub.next(seen, text);
                if (text.length() == 0) text.append(": still here\n\n");
                out.write(text.toString().getBytes(UTF8));
                out.flush();
            }
            text.setLength(0); // whoever has ended the server may have said why
            hub.newer(seen, text);
            out.write(text.toString().getBytes(UTF8));
            out.flush();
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

    private static void ignore(InputStream in, long bytes) throws IOException {
        byte[] some = new byte[8192];
        while (bytes > 0) {
            int n = in.read(some, 0, (int) Math.min(bytes, some.length));
            if (n < 0) return;
            bytes -= n;
        }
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
}
