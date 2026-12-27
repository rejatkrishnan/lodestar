package io.github.rejatkrishnan.lodestar.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.Map;
import org.junit.Before;
import org.junit.Test;

/** The web server on the robot: it serves its pages, and only takes changes from them. */
public class ServerTest {
    private int port;
    private String lastChange = "", lastCode = "", lastRun = "";

    @Before
    public void start() throws IOException {
        takePort();
        serve(true, "No.");
    }

    private void takePort() throws IOException {
        try (ServerSocket free = new ServerSocket(0)) {
            port = free.getLocalPort();
        }
    }

    /** @param no what it answers when it doesn't like something */
    private void serve(boolean thisComputerOnly, String no) throws IOException {
        new Server(port, thisComputerOnly, new Pages(null), new Hub(), new Server.Receiver() {
            @Override
            public String receive(String action, String name, String value) {
                lastChange = action + " " + name + " " + value;
                return name.equals("bad") ? no : null;
            }

            @Override
            public String paths(String what, Map<String, String> form) throws Server.Refused {
                if (!what.equals("look")) throw new Server.Refused("Not that.");
                return lastCode = form.get("code");
            }

            @Override
            public String runs(String what, String name, String log) throws Server.Refused {
                if (name.equals("gone")) throw new Server.Refused("It is gone.");
                return lastRun = what + " " + name + " " + log;
            }
        });
    }

    /** Sends a request and returns the whole answer. */
    private String ask(String request, String headers, String body) throws IOException {
        try (Socket s = new Socket("127.0.0.1", port)) {
            byte[] bytes = body.getBytes(StandardCharsets.UTF_8);
            s.getOutputStream().write((request + " HTTP/1.1\r\n" + headers + "Content-Length: " + bytes.length + "\r\n\r\n").getBytes());
            s.getOutputStream().write(bytes);
            return answer(s);
        }
    }

    private static String answer(Socket s) throws IOException {
        ByteArrayOutputStream all = new ByteArrayOutputStream();
        InputStream in = s.getInputStream();
        for (int c = in.read(); c >= 0; c = in.read()) all.write(c);
        return new String(all.toByteArray(), StandardCharsets.UTF_8);
    }

    private String fromPage(String address, String body) throws IOException {
        return ask("POST " + address, "Host: localhost:" + port + "\r\nX-Lodestar: 1\r\n", body);
    }

    @Test
    public void servesItsPages() throws IOException {
        String here = "Host: localhost:" + port + "\r\n";
        assertTrue(ask("GET /", here, "").contains("<title>Lodestar dashboard</title>"));
        assertTrue(ask("GET /paths?x=1", here, "").contains("<title>Lodestar paths</title>"));
        assertTrue(ask("GET /runs", here, "").contains("<title>Lodestar runs</title>"));
        assertTrue(ask("GET /robot", here, "").startsWith("HTTP/1.1 404"));
    }

    @Test
    public void takesWhatThePagesSend() throws IOException {
        assertTrue(fromPage("/do", "action=set&name=Driving.Grip&value=0.7").startsWith("HTTP/1.1 200"));
        assertEquals("set Driving.Grip 0.7", lastChange);
        assertTrue(fromPage("/do", "action=set&name=bad").endsWith("No."));
        String code = "Path p = Path.from(1, 2, 3); // 50% & \u00e4 \u20ac + \"x\"\n";
        String answer = fromPage("/paths/look", "file=&code=" + java.net.URLEncoder.encode(code, "UTF-8"));
        assertEquals(code, lastCode);
        assertTrue(answer.startsWith("HTTP/1.1 200") && answer.endsWith(code));
        assertTrue(fromPage("/paths/eat", "").startsWith("HTTP/1.1 409"));
        assertTrue(fromPage("/runs/look", "name=2026-12-23-10-28-11-RED-run").startsWith("HTTP/1.1 200"));
        assertEquals("look 2026-12-23-10-28-11-RED-run ", lastRun);
        assertTrue(fromPage("/runs/read", "name=gone").endsWith("It is gone."));
        // A log comes just as it is, and may be much longer than a file of code.
        String log = "seconds,x\n1,2 & \"3%20\"\n" + new String(new char[5000000]).replace('\0', '7');
        assertTrue(fromPage("/runs/open", log).startsWith("HTTP/1.1 200"));
        assertEquals("open  " + log, lastRun);
    }

    @Test
    public void takesNothingFromOtherWebSites() throws IOException {
        assertTrue("without the header only our pages send",
                ask("POST /do", "Host: localhost:" + port + "\r\n", "action=stop").startsWith("HTTP/1.1 403"));
        assertTrue("a site that pretends to be this computer",
                ask("GET /", "Host: example.com:" + port + "\r\n", "").startsWith("HTTP/1.1 403"));
        assertTrue(ask("POST /paths/look", "Host: example.com\r\nX-Lodestar: 1\r\n", "code=1").startsWith("HTTP/1.1 403"));
        assertTrue(ask("POST /runs/read", "Host: localhost:" + port + "\r\n", "name=1").startsWith("HTTP/1.1 403"));
        assertEquals("", lastChange + lastCode + lastRun);
    }

    /** On a robot, everybody in its Wi-Fi may open the pages, but only by the robot's address, which no web site can pretend to have. */
    @Test
    public void aRobotIsOpenedByItsAddress() throws IOException {
        takePort(); // on a Mac, a server for this computer only and one for everybody can have the same port, and then the first one answers
        serve(false, "No.");
        for (String name : new String[] {"192.168.43.1:" + port, "localhost:" + port, "[fe80::1]:" + port, "192.168.49.1"}) {
            assertTrue(name, ask("GET /", "Host: " + name + "\r\n", "").startsWith("HTTP/1.1 200"));
        }
        assertTrue(ask("GET /", "Host: example.com:" + port + "\r\n", "").endsWith("Open http://192.168.43.1:" + port + " instead."));
        assertTrue(ask("POST /do", "Host: example.com\r\nX-Lodestar: 1\r\n", "action=set&name=a&value=1").startsWith("HTTP/1.1 403"));
        assertEquals("", lastChange);
    }

    /** A newer version, uploaded with OnBot Java, begins while the older one still runs in the same app. */
    @Test(timeout = 10000)
    public void theNewestOneAnswers() throws IOException {
        try (Socket page = new Socket("127.0.0.1", port)) {
            page.getOutputStream().write(("GET /events HTTP/1.1\r\nHost: localhost:" + port + "\r\n\r\n").getBytes());
            assertEquals('H', page.getInputStream().read());
            assertTrue(fromPage("/do", "action=set&name=bad").endsWith("No."));
            serve(true, "Not here.");
            assertTrue(fromPage("/do", "action=set&name=bad").endsWith("Not here."));
            // A page that is open loses the older one, and then finds the newer one by itself.
            while (page.getInputStream().read() >= 0) { }
        }
    }

    /**
     * Whoever is refused hears why, also if the answer is ready before the rest of the question has arrived. If the server hung up then, a Mac would
     * now and then say "Connection reset" and nothing else.
     */
    @Test(timeout = 20000)
    public void saysWhyItRefuses() throws IOException {
        String here = "Host: localhost:" + port + "\r\n", ours = here + "X-Lodestar: 1\r\n";
        byte[] some = new byte[1000];
        String[][] refused = {
            {"POST /do", ours, "That is too much text."},
            {"POST /do", here, "Only the dashboard may do this."},
            {"POST /do", "Host: example.com\r\nX-Lodestar: 1\r\n", "Open http://localhost:" + port + " instead."},
            {"POST /robot", ours, "Not found"},
        };
        for (String[] each : refused) {
            assertTrue(each[2], ask(each[0], each[1], new String(new char[300000])).endsWith(each[2]));
            try (Socket s = new Socket("127.0.0.1", port)) {
                s.getOutputStream().write((each[0] + " HTTP/1.1\r\n" + each[1] + "Content-Length: 300000\r\n\r\n").getBytes());
                assertTrue(each[2], answer(s).endsWith(each[2]));
                for (int i = 0; i < 300; i++) s.getOutputStream().write(some);
            }
        }
        assertEquals("", lastChange);
    }

    @Test
    public void refusesTooMuchText() throws IOException {
        String headers = "Host: localhost:" + port + "\r\nX-Lodestar: 1\r\n";
        try (Socket s = new Socket("127.0.0.1", port)) {
            s.getOutputStream().write(("POST /paths/look HTTP/1.1\r\n" + headers + "Content-Length: 99999999\r\n\r\n").getBytes());
            byte[] first = new byte[12];
            assertEquals(12, s.getInputStream().read(first));
            assertEquals("HTTP/1.1 413", new String(first));
        }
        assertTrue(fromPage("/do", new String(new char[5000]).replace('\0', 'a')).startsWith("HTTP/1.1 413"));
    }
}
