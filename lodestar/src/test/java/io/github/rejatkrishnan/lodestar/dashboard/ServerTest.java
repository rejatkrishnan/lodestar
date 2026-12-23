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
        try (ServerSocket free = new ServerSocket(0)) {
            port = free.getLocalPort();
        }
        new Server(port, true, new Hub(), new Server.Receiver() {
            @Override
            public String receive(String action, String name, String value) {
                lastChange = action + " " + name + " " + value;
                return name.equals("bad") ? "No." : null;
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
            ByteArrayOutputStream all = new ByteArrayOutputStream();
            InputStream in = s.getInputStream();
            for (int c = in.read(); c >= 0; c = in.read()) all.write(c);
            return new String(all.toByteArray(), StandardCharsets.UTF_8);
        }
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
