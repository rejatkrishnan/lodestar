package io.github.rejatkrishnan.lodestar.dashboard;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.SocketException;

/** Gives the dashboard's pages an address that nobody else on this computer uses, and opens them. */
public final class TestPort {
    private TestPort() {}

    public static void take() throws IOException {
        try (ServerSocket free = new ServerSocket(0)) {
            Dashboard.port = free.getLocalPort();
        }
    }

    public static void giveBack() {
        Dashboard.close();
        Dashboard.port = Dashboard.PORT;
    }

    /** What the page hears first when somebody opens it, or null if there is no page. */
    static Socket listen() throws IOException {
        Socket page = new Socket("127.0.0.1", Dashboard.port);
        page.setSoTimeout(20000);
        page.getOutputStream().write(("GET /events HTTP/1.1\r\nHost: localhost:" + Dashboard.port + "\r\n\r\n").getBytes());
        return page;
    }

    /** Whether somebody who opens the page gets it. */
    public static boolean isOpen() throws IOException {
        try (Socket page = new Socket("127.0.0.1", Dashboard.port)) {
            page.getOutputStream().write(("GET / HTTP/1.1\r\nHost: localhost:" + Dashboard.port + "\r\n\r\n").getBytes());
            String answer = new BufferedReader(new InputStreamReader(page.getInputStream())).readLine();
            return answer != null && answer.contains("200 OK");
        } catch (SocketException e) { // nobody is there, or not any more
            return false;
        }
    }
}
