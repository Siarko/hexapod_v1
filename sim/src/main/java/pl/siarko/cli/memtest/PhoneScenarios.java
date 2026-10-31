package pl.siarko.cli.memtest;

import pl.siarko.sketch.io.RobotProtocol;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/** The scenarios with the PC playing the phone over Wi-Fi (Scenarios: page, refresh, drive, files, rejoin, margin-*) */
final class PhoneScenarios {
    /** The app's controlUpdate period, ms */
    private static final long CONTROL_MS = 50;

    private PhoneScenarios() {}

    /** One phone opens the app and watches the robot for a minute */
    static void page(Scenario.Context c) throws MemTestException {
        try (PhoneClient phone = new PhoneClient(c.robotIp, c)) {
            phone.loadPage();
            if (!phone.openWebSocket()) {
                return;
            }
            c.sleep(60_000);
            expectStates(c, phone, 60);
        }
    }

    /** The page reloaded again and again (what broke the Wi-Fi on 2026-10-30) */
    static void refresh(Scenario.Context c) throws MemTestException {
        try (PhoneClient phone = new PhoneClient(c.robotIp, c)) {
            for (int i = 0; i < 30; i++) {
                phone.loadPage();
                phone.openWebSocket();
                c.sleep(2000);
                phone.drop();
            }
            // the robot still serves one phone well after it
            c.sleep(3000);
            phone.loadPage();
            if (phone.openWebSocket()) {
                c.sleep(10_000);
                expectStates(c, phone, 10);
            }
        }
    }

    /** The phone takes control, walk mode (the servo outputs driven - the battery is unplugged), 2 min of walking */
    static void drive(Scenario.Context c) throws MemTestException {
        try (PhoneClient phone = new PhoneClient(c.robotIp, c)) {
            phone.loadPage();
            if (!phone.openWebSocket()) {
                return;
            }
            RobotProtocol.ControlUpdate control = new RobotProtocol.ControlUpdate();
            ScheduledExecutorService timer = Executors.newSingleThreadScheduledExecutor();
            long start = System.currentTimeMillis();
            timer.scheduleAtFixedRate(() -> {
                // the sticks swept slowly: forward / turn / sideways
                double t = (System.currentTimeMillis() - start) / 1000.0;
                control.leftY = (int) (60 * Math.sin(t / 7));
                control.leftX = (int) (40 * Math.sin(t / 11));
                control.rightX = (int) (30 * Math.sin(t / 5));
                phone.send(RobotProtocol.controlUpdate(control, System.currentTimeMillis()));
            }, 0, CONTROL_MS, TimeUnit.MILLISECONDS);
            try {
                if (!waitFor(() -> phone.token() == 1, 5000)) {
                    c.fail("the phone did not get the control token");
                    return;
                }
                phone.send(RobotProtocol.setMode("walk"));
                if (!waitFor(() -> phone.mode().equals("walk"), 10_000)) {
                    c.fail("walk mode not reached (mode " + phone.mode() + ")");
                    return;
                }
                control.active = true;   // stand up and walk
                c.sleep(120_000);
                control.active = false;  // lie down
                c.sleep(12_000);
                phone.send(RobotProtocol.setMode("menu"));
                if (!waitFor(() -> phone.mode().equals("menu"), 5000)) {
                    c.fail("the menu not reached after walking");
                }
            } finally {
                timer.shutdownNow();
            }
        }
    }

    /** The file API while the app is open */
    static void files(Scenario.Context c) throws MemTestException {
        try (PhoneClient phone = new PhoneClient(c.robotIp, c)) {
            phone.loadPage();
            phone.openWebSocket();
            byte[] list = phone.get("/api/blackbox");
            String biggest = null;
            if (list != null) {
                JSONArray recordings = JSONArray.parse(new String(list, StandardCharsets.UTF_8));
                int best = 0;
                for (int i = 0; recordings != null && i < recordings.size(); i++) {
                    JSONObject r = recordings.getJSONObject(i);
                    int size = r.getInt("size", 0);
                    if (!r.getBoolean("recording", false) && size > best && size <= 2_000_000) {
                        best = size;
                        biggest = r.getString("name");
                    }
                }
            }
            if (biggest != null) {
                phone.get("/api/file?path=/blackbox/" + biggest);
            }
            phone.get("/api/ls?path=/");
            byte[] data = new byte[100 * 1024];
            new java.util.Random(1).nextBytes(data);
            phone.post("/api/mkdir?path=/memtest");
            phone.put("/api/file?path=/memtest/upload.bin", data);
            byte[] back = phone.get("/api/file?path=/memtest/upload.bin");
            if (back != null && !java.util.Arrays.equals(back, data)) {
                c.fail("the uploaded file came back different (" + back.length + " bytes)");
            }
            phone.delete("/api/file?path=/memtest/upload.bin");
            phone.delete("/api/file?path=/memtest");
            c.sleep(5000);
            expectStates(c, phone, 5);
        }
    }

    /** The phone leaving the Wi-Fi and coming back (a station gone without closing anything) */
    static void rejoin(Scenario.Context c) throws MemTestException {
        try (PhoneClient phone = new PhoneClient(c.robotIp, c)) {
            for (int i = 0; i < 8; i++) {
                phone.loadPage();
                phone.openWebSocket();
                c.sleep(3000);
                if (c.wifi != null && c.apName != null) {
                    c.wifi.leave();     // gone without a goodbye
                    phone.drop();
                    c.sleep(4000);
                    c.wifi.join(c.apName, c.apPass);
                } else {
                    phone.drop();       // wifi mode: the robot is the station - only the phone's sockets go
                    c.sleep(4000);
                }
                waitReachable(c.robotIp, 20_000);
            }
            phone.loadPage();
            if (phone.openWebSocket()) {
                c.sleep(5000);
                expectStates(c, phone, 5);
            }
        }
    }

    /** Margin: ten phones' worth of page loads at once, no pauses */
    static void burst(Scenario.Context c) {
        List<PhoneClient> phones = new ArrayList<>();
        try {
            for (int i = 0; i < 10; i++) {
                phones.add(new PhoneClient(c.robotIp, c));
            }
            for (int round = 0; round < 10; round++) {
                List<Thread> threads = new ArrayList<>();
                for (PhoneClient p : phones) {
                    Thread t = new Thread(p::loadPage);
                    t.start();
                    threads.add(t);
                }
                for (Thread t : threads) {
                    try {
                        t.join(30_000);
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                    }
                }
                phones.forEach(PhoneClient::drop);
            }
        } finally {
            phones.forEach(PhoneClient::close);
        }
    }

    /** Margin: a slow reader holds the robot's send buffers while the page is reloaded */
    static void slow(Scenario.Context c) throws MemTestException {
        try (PhoneClient reader = new PhoneClient(c.robotIp, c); PhoneClient phone = new PhoneClient(c.robotIp, c)) {
            Thread slow = new Thread(() -> reader.getSlowly("/assets/js/main.js", 2048));
            slow.start();
            for (int i = 0; i < 8; i++) {
                phone.loadPage();
                phone.openWebSocket();
                c.sleep(1500);
                phone.drop();
            }
            try {
                slow.join(30_000);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }

    private static void expectStates(Scenario.Context c, PhoneClient phone, int seconds) {
        // robotState every 200 ms to the controller, every second to an observer (the app before it controls)
        if (phone.states() < seconds / 2) {
            c.fail("only " + phone.states() + " robotState in " + seconds + " s on the WebSocket");
        }
    }

    static boolean waitFor(java.util.function.BooleanSupplier ok, long timeoutMs) {
        long end = System.currentTimeMillis() + timeoutMs;
        while (System.currentTimeMillis() < end) {
            if (ok.getAsBoolean()) {
                return true;
            }
            Board.sleep(100);
        }
        return ok.getAsBoolean();
    }

    /** The robot's web server answers a TCP connection */
    static void waitReachable(String ip, long timeoutMs) throws MemTestException {
        long end = System.currentTimeMillis() + timeoutMs;
        while (System.currentTimeMillis() < end) {
            try (java.net.Socket s = new java.net.Socket()) {
                s.connect(new java.net.InetSocketAddress(ip, 80), 2000);
                return;
            } catch (java.io.IOException e) {
                Board.sleep(1000);
            }
        }
        throw new MemTestException("the robot's web server at " + ip + " not reachable in " + timeoutMs / 1000 + " s");
    }
}
