package pl.siarko.cli.memtest;

import pl.siarko.cli.OledText;
import processing.data.JSONObject;

import java.util.ArrayList;
import java.util.List;

/** The memory tests (robot.py memtest list) - the critical ones first */
final class Scenarios {
    /** The menu left alone: the baseline of a mode, s */
    private static final long IDLE_MS = 30_000;

    private Scenarios() {}

    static List<Scenario> all() {
        List<Scenario> list = new ArrayList<>();
        list.add(idle("hotspot"));
        list.add(idle("bluetooth"));
        list.add(idle("disabled"));
        list.add(new Scenario("oled", "hotspot", false, false,
                "every settings screen visited with the joystick (+ the Wi-Fi scan), back to the menu", Scenarios::oled));
        list.add(new Scenario("bt-scan", "bluetooth", false, false,
                "Gamepad > Pair new open 20 s, closed - 4x", Scenarios::btScan));
        for (String mode : new String[]{"hotspot", "wifi"}) {
            list.add(new Scenario("join-" + mode, mode, true, false, "the PC on the robot's link, 30 s idle",
                    c -> c.sleep(IDLE_MS)));
            list.add(new Scenario("page-" + mode, mode, true, false, "one phone: the page + the WebSocket, 60 s",
                    PhoneScenarios::page));
            list.add(new Scenario("refresh-" + mode, mode, true, false, "30 refreshes, 2 s apart (2026-10-30's failure)",
                    PhoneScenarios::refresh));
            list.add(new Scenario("drive-" + mode, mode, true, false,
                    "the phone takes control, walk mode, controlUpdate 20 Hz for 2 min, the menu again", PhoneScenarios::drive));
            list.add(new Scenario("files-" + mode, mode, true, false,
                    "with the WebSocket open: a recording downloaded, 100 KB uploaded + removed, ls, the recordings' list",
                    PhoneScenarios::files));
            list.add(new Scenario("rejoin-" + mode, mode, true, false, "the PC's Wi-Fi off / on 8x, the page each time",
                    PhoneScenarios::rejoin));
        }
        list.add(new Scenario("margin-burst", "hotspot", true, true,
                "10 pages at once (60 connections), 10 rounds without a pause", PhoneScenarios::burst));
        list.add(new Scenario("margin-slow", "hotspot", true, true,
                "a recording read at 2 KB/s while refreshing", PhoneScenarios::slow));
        return list;
    }

    private static Scenario idle(String mode) {
        return new Scenario("idle-" + mode, mode, false, false, "booted into " + mode + ", 30 s in the menu",
                c -> c.sleep(IDLE_MS));
    }

    /** The settings' screens one after another; each one's title checked */
    private static void oled(Scenario.Context c) throws MemTestException {
        Board b = c.board;
        b.openSettings();
        expectTitle(b.open("Connection", false), "Connection");
        expectTitle(b.open("Hotspot", false), "Hotspot");
        b.back();
        expectTitle(b.open("Network", false), "Network");
        JSONObject u = b.open("Scan networks", true);
        // the scan: a busy screen, then the networks found (or a toast "No networks")
        long end = System.currentTimeMillis() + 20_000;
        while (u.getString("kind", "").equals("busy") && System.currentTimeMillis() < end) {
            c.sleep(500);
            u = b.ui();
        }
        if (u.getString("kind", "").equals("busy")) {
            c.fail("the Wi-Fi scan did not finish in 20 s");
            b.back();
        } else if (u.getString("title", "").equals("Networks")) {
            b.back();
        }
        b.back();   // Network -> Connection
        expectTitle(b.open("Status", false), "Status");
        scrollText(b);
        b.back();
        b.back();   // Connection -> Settings
        for (String screen : new String[]{"Battery", "Display"}) {
            expectTitle(b.open(screen, false), screen);
            b.back();
        }
        for (String screen : new String[]{"Info", "LED guide"}) {
            expectTitle(b.open(screen, false), screen);
            scrollText(b);
            b.back();
        }
        b.toMenu();
    }

    /** Gamepad > Pair new: the scan runs while the list is shown */
    private static void btScan(Scenario.Context c) throws MemTestException {
        Board b = c.board;
        b.openSettings();
        expectTitle(b.open("Connection", false), "Connection");
        expectTitle(b.open("Gamepad", false), "Gamepad");
        for (int i = 0; i < 4; i++) {
            expectTitle(b.open("Pair new", true), "Pair a pad");
            c.sleep(20_000);
            b.back();
        }
        b.toMenu();
    }

    private static void scrollText(Board b) {
        for (int i = 0; i < 15; i++) {
            b.press("down");
        }
    }

    private static void expectTitle(JSONObject ui, String part) throws MemTestException {
        if (!ui.getString("title", "").contains(part)) {
            throw new MemTestException("expected the screen \"" + part + "\", it is: " + OledText.format(ui));
        }
    }
}
