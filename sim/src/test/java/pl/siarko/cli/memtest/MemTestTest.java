package pl.siarko.cli.memtest;

import org.junit.jupiter.api.Test;
import processing.data.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

/** The memory tests' host-side parts: the PC's Wi-Fi commands, the page's assets, the judge, the heap monitor */
class MemTestTest {

    /** A fake nmcli: two devices, the Wi-Fi on the user's network; every command recorded */
    static final class FakeNm implements WifiHost.Runner {
        final List<List<String>> commands = new ArrayList<>();

        @Override
        public String run(List<String> args) {
            commands.add(args);
            if (args.equals(List.of("-t", "-f", "DEVICE,TYPE", "device"))) {
                return "enp13s0:ethernet\nwlp14s0:wifi\ndocker0:bridge\n";
            }
            if (args.contains("GENERAL.CONNECTION")) {
                return "Home net\n";
            }
            return "Device 'wlp14s0' successfully activated.";
        }
    }

    @Test
    void wifiCommandsOnlyTouchTheWifiDevice() throws Exception {
        FakeNm nm = new FakeNm();
        WifiHost w = WifiHost.open(nm);
        assertEquals("wlp14s0", w.device());
        w.join("H2S_HEX", "secret");
        w.leave();
        w.startHotspot("hexapod-memtest", "pass1234x");
        w.restore();
        for (List<String> c : nm.commands) {
            if (c.get(0).equals("-t")) {
                continue;   // the read-only queries at the start
            }
            assertFalse(c.contains("enp13s0") || c.contains("docker0"), "touched another device: " + c);
            if (c.get(0).equals("device")) {
                assertTrue(c.contains("wlp14s0"), "a device command without the Wi-Fi device: " + c);
            } else {
                assertEquals("connection", c.get(0));
                assertTrue(c.get(2).equals(WifiHost.HOTSPOT_PROFILE) || c.get(2).equals("Home net"), c.toString());
            }
        }
        // put back: our hotspot deleted, the user's network up again on the Wi-Fi device
        assertTrue(nm.commands.contains(List.of("connection", "delete", WifiHost.HOTSPOT_PROFILE)));
        assertEquals(List.of("connection", "up", "Home net", "ifname", "wlp14s0"), nm.commands.get(nm.commands.size() - 1));
    }

    @Test
    void noWifiDeviceIsAnError() {
        WifiHost.Runner nm = args -> args.contains("DEVICE,TYPE") ? "enp13s0:ethernet\n" : "";
        assertThrows(MemTestException.class, () -> WifiHost.open(nm));
    }

    @Test
    void pageAssetsAsTheBrowserLoadsThem() {
        String html = """
                <link rel="stylesheet" href="style.css">
                <script src="assets/js/joy.js" language="JavaScript"></script>
                <a href="https://example.com/x.js">x</a>
                <script src="/assets/js/main.js" type="text/javascript"></script>
                """;
        assertEquals(List.of("style.css", "assets/js/joy.js", "assets/js/main.js"), PhoneClient.assets(html));
    }

    private static JSONObject state(int free, int block, int fails, long uptime, String... problems) {
        JSONObject d = new JSONObject().setInt("heap8Kb", free).setInt("heapLargestKb", block).setInt("heapMinKb", free - 1)
                .setInt("heapFails", fails).setInt("overruns", 1).setLong("uptimeS", uptime)
                .setJSONArray("stackFreeB", processing.data.JSONArray.parse("[4000," + (free > 10 ? 3000 : 900) + ",-1,7000,1800]"));
        if (problems.length > 0) {
            processing.data.JSONArray p = new processing.data.JSONArray();
            for (String s : problems) {
                p.append(s);
            }
            d.setJSONArray("problems", p);
        }
        return new JSONObject().setString("type", "robotState").setJSONObject("data", d);
    }

    @Test
    void monitorAndJudge() {
        HeapMonitor m = new HeapMonitor();
        m.start();
        m.accept(state(20, 0, 0, 10));          // the block not measured yet: not counted
        m.accept(state(14, 9, 0, 11));
        m.accept(state(18, 12, 0, 12, "restarted"));
        HeapMonitor.Summary s = m.stop();
        assertEquals(14, s.minFreeKb());
        assertEquals(9, s.minBlockKb());
        assertEquals(Set.of("restarted"), s.problems());
        Limits limits = Limits.of(JSONObject.parse("{\"default\":{\"minFreeKb\":12},\"scenarios\":{\"x\":{\"minBlockKb\":10}}}"));
        assertTrue(limits.judge("y", s, List.of()).isEmpty(), "restarted alone is not a failure");
        assertEquals(List.of("largest block 9 KB < 10"), limits.judge("x", s, List.of()));

        m.start();
        m.accept(state(14, 9, 0, 50));
        m.accept(state(5, 3, 2, 51, "lowMemory", "wifiStarved"));
        m.accept(state(30, 20, 0, 2));          // the uptime went back: a restart
        List<String> why = limits.judge("y", m.stop(), List.of("HTTP 500"));
        assertTrue(why.contains("HTTP 500"));
        assertTrue(why.contains("the board restarted 1x"));
        assertTrue(why.stream().anyMatch(w -> w.startsWith("2 failed allocations")));
        assertTrue(why.contains("free heap 5 KB < 12"));
        assertTrue(why.contains("problem lowMemory"));
        assertTrue(why.contains("problem wifiStarved"));
        assertTrue(why.contains("web stack: 900 B left < 1024"), why.toString());
        assertFalse(why.stream().anyMatch(w -> w.startsWith("blackbox")), "no such task (-1): not judged");
    }
}
