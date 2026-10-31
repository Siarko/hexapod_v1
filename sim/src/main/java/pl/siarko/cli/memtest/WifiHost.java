package pl.siarko.cli.memtest;

import java.util.ArrayList;
import java.util.List;

/**
 * The PC's Wi-Fi card for the memory tests (NetworkManager, nmcli): joins the robot's hotspot, or starts a hotspot of
 * its own for the robot to join (the robot's wifi mode). Only ever the Wi-Fi device (every device command with its
 * `ifname`) and only Wi-Fi connections: the robot's network, our own `hexapod-test` profile and the one the card had
 * before - never ethernet or anything else (user, 2026-10-31). restore() puts the card back as it was.
 */
final class WifiHost {
    static final String HOTSPOT_PROFILE = "hexapod-test";
    private static final long JOIN_MS = 45_000;

    /** Runs nmcli with these arguments; @return its output, null = it failed (the tests swap it) */
    interface Runner {
        String run(List<String> args);
    }

    private final Runner runner;
    private final String device;
    /** The connection the card had at the start ("" = none) */
    private final String before;
    private boolean hotspotMade = false;

    private WifiHost(Runner runner, String device, String before) {
        this.runner = runner;
        this.device = device;
        this.before = before;
    }

    /** The first Wi-Fi device and what it is connected to now */
    static WifiHost open(Runner runner) throws MemTestException {
        String devices = runner.run(List.of("-t", "-f", "DEVICE,TYPE", "device"));
        String device = null;
        for (String line : devices == null ? new String[0] : devices.split("\n")) {
            String[] f = line.split(":");
            if (f.length >= 2 && f[1].equals("wifi")) {
                device = f[0];
                break;
            }
        }
        if (device == null) {
            throw new MemTestException("no Wi-Fi device on this PC (nmcli device)");
        }
        String c = runner.run(List.of("-t", "-g", "GENERAL.CONNECTION", "device", "show", device));
        String before = c == null ? "" : c.trim();
        return new WifiHost(runner, device, before.equals("--") ? "" : before);
    }

    static WifiHost open() throws MemTestException {
        return open(WifiHost::nmcli);
    }

    String device() {
        return device;
    }

    /** Joins the robot's hotspot (retries while the robot's AP comes up) */
    void join(String ssid, String password) throws MemTestException {
        long end = System.currentTimeMillis() + JOIN_MS;
        String last = "";
        while (System.currentTimeMillis() < end) {
            nm("device", "wifi", "rescan", "ifname", device, "ssid", ssid);
            String r = nm("device", "wifi", "connect", ssid, "password", password, "ifname", device);
            if (r != null && r.contains("successfully")) {
                return;
            }
            last = r == null ? "nmcli failed" : r.trim();
            Board.sleep(2000);
        }
        throw new MemTestException("the PC could not join " + ssid + " in " + JOIN_MS / 1000 + " s (" + last + ")");
    }

    /** The PC off the Wi-Fi it is on (the card stays up) */
    void leave() {
        nm("device", "disconnect", device);
    }

    /** A hotspot of our own (2.4 GHz - the ESP32's band) for the robot to join; the PC is 10.42.0.1 */
    void startHotspot(String ssid, String password) throws MemTestException {
        hotspotMade = true;
        String r = nm("device", "wifi", "hotspot", "ifname", device, "con-name", HOTSPOT_PROFILE, "ssid", ssid,
                "band", "bg", "password", password);
        if (r == null || !r.contains("successfully")) {
            throw new MemTestException("the PC's hotspot did not start: " + (r == null ? "nmcli failed" : r.trim()));
        }
    }

    void stopHotspot() {
        if (hotspotMade) {
            nm("connection", "down", HOTSPOT_PROFILE);
            nm("connection", "delete", HOTSPOT_PROFILE);
            hotspotMade = false;
        }
    }

    /**
     * As it was: our hotspot gone, the earlier Wi-Fi connection up again (or none). @return "" or what could not be
     * done (the earlier network not in reach now: e.g. the robot's own hotspot, its Wi-Fi off at the end)
     */
    String restore() {
        stopHotspot();
        if (before.isEmpty()) {
            leave();
            return "";
        }
        return nm("connection", "up", before, "ifname", device) != null ? ""
                : "could not bring \"" + before + "\" up again (out of reach?) - the Wi-Fi card left disconnected";
    }

    private String nm(String... args) {
        List<String> list = List.of(args);
        check(list);
        return runner.run(list);
    }

    /**
     * Every command touches the Wi-Fi device or our / the earlier Wi-Fi connection only - a mistake here must not
     * reach the PC's other connections
     */
    private void check(List<String> args) {
        boolean ok;
        if (args.get(0).equals("device")) {
            ok = args.contains(device) && (args.indexOf("ifname") < 0 || args.get(args.indexOf("ifname") + 1).equals(device));
        } else {
            String name = args.size() > 2 ? args.get(2) : "";
            ok = args.get(0).equals("connection") && (name.equals(HOTSPOT_PROFILE)
                    || (name.equals(before) && args.contains("ifname") && args.contains(device)));
        }
        if (!ok) {
            throw new IllegalStateException("refusing an nmcli command outside the Wi-Fi device: " + args);
        }
    }

    static String nmcli(List<String> args) {
        List<String> cmd = new ArrayList<>();
        cmd.add("nmcli");
        cmd.addAll(args);
        try {
            Process p = new ProcessBuilder(cmd).redirectErrorStream(true).start();
            String out = new String(p.getInputStream().readAllBytes());
            int code = p.waitFor();
            return code == 0 ? out : null;
        } catch (java.io.IOException | InterruptedException e) {
            return null;
        }
    }
}
