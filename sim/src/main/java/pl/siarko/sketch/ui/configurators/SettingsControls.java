package pl.siarko.sketch.ui.configurators;

import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.io.RobotSettings;
import pl.siarko.sketch.io.RobotSettings.Field;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.*;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.util.EnumMap;
import java.util.Map;

/**
 * The robot's settings (docs/simulator.md Robot settings; firmware docs/firmware.md Settings) - the same as on its own
 * screen: read with settingsGet (on connecting, on taking the control token - the passwords come only then), the changed
 * fields sent with settingsSet (Apply), a Wi-Fi scan. The section folds (its header). Checked as typed with the
 * firmware's rules; disabled with the reason when it can't be used (not connected, not controlling, the robot not in the
 * menu). Messages arrive on the link's threads - the GUI changes only here, in update().
 */
public class SettingsControls extends AbstractUiConfigurator {

    /**
     * Asked again this often while the section is open (whether a change is accepted now, the link) or nothing came, ms;
     * the fields are filled again only when the robot's values changed - what is being typed stays
     */
    private static final long ASK_AGAIN_MS = 2000;

    private final GUI gui;
    private final RobotLink robotLink;

    private Button toggle;
    private Element body;
    private DropdownList wifiMode, apChannel, cells, lowCell, brightness, sleep, scanResults;
    private Input apName, apPass, netName, netPass, hostname;
    private Checkbox showPasswords;
    private Button scanButton, readButton, applyButton;
    private Label status;
    private final Map<Field, Element> fieldElements = new EnumMap<>(Field.class);

    private boolean expanded = false;
    /** The settings shown (a new object from the robot fills the fields again) */
    private RobotSettings shown;
    private boolean wasConnected = false;
    private int lastToken = -1;
    private long askedMs = 0;
    private long scanShownMs = 0;
    private long applySentMs = 0;
    private String action = "";

    public SettingsControls(GUI gui, RobotLink robotLink) {
        this.gui = gui;
        this.robotLink = robotLink;
    }

    @Override
    public void configure() {
        toggle = gui.getById(Button.class, "settingsToggle");
        body = gui.getById("settingsBody");
        wifiMode = gui.getById(DropdownList.class, "setWifiMode");
        apName = gui.getById(Input.class, "setApName");
        apPass = gui.getById(Input.class, "setApPass");
        apChannel = gui.getById(DropdownList.class, "setApChannel");
        netName = gui.getById(Input.class, "setNetName");
        scanButton = gui.getById(Button.class, "setScan");
        scanResults = gui.getById(DropdownList.class, "setScanResults");
        netPass = gui.getById(Input.class, "setNetPass");
        hostname = gui.getById(Input.class, "setHostname");
        showPasswords = gui.getById(Checkbox.class, "setShowPass");
        cells = gui.getById(DropdownList.class, "setCells");
        lowCell = gui.getById(DropdownList.class, "setLowCell");
        brightness = gui.getById(DropdownList.class, "setBrightness");
        sleep = gui.getById(DropdownList.class, "setSleep");
        readButton = gui.getById(Button.class, "setRead");
        applyButton = gui.getById(Button.class, "setApply");
        status = gui.getById(Label.class, "setStatus");

        fieldElements.put(Field.WIFI_MODE, wifiMode);
        fieldElements.put(Field.AP_NAME, apName);
        fieldElements.put(Field.AP_PASS, apPass);
        fieldElements.put(Field.AP_CHANNEL, apChannel);
        fieldElements.put(Field.NET_NAME, netName);
        fieldElements.put(Field.NET_PASS, netPass);
        fieldElements.put(Field.HOSTNAME, hostname);
        fieldElements.put(Field.CELLS, cells);
        fieldElements.put(Field.LOW_CELL_MV, lowCell);
        fieldElements.put(Field.BRIGHTNESS, brightness);
        fieldElements.put(Field.SLEEP_MIN, sleep);

        toggle.setOnClick(event -> expanded = !expanded);
        readButton.setOnClick(event -> ask());
        applyButton.setOnClick(event -> apply());
        scanButton.setOnClick(event -> {
            robotLink.scanWifi();
            action = "Scanning the Wi-Fi around the robot (~8 s)...";
        });
        scanResults.setSetLabelOnSelect(false);
        scanResults.onOptionSelect(event -> {
            if (!scanResults.getValue().isEmpty()) {
                netName.set(scanResults.getValue());
            }
        });
        showPasswords.setOnChange(event -> {
            apPass.setMasked(!showPasswords.isChecked());
            netPass.setMasked(!showPasswords.isChecked());
        });
    }

    private void ask() {
        askedMs = System.currentTimeMillis();
        robotLink.requestSettings();
    }

    /** What the fields hold now */
    private Map<Field, String> edits() {
        Map<Field, String> edits = new EnumMap<>(Field.class);
        for (Map.Entry<Field, Element> e : fieldElements.entrySet()) {
            Element element = e.getValue();
            edits.put(e.getKey(), element instanceof DropdownList d ? d.getValue() : ((Input) element).get());
        }
        return edits;
    }

    private void apply() {
        if (shown == null) {
            return;
        }
        Map<Field, String> edits = edits();
        for (Map.Entry<Field, String> e : edits.entrySet()) {
            boolean unknownSecret = e.getKey().secret && shown.get(e.getKey()) == null && e.getValue().isEmpty();
            String problem = unknownSecret ? null : RobotSettings.check(e.getKey(), e.getValue());
            if (problem != null) {
                action = "Not sent - " + e.getKey().key + ": " + problem;
                return;
            }
        }
        if (edits.get(Field.WIFI_MODE).equals("wifi") && edits.get(Field.NET_NAME).isEmpty()) {
            action = "Not sent - wifi mode needs a network name (type it or Scan)";
            return;
        }
        JSONObject changes = shown.changes(edits);
        if (changes.size() == 0) {
            action = "Nothing changed";
            return;
        }
        applySentMs = System.currentTimeMillis();
        robotLink.changeSettings(changes);
        action = RobotSettings.restartsBoard(shown.get(Field.WIFI_MODE), changes)
                ? "Sent - the robot restarts (Bluetooth is set up at boot; a Wi-Fi link to it drops)"
                : "disabled".equals(changes.getString(Field.WIFI_MODE.key, ""))
                ? "Sent - the robot's Wi-Fi goes off (USB and its screen only; a Wi-Fi link to it drops)"
                : RobotSettings.restartsWifi(changes)
                ? "Sent - the robot's Wi-Fi restarts (a Wi-Fi link to it drops for a while: connect again)"
                : "Sent...";
    }

    /** Why Apply can't send now (a field is wrong, nothing differs from the robot), null = it can */
    private String applyBlocked() {
        Map<Field, String> edits = edits();
        for (Map.Entry<Field, String> e : edits.entrySet()) {
            boolean unknownSecret = e.getKey().secret && shown.get(e.getKey()) == null && e.getValue().isEmpty();
            String problem = unknownSecret ? null : RobotSettings.check(e.getKey(), e.getValue());
            if (problem != null) {
                return "Fix " + e.getKey().key + " first: " + problem;
            }
        }
        if (edits.get(Field.WIFI_MODE).equals("wifi") && edits.get(Field.NET_NAME).isEmpty()) {
            return "Wifi mode needs a network name (type it or Scan)";
        }
        return shown.changes(edits).size() == 0 ? "Nothing changed - every field is as on the robot" : null;
    }

    /** The robot's values into the fields (a new settings message) */
    private void fill(RobotSettings s) {
        for (Map.Entry<Field, Element> e : fieldElements.entrySet()) {
            String value = s.get(e.getKey());
            Element element = e.getValue();
            if (element instanceof DropdownList d) {
                if (value != null) {
                    d.select(value);
                }
            } else {
                ((Input) element).set(value == null ? "" : value);
            }
        }
    }

    public void update() {
        if (toggle == null) {
            return;
        }
        long now = System.currentTimeMillis();
        boolean connected = robotLink.isConnected();
        int token = robotLink.getToken();
        // ask on connecting and on getting the token (the passwords come with it); again while nothing comes
        RobotSettings s = robotLink.getSettings();
        if (connected && (!wasConnected || (token == 1 && lastToken != 1)
                || ((s == null || expanded) && now - askedMs > ASK_AGAIN_MS))) {
            ask();
        }
        wasConnected = connected;
        lastToken = token;
        if (!connected) {
            shown = null;
        } else if (s != null && s != shown) {
            if (!s.sameValues(shown)) {
                fill(s);
            }
            shown = s;
        }

        toggle.setText(expanded ? "- ROBOT SETTINGS" : "+ ROBOT SETTINGS");
        body.setActive(expanded);
        if (!expanded) {
            return;
        }

        String fieldsOff = !connected ? ConnectionControls.CONNECT_FIRST
                : shown == null ? "Reading the robot's settings..."
                : !shown.editable ? "The robot accepts changes only in its menu - now: " + shown.reason
                : null;
        String actionsOff = fieldsOff != null ? fieldsOff
                : !robotLink.isControlling() || token != 1 ? ConnectionControls.CONTROL_FIRST : null;
        for (Map.Entry<Field, Element> e : fieldElements.entrySet()) {
            String off = fieldsOff;
            if (off == null && e.getKey().secret && !shown.secrets) {
                off = "The passwords come only to the controlling client - tick Control robot";
            }
            e.getValue().setDisabled(off);
        }
        showPasswords.setDisabled(fieldsOff != null ? fieldsOff
                : !shown.secrets ? "The passwords come only to the controlling client - tick Control robot" : null);
        readButton.setDisabled(connected ? null : ConnectionControls.CONNECT_FIRST);
        applyButton.setDisabled(actionsOff != null ? actionsOff : applyBlocked());
        scanButton.setDisabled(actionsOff);
        scanResults.setDisabled(actionsOff);

        // checked as typed: the firmware's rules
        for (Field f : new Field[]{Field.AP_NAME, Field.AP_PASS, Field.NET_NAME, Field.NET_PASS, Field.HOSTNAME}) {
            Input input = (Input) fieldElements.get(f);
            boolean unknownSecret = f.secret && shown != null && shown.get(f) == null && input.get().isEmpty();
            String problem = shown == null || unknownSecret ? null : RobotSettings.check(f, input.get());
            input.setError(problem == null ? "" : problem);
            input.setTooltip(problem);
        }

        if (robotLink.getWifiScanMs() != scanShownMs && robotLink.getWifiNetworks() != null) {
            scanShownMs = robotLink.getWifiScanMs();
            showScan(robotLink.getWifiNetworks(), robotLink.isWifiScanFailed());
        }
        JSONObject result = robotLink.getSettingsResult();
        if (result != null && robotLink.getSettingsResultMs() >= applySentMs && applySentMs != 0) {
            applySentMs = 0;
            String key = result.getString("key", "");
            action = result.getBoolean("ok", false)
                    ? (result.getBoolean("boardRestart", false) ? "Saved - the robot restarts"
                        : result.getBoolean("wifiRestart", false) ? "Saved - the robot's Wi-Fi restarts" : "Saved")
                    : "Refused - " + (key.isEmpty() ? "" : key + ": ") + result.getString("error", "");
        }
        status.set(linkText() + (action.isEmpty() ? "" : " | " + action));
    }

    private void showScan(JSONArray networks, boolean failed) {
        scanResults.getOptions().clear();
        if (failed) {
            scanResults.setText("scan failed");
            scanResults.addOption("scan failed - try again", "");
            action = "The scan failed";
            return;
        }
        for (int i = 0; i < networks.size(); i++) {
            JSONObject n = networks.getJSONObject(i);
            int quality = Math.max(0, Math.min(100, 2 * (n.getInt("rssi") + 100)));
            scanResults.addOption(n.getString("name") + "  " + quality + "%" + (n.getBoolean("secured") ? " *" : ""),
                    n.getString("name"));
        }
        if (networks.size() == 0) {
            scanResults.addOption("no networks found", "");
        }
        scanResults.setText(networks.size() + " networks - pick one");
        action = networks.size() + " networks found";
    }

    /** The robot's Wi-Fi now */
    private String linkText() {
        if (shown == null) {
            return robotLink.isConnected() ? "Robot Wi-Fi: ?" : "Not connected";
        }
        StringBuilder sb = new StringBuilder("Robot Wi-Fi: ").append(shown.linkState);
        if (!shown.linkName.isEmpty()) {
            sb.append(' ').append(shown.linkName);
        }
        if (!shown.linkIp.isEmpty()) {
            sb.append(' ').append(shown.linkIp);
        }
        if (!shown.linkHost.isEmpty()) {
            sb.append(" (").append(shown.linkHost).append(')');
        }
        if (shown.linkState.equals("connected")) {
            sb.append(' ').append(shown.linkRssi).append(" dBm");
        }
        return sb.toString();
    }
}
