package pl.siarko.sketch.io;

import processing.data.JSONObject;

import java.util.EnumMap;
import java.util.Map;

/**
 * The robot's settings as a settings message brings them (firmware web/remoteMessages.h settingsMessage; the keys are the
 * NVS keys of firmware settings/settings.h Settings::spec - EnumParityTest), the firmware's validation rules (an edit
 * checked as it is typed) and the changes for a settingsSet. Immutable; values as text (the panel's inputs / dropdowns).
 */
public final class RobotSettings {

    public enum Field {
        WIFI_MODE("wifiMode", false, true),
        AP_NAME("apName", false, true),
        AP_PASS("apPass", true, true),
        AP_CHANNEL("apChannel", false, false),
        NET_NAME("netName", false, true),
        NET_PASS("netPass", true, true),
        HOSTNAME("hostname", false, true),
        CELLS("cells", false, false),
        LOW_CELL_MV("lowCellMv", false, false),
        BRIGHTNESS("brightness", false, false),
        SLEEP_MIN("sleepMin", false, false);

        public final String key;
        /** A password: sent only to the client holding the control token */
        public final boolean secret;
        /** Sent as a string (wifiMode too: "hotspot" / "wifi" / "bluetooth" / "disabled"), the rest as numbers */
        public final boolean text;

        Field(String key, boolean secret, boolean text) {
            this.key = key;
            this.secret = secret;
            this.text = text;
        }

        /** The Wi-Fi's fields: changing one restarts the robot's Wi-Fi */
        public boolean wifi() {
            return ordinal() <= HOSTNAME.ordinal();
        }
    }

    private final Map<Field, String> values;
    /** The passwords are in (we hold the control token) */
    public final boolean secrets;
    /** A settingsSet is accepted now; else why not (reason) */
    public final boolean editable;
    public final String reason;
    /** The link now: state ("hotspot", "joining", "connected", "fallback hotspot", "off"), name, IP, .local name */
    public final String linkState, linkName, linkIp, linkHost;
    public final int linkRssi;

    private RobotSettings(Map<Field, String> values, boolean secrets, boolean editable, String reason, JSONObject link) {
        this.values = values;
        this.secrets = secrets;
        this.editable = editable;
        this.reason = reason;
        this.linkState = link == null ? "" : link.getString("state", "");
        this.linkName = link == null ? "" : link.getString("name", "");
        this.linkIp = link == null ? "" : link.getString("ip", "");
        this.linkHost = link == null ? "" : link.getString("host", "");
        this.linkRssi = link == null ? 0 : link.getInt("rssi", 0);
    }

    /** From a settings message's data */
    public static RobotSettings of(JSONObject data) {
        Map<Field, String> values = new EnumMap<>(Field.class);
        JSONObject v = data.getJSONObject("values");
        for (Field f : Field.values()) {
            if (v != null && v.hasKey(f.key)) {
                values.put(f, f.text ? v.getString(f.key) : String.valueOf(v.getInt(f.key)));
            }
        }
        return new RobotSettings(values, data.getBoolean("secrets", false), data.getBoolean("editable", false),
                data.getString("reason", ""), data.getJSONObject("link"));
    }

    /** The same values (the passwords included) - the state / link may differ */
    public boolean sameValues(RobotSettings other) {
        return other != null && values.equals(other.values);
    }

    /** The robot's value, null if it didn't send it (a password without the token) */
    public String get(Field f) {
        return values.get(f);
    }

    /**
     * What is wrong with a value of the field (the firmware's Settings::valid / rule), null = fine. Texts: printable
     * ASCII only (the robot's keyboard has nothing else).
     */
    public static String check(Field f, String value) {
        switch (f) {
            case WIFI_MODE:
                return value.matches("hotspot|wifi|bluetooth|disabled") ? null : "hotspot, wifi, bluetooth or disabled";
            case AP_NAME:
                return value.length() >= 1 && value.length() <= 32 && printable(value) ? null : "1-32 printable characters";
            case NET_NAME:
                return value.length() <= 32 && printable(value) ? null : "up to 32 printable characters";
            case AP_PASS:
                return value.length() >= 8 && value.length() <= 63 && printable(value) ? null : "8-63 printable characters";
            case NET_PASS:
                return value.isEmpty() || value.length() >= 8 && value.length() <= 63 && printable(value) ? null
                        : "empty (an open network) or 8-63 printable characters";
            case HOSTNAME:
                return value.matches("[A-Za-z0-9](?:[A-Za-z0-9-]{0,30}[A-Za-z0-9])?") ? null
                        : "1-32 of a-z 0-9 -, not starting / ending with -";
            case AP_CHANNEL:
                return inRange(value, 1, 13) ? null : "1-13";
            case CELLS:
                return value.equals("2") || value.equals("3") ? null : "2 or 3";
            case LOW_CELL_MV:
                return inRange(value, 3300, 3800) && Integer.parseInt(value) % 50 == 0 ? null : "3300-3800 in steps of 50";
            case BRIGHTNESS:
                return inRange(value, 0, 2) ? null : "0-2";
            case SLEEP_MIN:
                return value.matches("0|1|5|10") ? null : "0, 1, 5 or 10";
            default:
                return null;
        }
    }

    private static boolean printable(String s) {
        return s.chars().allMatch(c -> c >= 32 && c <= 126);
    }

    private static boolean inRange(String s, int min, int max) {
        try {
            int n = Integer.parseInt(s);
            return n >= min && n <= max;
        } catch (NumberFormatException e) {
            return false;
        }
    }

    /**
     * The edits that differ from the robot's values, as settingsSet's values (numbers as numbers); a password not
     * known (no token) is sent only when typed (non-empty). Check every edit first (check()).
     */
    public JSONObject changes(Map<Field, String> edits) {
        JSONObject out = new JSONObject();
        for (Map.Entry<Field, String> e : edits.entrySet()) {
            Field f = e.getKey();
            String value = e.getValue();
            String robot = values.get(f);
            if (value == null || value.equals(robot) || (robot == null && f.secret && value.isEmpty())) {
                continue;
            }
            if (f.text) {
                out.setString(f.key, value);
            } else {
                out.setInt(f.key, Integer.parseInt(value));
            }
        }
        return out;
    }

    /**
     * A change of the mode to or from bluetooth restarts the robot's board (Bluetooth is set up at boot - the firmware's
     * Settings::needsBoardRestart)
     */
    public static boolean restartsBoard(String fromMode, JSONObject changes) {
        String to = changes.getString(Field.WIFI_MODE.key, fromMode);
        return "bluetooth".equals(fromMode) != "bluetooth".equals(to);
    }

    /** A changed field restarts the robot's Wi-Fi */
    public static boolean restartsWifi(JSONObject changes) {
        for (Field f : Field.values()) {
            if (f.wifi() && changes.hasKey(f.key)) {
                return true;
            }
        }
        return false;
    }
}
