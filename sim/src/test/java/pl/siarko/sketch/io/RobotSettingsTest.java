package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;
import processing.data.JSONObject;

import java.util.EnumMap;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;
import static pl.siarko.sketch.io.RobotSettings.Field.*;

/** The robot's settings in the simulator (RobotSettings), against the firmware's settings message and rules */
class RobotSettingsTest {

    /** As the robot sends it to a client without the control token (firmware test_settings_message) */
    private static final String WITHOUT_TOKEN = "{\"values\":{\"wifiMode\":\"wifi\",\"apName\":\"H2S_HEX\",\"apChannel\":1,"
            + "\"netName\":\"KarolimkaUwU\",\"hostname\":\"hexapod\",\"cells\":2,\"lowCellMv\":3500,\"brightness\":1,"
            + "\"sleepMin\":5},\"secrets\":false,\"editable\":false,\"reason\":\"the robot is not in the menu (servos driven)\","
            + "\"link\":{\"state\":\"connected\",\"name\":\"KarolimkaUwU\",\"ip\":\"192.168.1.47\",\"host\":\"hexapod.local\",\"rssi\":-91}}";

    @Test
    void readFromTheSettingsMessage() {
        RobotSettings s = RobotSettings.of(JSONObject.parse(WITHOUT_TOKEN));
        assertEquals("wifi", s.get(WIFI_MODE));
        assertEquals("1", s.get(AP_CHANNEL));
        assertEquals("3500", s.get(LOW_CELL_MV));
        assertNull(s.get(AP_PASS));   // no token: no passwords
        assertFalse(s.secrets);
        assertFalse(s.editable);
        assertEquals("the robot is not in the menu (servos driven)", s.reason);
        assertEquals("192.168.1.47", s.linkIp);
        assertEquals("hexapod.local", s.linkHost);
        assertEquals(-91, s.linkRssi);
    }

    @Test
    void sameValuesIgnoresTheStateAndTheLink() {
        RobotSettings a = RobotSettings.of(JSONObject.parse(WITHOUT_TOKEN));
        RobotSettings b = RobotSettings.of(JSONObject.parse(WITHOUT_TOKEN.replace("\"editable\":false", "\"editable\":true")
                .replace("-91", "-60")));
        assertTrue(a.sameValues(b));
        assertFalse(a.sameValues(RobotSettings.of(JSONObject.parse(WITHOUT_TOKEN.replace("\"sleepMin\":5", "\"sleepMin\":1")))));
        assertFalse(a.sameValues(null));
    }

    @Test
    void theFirmwaresRules() {
        assertNull(RobotSettings.check(AP_NAME, "H2S_HEX"));
        assertNotNull(RobotSettings.check(AP_NAME, ""));
        assertNotNull(RobotSettings.check(AP_NAME, "x".repeat(33)));
        assertNull(RobotSettings.check(NET_NAME, ""));   // no network yet
        assertNotNull(RobotSettings.check(AP_PASS, "1234567"));
        assertNull(RobotSettings.check(AP_PASS, "12345678"));
        assertNull(RobotSettings.check(NET_PASS, ""));   // an open network
        assertNotNull(RobotSettings.check(NET_PASS, "short"));
        assertNotNull(RobotSettings.check(NET_PASS, "zażółć123"));   // not ASCII: the robot can't keep it
        assertNull(RobotSettings.check(HOSTNAME, "hexapod-2"));
        assertNotNull(RobotSettings.check(HOSTNAME, "-hexapod"));
        assertNotNull(RobotSettings.check(HOSTNAME, "hexa pod"));
        assertNull(RobotSettings.check(AP_CHANNEL, "13"));
        assertNotNull(RobotSettings.check(AP_CHANNEL, "14"));
        assertNotNull(RobotSettings.check(LOW_CELL_MV, "3525"));
        assertNull(RobotSettings.check(SLEEP_MIN, "10"));
        assertNotNull(RobotSettings.check(SLEEP_MIN, "3"));
        assertNotNull(RobotSettings.check(WIFI_MODE, "cable"));
        assertNull(RobotSettings.check(WIFI_MODE, "disabled"));
    }

    @Test
    void onlyTheChangesAreSent() {
        RobotSettings s = RobotSettings.of(JSONObject.parse(WITHOUT_TOKEN));
        Map<RobotSettings.Field, String> edits = new EnumMap<>(RobotSettings.Field.class);
        edits.put(AP_NAME, "H2S_HEX");   // unchanged
        edits.put(BRIGHTNESS, "2");
        edits.put(SLEEP_MIN, "5");        // unchanged
        edits.put(AP_PASS, "");           // not known, left empty: unchanged
        JSONObject changes = s.changes(edits);
        assertEquals("{\"brightness\":2}", changes.format(-1));
        assertFalse(RobotSettings.restartsWifi(changes));
        edits.put(AP_PASS, "nowehaslo");
        edits.put(HOSTNAME, "hexa");
        changes = s.changes(edits);
        assertEquals("nowehaslo", changes.getString("apPass"));
        assertEquals("hexa", changes.getString("hostname"));
        assertEquals(2, changes.getInt("brightness"));
        assertTrue(RobotSettings.restartsWifi(changes));
        assertFalse(RobotSettings.restartsBoard("wifi", changes));
    }

    @Test
    void bluetoothOnEitherSideRestartsTheBoard() {
        JSONObject toBluetooth = JSONObject.parse("{\"wifiMode\":\"bluetooth\"}");
        JSONObject toHotspot = JSONObject.parse("{\"wifiMode\":\"hotspot\"}");
        assertTrue(RobotSettings.restartsBoard("wifi", toBluetooth));
        assertTrue(RobotSettings.restartsBoard("bluetooth", toHotspot));
        assertFalse(RobotSettings.restartsBoard("wifi", toHotspot));
        assertFalse(RobotSettings.restartsBoard("bluetooth", JSONObject.parse("{\"brightness\":2}")));
        assertNull(RobotSettings.check(WIFI_MODE, "bluetooth"));
        assertNotNull(RobotSettings.check(WIFI_MODE, "network"));
    }
}
