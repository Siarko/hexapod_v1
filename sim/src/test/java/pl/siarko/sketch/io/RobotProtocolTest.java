package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;
import processing.data.JSONArray;
import processing.data.JSONObject;

import static org.junit.jupiter.api.Assertions.*;

/** The messages to the robot as the firmware reads them (docs/firmware.md Protocol) */
class RobotProtocolTest {

    @Test
    void controlUpdateCarriesEveryField() {
        RobotProtocol.ControlUpdate c = new RobotProtocol.ControlUpdate();
        c.leftX = -10;
        c.leftY = 100;
        c.rightX = 5;
        c.rightY = -100;
        c.maxSpeed = 120;
        c.stepHeight = 25;
        c.active = true;
        c.tilt = true;
        c.quadruped = false;
        c.dance = true;
        c.tempo = 140;
        c.level = true;
        JSONObject json = JSONObject.parse(RobotProtocol.controlUpdate(c, 12345L));
        assertEquals("controlUpdate", json.getString("type"));
        JSONObject d = json.getJSONObject("data");
        assertEquals(-10, d.getJSONObject("joyLeft").getInt("x"));
        assertEquals(100, d.getJSONObject("joyLeft").getInt("y"));
        assertEquals(5, d.getJSONObject("joyRight").getInt("x"));
        assertEquals(-100, d.getJSONObject("joyRight").getInt("y"));
        assertEquals(120, d.getInt("maxSpeed"));
        assertEquals(25, d.getInt("stepHeight"));
        assertTrue(d.getBoolean("active"));
        assertTrue(d.getBoolean("tilt"));
        assertFalse(d.getBoolean("quadruped"));
        assertTrue(d.getBoolean("dance"));
        assertEquals(140, d.getInt("tempo"));
        assertTrue(d.getBoolean("level"));
        assertEquals(12345L, d.getLong("time"));
    }

    @Test
    void manualPoseInTenthsOfADegree() {
        float[] joints = new float[18];
        joints[0] = (float) Math.toRadians(45);
        joints[17] = (float) Math.toRadians(-5.7);
        JSONObject json = JSONObject.parse(RobotProtocol.manualPose(joints));
        assertEquals("manualPose", json.getString("type"));
        assertEquals(450, json.getJSONObject("data").getJSONArray("joints").getInt(0));
        assertEquals(-57, json.getJSONObject("data").getJSONArray("joints").getInt(17));
        assertEquals(18, json.getJSONObject("data").getJSONArray("joints").size());
    }

    /** The firmware's limits (web/remoteMessages.h's example) are the simulator's own; a different one is named */
    @Test
    void limitsAgainstTheSimulators() {
        String robot = "{\"axis\":100,\"deadzone\":5,\"speed\":[20,160],\"stepHeight\":[10,40],\"tempo\":[60,160,120],"
                + "\"yawRate\":0.6,\"heightRate\":20,\"tilt\":20,\"height\":[20,120],\"quadHeight\":[40,75],\"quadTilt\":5}";
        assertEquals("", RobotProtocol.limitsDiffer(JSONObject.parse(robot)));
        String faster = robot.replace("[20,160]", "[20,200]");
        assertEquals("speed max 200.0 (simulator 160.0)", RobotProtocol.limitsDiffer(JSONObject.parse(faster)));
        assertTrue(RobotProtocol.limitsDiffer(new JSONObject()).contains("axis NaN"));
    }

    /** The firmware's own text (test_control test_telemetry_format): roll / pitch, then the IMU's when it has a reading */
    @Test
    void telemetrySamplesWithAndWithoutTheImu() {
        JSONArray samples = JSONObject.parse("{\"samples\":["
                + "[1000,5,63,123,-1,500,-500,450,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,-57,100,-50],"
                + "[1020,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,123,-2000,9799],"
                + "[1040,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,12,-200]]}").getJSONArray("samples");
        RobotProtocol.Sample planned = RobotProtocol.sample(samples.getJSONArray(0));
        assertEquals(0.1f, planned.roll, 1e-6);
        assertEquals(-0.05f, planned.pitch, 1e-6);
        assertFalse(planned.hasImu);
        RobotProtocol.Sample measured = RobotProtocol.sample(samples.getJSONArray(1));
        assertTrue(measured.hasImu);
        assertArrayEquals(new float[]{0.0123f, -0.2f, 0.9799f}, measured.imuUp, 1e-6f);
        // the firmware of 2026-10-25 morning: roll, pitch (0.001 rad) - as the up vector
        RobotProtocol.Sample old = RobotProtocol.sample(samples.getJSONArray(2));
        assertTrue(old.hasImu);
        assertEquals(0.012f, ImuUp.roll(old.imuUp), 1e-6);
        assertEquals(-0.2f, ImuUp.pitch(old.imuUp), 1e-6);
    }

    /** The firmware's PROTOCOL_VERSION (web/remoteMessages.h) is this simulator's; another one is warned about */
    @Test
    void protocolVersion() throws Exception {
        String header = java.nio.file.Files.readString(java.nio.file.Path.of("..", "firmware", "src", "web", "remoteMessages.h"));
        var m = java.util.regex.Pattern.compile("PROTOCOL_VERSION = (\\d+);").matcher(header);
        assertTrue(m.find());
        assertEquals(RobotProtocol.PROTOCOL_VERSION, Integer.parseInt(m.group(1)), "firmware vs simulator protocol");
        assertEquals("", RobotProtocol.protocolMismatch(new JSONObject().setInt("protocol", RobotProtocol.PROTOCOL_VERSION)));
        assertTrue(RobotProtocol.protocolMismatch(new JSONObject()).contains("robot 1"));   // older firmware: no field
        assertTrue(RobotProtocol.protocolMismatch(new JSONObject().setInt("protocol", 99)).contains("rebuild the simulator"));
    }

    @Test
    void theSmallMessages() {
        assertEquals("simulator", JSONObject.parse(RobotProtocol.hello()).getJSONObject("data").getString("client"));
        assertTrue(JSONObject.parse(RobotProtocol.telemetry(true)).getJSONObject("data").getBoolean("on"));
        assertEquals("menu", JSONObject.parse(RobotProtocol.setMode("menu")).getJSONObject("data").getString("mode"));
        assertEquals("tokenFree", JSONObject.parse(RobotProtocol.tokenFree()).getString("type"));
        assertFalse(JSONObject.parse(RobotProtocol.takeControl()).hasKey("data"));
        assertEquals("a \"quote\"", JSONObject.parse(RobotProtocol.mark("a \"quote\"")).getJSONObject("data").getString("text"));
        assertEquals("settingsGet", JSONObject.parse(RobotProtocol.settingsGet()).getString("type"));
        assertEquals("wifiScan", JSONObject.parse(RobotProtocol.wifiScan()).getString("type"));
        JSONObject set = JSONObject.parse(RobotProtocol.settingsSet(new JSONObject().setInt("brightness", 2)));
        assertEquals("settingsSet", set.getString("type"));
        assertEquals(2, set.getJSONObject("data").getJSONObject("values").getInt("brightness"));
    }

    @Test
    void upPostures() {
        assertTrue(RobotProtocol.isUp(RobotProtocol.STANDING));
        assertTrue(RobotProtocol.isUp(RobotProtocol.LOWERING_LEGS));
        assertFalse(RobotProtocol.isUp(RobotProtocol.RESTING));
        assertFalse(RobotProtocol.isUp(RobotProtocol.LYING_DOWN));
    }

    @Test
    void watchingStartsNoControlThread() {
        RobotLink link = new RobotLink(new ConnectionManager());
        assertFalse(controlThreadRunning());
        link.setControlling(true);
        assertTrue(controlThreadRunning());
        link.close();
    }

    private static boolean controlThreadRunning() {
        return Thread.getAllStackTraces().keySet().stream()
                .anyMatch(t -> t.getName().equals("robot-control") && t.isAlive());
    }
}
