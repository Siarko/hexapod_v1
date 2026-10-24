package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;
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

    @Test
    void theSmallMessages() {
        assertEquals("simulator", JSONObject.parse(RobotProtocol.hello()).getJSONObject("data").getString("client"));
        assertTrue(JSONObject.parse(RobotProtocol.telemetry(true)).getJSONObject("data").getBoolean("on"));
        assertEquals("menu", JSONObject.parse(RobotProtocol.setMode("menu")).getJSONObject("data").getString("mode"));
        assertEquals("tokenFree", JSONObject.parse(RobotProtocol.tokenFree()).getString("type"));
        assertFalse(JSONObject.parse(RobotProtocol.takeControl()).hasKey("data"));
        assertEquals("a \"quote\"", JSONObject.parse(RobotProtocol.mark("a \"quote\"")).getJSONObject("data").getString("text"));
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
