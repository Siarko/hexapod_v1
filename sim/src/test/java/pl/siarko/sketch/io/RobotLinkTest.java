package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;
import processing.data.JSONObject;

import static org.junit.jupiter.api.Assertions.*;

class RobotLinkTest {

    /** The firmware's own example (firmware/test/test_control: test_telemetry_format) */
    private static final String TELEMETRY = "{\"type\":\"telemetry\",\"data\":{\"dropped\":7,\"samples\":["
            + "[1000,5,63,123,-1,500,-500,450,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,-57,100,-50],"
            + "[1020,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]]}}";

    @Test
    void telemetrySamplesAreParsedInOrder() {
        RobotLink link = new RobotLink(new ConnectionManager());
        link.handle(JSONObject.parse(TELEMETRY));
        RobotProtocol.Sample first = link.pollSample();
        assertEquals(1000, first.ms);
        assertEquals(5, first.swinging);
        assertEquals(63, first.driven);
        assertEquals(12.3f, first.x, 1e-4f);
        assertEquals(-0.1f, first.y, 1e-4f);
        assertEquals(50, first.z, 1e-4f);
        assertEquals(-0.5f, first.yaw, 1e-4f);
        assertEquals(Math.PI / 4, first.joints[0], 1e-6);
        assertEquals(Math.toRadians(-5.7), first.joints[17], 1e-6);
        assertEquals(0.1f, first.roll, 1e-6);
        assertEquals(-0.05f, first.pitch, 1e-6);
        assertEquals(1020, link.pollSample().ms);
        assertNull(link.pollSample());
    }

    /** The tip guard cut the servos: the menu, why, the IMU live from robotState; nothing driven, no resume unconnected */
    @Test
    void theRobotInTheMenuAfterACut() {
        RobotLink link = new RobotLink(new ConnectionManager());
        link.handle(JSONObject.parse("{\"type\":\"robotState\",\"data\":{\"mode\":\"walk\",\"imu\":{\"up\":[0,0,1]}}}"));
        assertTrue(link.isRobotDriving());
        assertEquals("", link.describeIdle());
        link.handle(JSONObject.parse("{\"type\":\"robotState\",\"data\":{\"mode\":\"menu\",\"servosOff\":"
                + "{\"reason\":\"tipped\",\"angle\":55},\"imu\":{\"up\":[0,0.8192,-0.5736],\"state\":\"upsideDown\"}}}"));
        assertFalse(link.isRobotDriving());
        assertEquals("robot in the MENU - SERVOS OFF: tipped over (55 deg)", link.describeIdle());
        assertArrayEquals(new float[]{0, 0.8192f, -0.5736f}, link.getStateImuUp(), 1e-6f);
        assertFalse(link.canResume());   // not connected (nor controlling)
    }

    /** A telemetry message with `count` samples, millis from `firstMs` on */
    private static JSONObject telemetry(int firstMs, int count) {
        StringBuilder text = new StringBuilder("{\"type\":\"telemetry\",\"data\":{\"dropped\":0,\"samples\":[");
        for (int k = 0; k < count; k++) {
            text.append(k == 0 ? "" : ",").append('[').append(firstMs + 20 * k);
            for (int v = 1; v < 27; v++) {
                text.append(",0");
            }
            text.append(']');
        }
        return JSONObject.parse(text.append("]}}").toString());
    }

    /** The firmware's own example (firmware/test/test_control: test_servo_limits_format) */
    @Test
    void servoLimitsAreParsedAndForgottenOnDisconnect() {
        RobotLink link = new RobotLink(new ConnectionManager());
        assertNull(link.getServoLimits());
        link.handle(JSONObject.parse("{\"type\":\"servoLimits\",\"data\":{\"legs\":"
                + "[[450,-75,630,725,725,600],[0,0,0,725,725,725]]}}"));
        float[][] limits = link.getServoLimits();
        assertEquals(2, limits.length);
        assertEquals(Math.toRadians(45), limits[0][0], 1e-6);
        assertEquals(Math.toRadians(-7.5), limits[0][1], 1e-6);
        assertEquals(Math.toRadians(60), limits[0][5], 1e-6);
        assertEquals(Math.toRadians(72.5), limits[1][3], 1e-6);
        link.onDisconnected();
        assertNull(link.getServoLimits());
    }

    @Test
    void theQueueKeepsTheNewestSamples() {
        RobotLink link = new RobotLink(new ConnectionManager());
        for (int k = 0; k < 12; k++) {
            link.handle(telemetry(k * 1000, 50));   // 600 samples, nothing plays them
        }
        assertEquals(12000 - RobotLink.MAX_QUEUED_SAMPLES * 20, link.pollSample().ms, "the oldest kept");
        link.discardSamples();
        assertNull(link.pollSample());
    }

    @Test
    void theLinkLagComesFromTheNewestSampleOfEachMessage() {
        RobotLink link = new RobotLink(new ConnectionManager());
        link.handle(telemetry(0, 5));
        assertEquals(0, link.getLinkLagMs());
        link.onDisconnected();
        assertEquals(0, link.getLinkLagMs());
        link.close();
    }

    @Test
    void disconnectingForgetsTheRobot() {
        RobotLink link = new RobotLink(new ConnectionManager());
        link.handle(JSONObject.parse("{\"type\":\"robotState\",\"data\":{\"mode\":\"walk\"}}"));
        link.handle(JSONObject.parse("{\"type\":\"tokenInfo\",\"data\":{\"token\":1}}"));
        link.handle(telemetry(0, 5));
        assertTrue(link.isStateFresh());
        assertTrue(link.hasControl());
        link.onDisconnected();
        assertFalse(link.isStateFresh());
        assertFalse(link.hasControl());
        assertNull(link.pollSample());
    }

    @Test
    void notConnectedNeverAccepts() {
        RobotLink link = new RobotLink(new ConnectionManager());
        link.handle(JSONObject.parse("{\"type\":\"robotState\",\"data\":{\"mode\":\"walk\",\"accepts\":true,"
                + "\"posture\":\"standing\",\"height\":50.0}}"));
        assertTrue(link.isStateFresh());
        assertFalse(link.accepts());
        // taking control of a standing robot keeps it standing
        link.setControlling(true);
        assertTrue(link.isActive());
        link.close();
    }
}
