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
        RobotLink.Sample first = link.pollSample();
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
    }
}
