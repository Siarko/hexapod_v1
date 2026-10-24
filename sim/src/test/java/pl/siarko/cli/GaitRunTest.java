package pl.siarko.cli;

import org.junit.jupiter.api.Test;
import pl.siarko.robot.JointLimits;
import pl.siarko.robot.RobotGeometry;

import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;

import static org.junit.jupiter.api.Assertions.*;

class GaitRunTest {

    @Test
    void segmentsAreParsed() {
        GaitRun.Segment s = GaitRun.Segment.parse("vy=110,yaw=0.4,t=20,pitch=10,quad=on");
        assertEquals(110, s.vy);
        assertEquals(0.4f, s.yaw);
        assertEquals(20, s.t);
        assertEquals(Math.toRadians(10), s.pitch, 1e-6);
        assertTrue(s.quad);
        GaitRun.Segment lie = GaitRun.Segment.parse("lie,t=8");
        assertTrue(lie.lie);
        assertEquals(5, GaitRun.Segment.parse("vx=10").t, "the default length");
        assertThrows(IllegalArgumentException.class, () -> GaitRun.Segment.parse("speed=10"));
    }

    @Test
    void walkingForwardCoversTheDistance() {
        GaitRun run = new GaitRun(JointLimits.simulator(RobotGeometry.LEGS));
        run.planner().reset(80);
        GaitRun.Result r = run.run(0, GaitRun.Segment.parse("vy=40,t=10"));
        assertEquals(10, r.seconds(), 1e-3);
        assertTrue(r.distance() > 300 && r.distance() < 410, "~40 mm/s after the start: " + r.distance());
        assertEquals(0, r.stillSeconds());
        assertEquals("STANDING", r.posture());
    }

    @Test
    void robotLimitsComeFromTheServoLimitsMessage() {
        String message = "{\"type\":\"servoLimits\",\"data\":{\"legs\":[[-385,125,635,725,725,725],[-35,225,590,725,725,725],"
                + "[455,45,535,725,725,725],[-395,95,610,725,725,725],[5,160,635,725,725,725],[455,110,585,725,725,725]]}}";
        JointLimits[] limits = GaitRun.limitsFrom(message);
        assertEquals(6, limits.length);
        assertEquals(Math.toRadians(-38.5), limits[0].center[0], 1e-6);
        assertEquals(Math.toRadians(72.5), limits[5].half[2], 1e-6);
    }

    @Test
    void badArgumentsExitWithOne() {
        ByteArrayOutputStream err = new ByteArrayOutputStream();
        int code = GaitRun.run(new String[]{"speed=10"}, new PrintStream(new ByteArrayOutputStream()),
                new PrintStream(err, true, StandardCharsets.UTF_8));
        assertEquals(1, code);
        assertTrue(err.toString(StandardCharsets.UTF_8).contains("unknown key"));
    }
}
