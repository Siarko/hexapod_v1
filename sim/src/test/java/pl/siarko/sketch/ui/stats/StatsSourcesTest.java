package pl.siarko.sketch.ui.stats;

import org.junit.jupiter.api.Test;
import pl.siarko.sketch.io.BlackboxFile;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.kinematics.gait.FreeGait;
import pl.siarko.sketch.kinematics.gait.ReplayGait;
import processing.data.JSONObject;

import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

/** The stats panel's data from each source: the robot's robotState, a recording at the playhead, the local planner */
class StatsSourcesTest {

    private static final String STATE = "{\"type\":\"robotState\",\"data\":{\"mode\":\"walk\",\"accepts\":true,"
            + "\"posture\":\"standing\",\"height\":80,\"governor\":0.82,\"roll\":2.0,\"pitch\":-1.5,\"battery\":7.95,"
            + "\"batteryMin\":7.87,\"loopMs\":12.4,\"overruns\":3,\"cpu\":[25,62],\"heapKb\":82,\"heapLargestKb\":41,"
            + "\"controller\":\"app\",\"blackbox\":{\"state\":\"recording\",\"file\":66,\"marks\":2},"
            + "\"imu\":{\"up\":[0,0,1],\"level\":true,\"levelAuto\":true},"
            + "\"levelling\":{\"roll\":-2,\"pitch\":1.5,\"limited\":true,\"frozen\":false,\"slopeRoll\":3,\"slopePitch\":-2}}}";

    @Test
    void robotState() {
        RobotLink link = new RobotLink(new ConnectionManager());
        link.handle(JSONObject.parse(STATE));
        StatsSnapshot s = new StatsSnapshot();
        StatsSources.robot(s, link, link.getState(), null, 5000);
        assertEquals(StatsSnapshot.Source.ROBOT, s.source);
        assertEquals(7.95f, s.batteryV, 1e-5);
        assertEquals(7.87f, s.batteryMinV, 1e-5);
        assertEquals(12.4f, s.tickMs, 1e-5);
        assertEquals(3, s.overruns);
        assertEquals(25, s.cpu0);
        assertEquals(62, s.cpu1);
        assertEquals(82, s.heapKb);
        assertEquals(41, s.heapLargestKb);
        assertEquals("app", s.controller);
        assertEquals("REC 66 #2", s.blackbox);
        assertEquals("standing", s.posture);
        assertEquals(80, s.heightMm, 1e-5);
        assertEquals(0.82f, s.governor, 1e-5);
        assertTrue(s.hasImu);
        assertEquals(0, s.imuTiltDeg, 1e-4);
        assertEquals("levelled (auto)", s.imuLevel);
        assertTrue(s.levelOn);
        assertTrue(s.levelLimited);
        assertEquals(3, s.floorRollDeg, 1e-5);
        assertTrue(s.warnings.isEmpty(), s.warnings.toString());
        // not derived without the gait (no telemetry)
        assertTrue(Float.isNaN(s.speed));
    }

    @Test
    void noStateIsAWarning() {
        RobotLink link = new RobotLink(new ConnectionManager());
        StatsSnapshot s = new StatsSnapshot();
        StatsSources.robot(s, link, null, null, 0);
        assertEquals(1, s.warnings.size());
        assertTrue(Float.isNaN(s.batteryV));
    }

    /** The firmware's sample recording at its last tick: the tick's values, the system record of that second */
    @Test
    void recordingAtThePlayhead() throws Exception {
        BlackboxFile file = new BlackboxFile(Path.of(getClass().getResource("/blackbox/sample.hbb").toURI()));
        ReplayGait replay = new ReplayGait();
        replay.load(file);
        BlackboxFile.Tick last = file.getTicks().get(149);
        replay.seek(last.ms);
        StatsSnapshot s = new StatsSnapshot();
        StatsSources.recording(s, replay);
        assertEquals(StatsSnapshot.Source.RECORDING, s.source);
        assertEquals(last.ms, s.timeMs);
        assertEquals(7.6f, s.batteryV, 1e-4);
        assertEquals(0.6f, s.governor, 1e-4);
        assertEquals(5.5f, s.tiltRollDeg, 1e-3);
        assertEquals("walk", s.mode);
        BlackboxFile.SystemRecord sys = file.getSystem().stream().filter(r -> r.ms <= last.ms)
                .reduce((a, b) -> b).orElseThrow();   // the second's record at the playhead
        assertEquals(Math.round(100 - sys.idle[1] * 100), s.cpu1);
        assertEquals(sys.heapFree / 1024, s.heapKb);
        assertEquals("app", s.controller);
        assertTrue(s.hasImu);
        assertEquals("upside down", s.imuState);
        assertTrue(Float.isNaN(s.imuRollDeg));   // beyond the usable tilt
        assertTrue(s.warnings.contains("UPSIDE DOWN"));
    }

    @Test
    void localPlanner() {
        FreeGait gait = new FreeGait();
        StatsSnapshot s = new StatsSnapshot();
        StatsSources.local(s, gait, 0);
        assertEquals(StatsSnapshot.Source.LOCAL, s.source);
        assertFalse(Float.isNaN(s.margin));
        assertEquals(gait.getPlanner().getMinStabilityMargin(), s.marginRequired);
        assertTrue(Float.isNaN(s.batteryV));   // no board
        assertFalse(s.hasImu);
        assertNotNull(s.servos);
    }
}
