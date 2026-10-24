package pl.siarko.sketch.kinematics.gait;

import org.junit.jupiter.api.Test;
import pl.siarko.sketch.io.BlackboxFile;

import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

/**
 * A recording played back: seeking (the second before the target through the servo model), playing at a speed, the
 * end. The firmware's sample (test_blackbox): 150 ticks from 1000 ms every 20 ms, y + 1.6 mm a tick for 100 ticks.
 */
class ReplayGaitTest {

    private static ReplayGait loaded() throws Exception {
        ReplayGait replay = new ReplayGait();
        replay.load(new BlackboxFile(Path.of(ReplayGaitTest.class.getResource("/blackbox/sample.hbb").toURI())));
        return replay;
    }

    @Test
    void loadingShowsTheStart() throws Exception {
        ReplayGait replay = loaded();
        assertEquals(1000, replay.getTimeMs());
        assertEquals(1000, replay.currentTick().ms);
        assertFalse(replay.isPlaying());
        assertTrue(replay.update(0.1));   // paused: stays, but shows it
        assertEquals(1000, replay.getTimeMs());
    }

    @Test
    void seekingPlaysTheSecondBefore() throws Exception {
        ReplayGait replay = loaded();
        replay.seek(2500);
        assertEquals(2500, replay.getTimeMs());
        assertEquals(2500, replay.currentTick().ms);
        assertEquals(75 * 1.6f, replay.getBodyPose().y, 1e-3);
        assertTrue(replay.getServos().isStarted());
        assertEquals(80, replay.actualSpeed(), 0.5);   // 1.6 mm / 20 ms
        // outside the recording: its ends
        replay.seek(0);
        assertEquals(1000, replay.getTimeMs());
        replay.seek(1_000_000);
        assertEquals(3980, replay.getTimeMs());
    }

    @Test
    void playsAtItsSpeedAndStopsAtTheEnd() throws Exception {
        ReplayGait replay = loaded();
        replay.setSpeed(0.5f);
        replay.setPlaying(true);
        for (int k = 0; k < 10; k++) {
            replay.update(0.1);
        }
        assertEquals(1500, replay.getTimeMs());   // 1 s at half speed
        replay.setSpeed(4);
        for (int k = 0; k < 20 && replay.isPlaying(); k++) {
            replay.update(0.1);
        }
        assertFalse(replay.isPlaying());
        assertEquals(3980, replay.currentTick().ms);
        replay.setPlaying(true);   // at the end: from the start again
        assertTrue(replay.isPlaying());
        assertEquals(1000, replay.getTimeMs());
    }
}
