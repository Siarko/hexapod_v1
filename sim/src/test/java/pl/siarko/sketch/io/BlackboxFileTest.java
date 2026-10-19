package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;

import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

class BlackboxFileTest {

    /** Written by the firmware's own test (firmware/test/test_blackbox: test_writes_a_sample_for_the_decoder) */
    private static Path sample() throws Exception {
        return Path.of(BlackboxFileTest.class.getResource("/blackbox/sample.hbb").toURI());
    }

    @Test
    void readsTheFirmwaresSample() throws Exception {
        BlackboxFile file = new BlackboxFile(sample());
        assertEquals(42, file.getSession());
        assertEquals("test", file.getBuild());
        assertEquals(150, file.getTicks().size());
        BlackboxFile.Tick first = file.getTicks().get(0);
        assertEquals(1000, first.ms);
        assertEquals("walk", first.modeName());
        assertEquals("standing", first.postureName());
        assertEquals(100, first.sticks[1]);
        assertEquals(80, first.pose[2], 1e-4);
        assertEquals(Math.PI / 4, first.joints[0], 1e-4);
        assertEquals(7.6f, first.batteryV, 1e-4);
        assertEquals(1, first.governor, 1e-4);
        assertEquals(0.6f, file.getTicks().get(149).governor, 1e-4);
        assertEquals(Math.toRadians(5.5), file.getTicks().get(149).roll, 1e-4);   // 0.1 rad in 0.5 deg steps
        assertEquals(2, file.getEvents().size());
        BlackboxFile.Event mark = file.getEvents().get(1);
        assertEquals(BlackboxFile.EV_MARK, mark.code);
        assertEquals("leg 3 looked weak", mark.text);
        assertEquals(1000 + 75 * 20, mark.ms);
        // no clock event, but the header's start time: 2026-10-19 20:00:00 UTC at startMs 1000
        assertEquals(java.time.format.DateTimeFormatter.ofPattern("HH:mm:ss").withZone(java.time.ZoneId.systemDefault())
                .format(java.time.Instant.ofEpochMilli(1792440000000L)), file.wallClock(1000));
    }

    @Test
    void findsTheTickAtATime() throws Exception {
        BlackboxFile file = new BlackboxFile(sample());
        assertEquals(0, file.tickIndexAt(0));
        assertEquals(0, file.tickIndexAt(1019));
        assertEquals(1, file.tickIndexAt(1020));
        assertEquals(149, file.tickIndexAt(1_000_000));
    }
}
