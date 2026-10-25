package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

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
        // version 4: the planner's velocity, the stick mode TILT, the crawl's next leg
        assertTrue(first.hasVelocity);
        assertEquals(80, first.velocity[1], 1e-4);
        assertEquals(-0.15f, first.velocity[2], 1e-4);
        assertEquals(2.5f, first.heightSpeed, 1e-4);
        assertEquals(-1, first.crawlNext);
        assertEquals(0, first.flags2);
        assertEquals(BlackboxFile.FLAG2_TILT | BlackboxFile.FLAG2_IMU_UP | BlackboxFile.FLAG2_IMU_DOWN,
                file.getTicks().get(149).flags2);
        assertFalse(first.hasImu);
        // the IMU's up vector: roll -0.1, pitch 0.05 rad (Euler angles, upright), the last tick upside down
        BlackboxFile.Tick tilted = file.getTicks().get(148);
        assertTrue(tilted.hasImu);
        assertEquals(-0.1f, ImuUp.roll(tilted.imuUp), 1e-4);
        assertEquals(0.05f, ImuUp.pitch(tilted.imuUp), 1e-4);
        assertEquals(0.122f, tilted.imuYawRate, 1e-6);
        BlackboxFile.Tick last = file.getTicks().get(149);
        assertTrue(last.imuUp[2] < 0);
        assertEquals(173.6, Math.toDegrees(ImuUp.tilt(last.imuUp)), 0.1);
        assertFalse(ImuUp.usable(last.imuUp));
        assertEquals(3, file.getSystem().size());
        BlackboxFile.SystemRecord system = file.getSystem().get(1);
        assertEquals(1000 + 99 * 20, system.ms);
        assertEquals("app", system.controllerName());
        assertEquals(1, system.wifiClients);
        assertEquals(90000 - 99 * 100, system.heapFree);
        assertEquals(80000, system.heapMin);
        assertEquals(0.35f, system.idle[1], 1e-4);
        assertEquals(3000, system.stackFree[0]);
        assertEquals(-1, system.stackFree[3]);
        assertEquals(13000, system.loopMaxUs);
        assertEquals(12, system.queueMax);
        assertEquals(2, file.getEvents().size());
        BlackboxFile.Event mark = file.getEvents().get(1);
        assertEquals(BlackboxFile.EV_MARK, mark.code);
        assertEquals("leg 3 looked weak", mark.text);
        assertEquals(1000 + 75 * 20, mark.ms);
        // no clock event, but the header's start time: 2026-10-19 20:00:00 UTC at startMs 1000
        assertEquals(java.time.format.DateTimeFormatter.ofPattern("HH:mm:ss").withZone(java.time.ZoneId.systemDefault())
                .format(java.time.Instant.ofEpochMilli(1792440000000L)), file.wallClock(1000));
    }

    /** The firmware's test writes the sample fresh on every run: this copy must be it (the layout changed under it once) */
    private static final Path FRESH = Path.of("..", "firmware", ".pio", "blackbox_sample.hbb");

    @Test
    void theCopyIsTheFirmwaresCurrentSample() throws Exception {
        assumeTrue(Files.exists(FRESH), "run the firmware's tests first (pio test -e native)");
        assertArrayEquals(Files.readAllBytes(FRESH), Files.readAllBytes(sample()),
                "the layout changed: cp firmware/.pio/blackbox_sample.hbb sim/src/test/resources/blackbox/sample.hbb");
        // the header fields read by offset (the CLI's Recordings: HEADER_ID)
        ByteBuffer header = ByteBuffer.wrap(Files.readAllBytes(sample())).order(ByteOrder.LITTLE_ENDIAN);
        assertEquals(0x12345679, header.getInt(BlackboxFile.HEADER_ID));
        assertEquals(1000, header.getInt(BlackboxFile.HEADER_START_MS));
        assertEquals(1792440000000L, header.getLong(BlackboxFile.HEADER_START_UNIX_MS));
    }

    /** tools/blackbox.py decodes the same sample to the same values (when python3 is there) */
    @Test
    void thePythonDecoderAgrees() throws Exception {
        String script = "import sys; sys.path.insert(0, 'tools'); import blackbox as bb\n"
                + "h, t, e, s = bb.read(sys.argv[1])\n"
                + "print(h['session'], h['build'], h['startMs'], len(t), t[0]['ms'], t[0]['mode'], t[0]['posture'], "
                + "t[0]['sticks'][1], round(t[0]['pose'][2], 3), t[0]['joints'][0], round(t[0]['batteryV'], 3), "
                + "round(t[149]['governor'], 3), len(e), e[1]['text'], t[0]['velocity'][1], t[149]['flags2'], len(s), "
                + "s[1]['heapFree'], s[1]['idle'][1], t[0]['imu'], round(t[148]['imu']['roll'], 1), "
                + "round(t[148]['imu']['pitch'], 1), round(t[149]['imu']['tilt'], 1), t[149]['imu']['roll'])\n";
        Process p;
        try {
            p = new ProcessBuilder("python3", "-c", script, sample().toAbsolutePath().toString())
                    .directory(Path.of("..", "firmware").toFile()).redirectErrorStream(true).start();
        } catch (java.io.IOException noPython) {
            assumeTrue(false, "no python3");
            return;
        }
        assertTrue(p.waitFor(20, TimeUnit.SECONDS));
        String out = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.exitValue(), out);
        BlackboxFile file = new BlackboxFile(sample());
        BlackboxFile.Tick first = file.getTicks().get(0);
        assertEquals("42 test 1000 150 1000 2 2 100 80.0 " + Math.round(Math.toDegrees(first.joints[0]) * 10) / 10.0
                + " 7.6 0.6 2 leg 3 looked weak 80.0 13 3 80100 0.35 None -5.7 2.9 173.6 None", out);
    }

    /** A recording of an older format (record.h before version 4: 80 B records): a tick and an event */
    private static Path olderFormat(int version, java.nio.file.Path dir) throws Exception {
        ByteBuffer b = ByteBuffer.allocate(BlackboxFile.HEADER_SIZE + 2 * BlackboxFile.RECORD_SIZE_V3).order(ByteOrder.LITTLE_ENDIAN);
        b.put(BlackboxFile.MAGIC);
        b.putShort(8, (short) version).putShort(10, (short) BlackboxFile.HEADER_SIZE)
                .putShort(12, (short) BlackboxFile.RECORD_SIZE_V3).putShort(14, (short) 6);
        b.putInt(16, 5).putInt(BlackboxFile.HEADER_START_MS, 100);
        int o = BlackboxFile.HEADER_SIZE;
        b.put(o, (byte) 1).put(o + 1, (byte) BlackboxFile.MODE_WALK).put(o + 2, (byte) 2).putInt(o + 4, 120);
        b.put(o + 9, (byte) (BlackboxFile.FLAG_FRESH | BlackboxFile.FLAG_DANCE));
        b.putFloat(o + 28, 70);                   // z
        b.putShort(o + 36, (short) 450);          // leg 0 coxa, 0.1 deg
        b.putShort(o + 72, (short) 7400);         // battery mV
        if (version == 3) {
            b.put(o + 74, (byte) 10).put(o + 75, (byte) -4);   // roll 5 deg, pitch -2 deg (0.5 deg)
        } else {
            b.putShort(o + 74, (short) 7300);     // the battery minimum
        }
        b.putShort(o + 76, (short) 9000);         // work us
        if (version == 1) {
            b.putShort(o + 78, (short) 300);      // dropped, 16 bit
        } else {
            b.put(o + 78, (byte) 7).put(o + 79, (byte) 100);   // dropped 8 bit, governor x 200
        }
        o += BlackboxFile.RECORD_SIZE_V3;
        b.put(o, (byte) 2).put(o + 1, (byte) BlackboxFile.EV_MARK).putInt(o + 4, 130).putInt(o + 8, 1);
        b.put(o + 16, "old mark".getBytes(StandardCharsets.UTF_8));
        Path path = dir.resolve("v" + version + ".hbb");
        Files.write(path, b.array());
        return path;
    }

    @Test
    void readsTheOlderFormats(@org.junit.jupiter.api.io.TempDir Path dir) throws Exception {
        for (int version = 1; version <= 3; version++) {
            BlackboxFile file = new BlackboxFile(olderFormat(version, dir));
            assertEquals(1, file.getTicks().size(), "version " + version);
            BlackboxFile.Tick t = file.getTicks().get(0);
            assertEquals(120, t.ms);
            assertEquals("walk", t.modeName());
            assertEquals(70, t.pose[2], 1e-4);
            assertEquals(Math.PI / 4, t.joints[0], 1e-4);
            assertEquals(7.4f, t.batteryV, 1e-4);
            assertEquals(9000, t.workUs);
            assertEquals(BlackboxFile.FLAG_FRESH | BlackboxFile.FLAG_DANCE, t.flags);
            assertFalse(t.hasVelocity);
            assertEquals(-1, t.crawlNext);
            assertEquals(version == 3 ? 7.4f : 7.3f, t.batteryMinV, 1e-4);
            assertEquals(version == 3 ? Math.toRadians(5) : 0, t.roll, 1e-4);
            assertEquals(version == 3 ? Math.toRadians(-2) : 0, t.pitch, 1e-4);
            assertEquals(version == 1 ? 300 : 7, t.dropped);
            assertEquals(version == 1 ? 1 : 0.5f, t.governor, 1e-4);
            assertEquals("old mark", file.getEvents().get(0).text);
            assertTrue(file.getSystem().isEmpty());
        }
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
