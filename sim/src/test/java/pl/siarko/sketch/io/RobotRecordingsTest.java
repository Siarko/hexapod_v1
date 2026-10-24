package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import pl.siarko.cli.files.RobotFiles;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** The replay panel's From robot: complete recordings only, a copy here used, a different one never overwritten */
class RobotRecordingsTest {

    private static byte[] recording(long id) {
        ByteBuffer b = ByteBuffer.allocate(BlackboxFile.HEADER_SIZE + BlackboxFile.RECORD_SIZE).order(ByteOrder.LITTLE_ENDIAN);
        b.put(BlackboxFile.MAGIC);
        b.putShort(12, (short) BlackboxFile.RECORD_SIZE);
        b.putInt(BlackboxFile.HEADER_ID, (int) id);
        return b.array();
    }

    /** The robot's card: /blackbox/<name> -> data, the one being recorded; the downloads asked for */
    private static class FakeRobot implements RobotFiles {
        final Map<String, byte[]> files = new LinkedHashMap<>();
        String recording = null;
        final List<String> gets = new ArrayList<>();

        @Override
        public JSONArray blackboxList() {
            JSONArray list = new JSONArray();
            files.forEach((name, data) -> list.append(new JSONObject().setString("name", name)
                    .setLong("size", data.length).setLong("id", ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN)
                            .getInt(BlackboxFile.HEADER_ID) & 0xFFFFFFFFL)
                    .setFloat("seconds", 75).setBoolean("recording", name.equals(recording))));
            return list;
        }

        @Override
        public byte[] get(String path, Progress progress) {
            gets.add(path);
            byte[] data = files.get(path.substring("/blackbox/".length()));
            progress.update(data.length, data.length);
            return data;
        }

        @Override
        public List<Entry> list(String dir) {
            throw new UnsupportedOperationException();
        }

        @Override
        public void put(String path, byte[] data, Progress progress) {
            throw new UnsupportedOperationException();
        }

        @Override
        public void remove(String path) {
            throw new UnsupportedOperationException();
        }

        @Override
        public void mkdir(String path) {
            throw new UnsupportedOperationException();
        }
    }

    @Test
    void completeRecordingsNewestFirstAndThoseHere(@TempDir Path dir) throws IOException {
        FakeRobot robot = new FakeRobot();
        robot.files.put("00001.hbb", recording(11));
        robot.files.put("00002.hbb", recording(22));
        robot.files.put("00003.hbb", recording(33));
        robot.recording = "00003.hbb";
        Files.createDirectories(dir.resolve("card1"));
        Files.write(dir.resolve("card1/old.hbb"), recording(11));   // pulled earlier, elsewhere below

        List<RobotRecordings.Item> items = RobotRecordings.list(robot, dir);
        assertEquals(List.of("00002.hbb", "00001.hbb"), items.stream().map(RobotRecordings.Item::name).toList());
        assertNull(items.get(0).local());
        assertEquals(dir.resolve("card1/old.hbb"), items.get(1).local());
        assertTrue(items.get(1).label().startsWith("00001  -  1:15  "), items.get(1).label());
        assertTrue(items.get(1).label().endsWith("here"));

        assertEquals(dir.resolve("card1/old.hbb"), RobotRecordings.fetch(robot, items.get(1), dir, RobotFiles.Progress.NONE));
        assertTrue(robot.gets.isEmpty());   // here: not downloaded again
    }

    @Test
    void aDifferentRecordingOfTheSameNameIsKept(@TempDir Path dir) throws IOException {
        FakeRobot robot = new FakeRobot();
        robot.files.put("00001.hbb", recording(44));   // a new card numbers from 00001 again
        byte[] older = recording(11);
        Files.write(dir.resolve("00001.hbb"), older);

        RobotRecordings.Item item = RobotRecordings.list(robot, dir).get(0);
        Path got = RobotRecordings.fetch(robot, item, dir, RobotFiles.Progress.NONE);
        assertEquals(dir.resolve("00001-1.hbb"), got);
        assertArrayEquals(recording(44), Files.readAllBytes(got));
        assertArrayEquals(older, Files.readAllBytes(dir.resolve("00001.hbb")));
        assertEquals(List.of("/blackbox/00001.hbb"), robot.gets);
    }
}
