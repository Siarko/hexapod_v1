package pl.siarko.cli.files;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import pl.siarko.cli.CliException;
import pl.siarko.cli.RobotSession;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.IConnection;
import pl.siarko.sketch.io.handlers.EventType;
import pl.siarko.sketch.io.handlers.IConnectionEvent;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.util.Base64;
import java.util.Map;
import java.util.Random;
import java.util.TreeMap;
import java.util.zip.CRC32;

import static org.junit.jupiter.api.Assertions.*;

/** The serial link's file messages (firmware web/serialLink.h) against a fake robot that loses and damages lines */
class SerialFilesTest {

    /** The robot's side, answering on the caller's thread like the serial port's listener would */
    static class FakeRobot implements IConnection {
        final Map<String, byte[]> files = new TreeMap<>();
        IConnectionEvent handler;
        boolean connected;
        /** The next fileData lines lost on the way (no answer) / damaged (a byte lost: its CRC is wrong) */
        int lose, damage;
        int partsWritten;
        boolean damageNextGet;
        int cancels;
        private String uploadPath;
        private int uploadSize;
        private ByteArrayOutputStream upload;

        @Override
        public void connect(ConnectionManager.ConnectionConfig config) {
            connected = true;
            handler.onEvent(EventType.CONNECT, "fake");
        }

        @Override
        public boolean isConnected() {
            return connected;
        }

        @Override
        public void close() {
            connected = false;
        }

        @Override
        public void onEvent(IConnectionEvent handler) {
            this.handler = handler;
        }

        private void line(String text) {
            handler.onEvent(EventType.MESSAGE, text);
        }

        private void json(String type, Object data) {
            JSONObject m = new JSONObject().setString("type", type);
            if (data instanceof JSONArray a) {
                m.setJSONArray("data", a);
            } else {
                m.setJSONObject("data", (JSONObject) data);
            }
            line("JSON:" + m.format(-1));
            handler.onEvent(EventType.MESSAGE_JSON, m);
        }

        private void result(String op, String path, String error) {
            json("fileResult", new JSONObject().setString("op", op).setString("path", path)
                    .setBoolean("ok", error == null).setString("error", error == null ? "" : error));
        }

        private static long crc(byte[] data) {
            CRC32 c = new CRC32();
            c.update(data);
            return c.getValue();
        }

        @Override
        public void sendText(String message) {
            JSONObject m = JSONObject.parse(message);
            JSONObject d = m.hasKey("data") ? m.getJSONObject("data") : new JSONObject();
            String path = d.getString("path", "");
            switch (m.getString("type")) {
                case "hello" -> json("robotState", new JSONObject().setString("mode", "menu"));
                case "fileCancel" -> cancels++;
                case "fileList" -> {
                    JSONArray entries = new JSONArray();
                    files.forEach((p, data) -> entries.append(new JSONObject().setString("name", p.substring(1))
                            .setLong("size", data.length).setBoolean("dir", false)));
                    json("fileList", new JSONObject().setString("path", path).setBoolean("ok", true).setJSONArray("entries", entries));
                }
                case "fileRemove" -> result("remove", path, files.remove(path) == null ? "not found" : null);
                case "filePut" -> {
                    uploadPath = path;
                    uploadSize = d.getInt("size");
                    upload = new ByteArrayOutputStream();
                    result("put", path, null);
                }
                case "fileData" -> {
                    if (lose > 0) {
                        lose--;
                        return;
                    }
                    byte[] part = Base64.getDecoder().decode(d.getString("data"));
                    boolean intact = damage == 0 && Long.parseLong(d.getString("crc"), 16) == crc(part);
                    if (damage > 0) {
                        damage--;
                    }
                    if (intact && d.getInt("offset") == upload.size() && upload.size() + part.length <= uploadSize) {
                        upload.write(part, 0, part.length);
                        partsWritten++;
                    }
                    json("fileAck", new JSONObject().setInt("offset", upload.size()));
                }
                case "filePutEnd" -> {
                    byte[] data = upload.toByteArray();
                    boolean ok = data.length == uploadSize && Long.parseLong(d.getString("crc"), 16) == crc(data);
                    if (ok) {
                        files.put(uploadPath, data);
                    }
                    result("put", uploadPath, ok ? null : "crc mismatch");
                }
                case "fileGet" -> {
                    byte[] data = files.get(path);
                    if (data == null) {
                        line("FILE:ERROR not found");
                        return;
                    }
                    line("FILE:BEGIN " + data.length);
                    for (int i = 0; i < data.length; i += 192) {
                        byte[] part = java.util.Arrays.copyOfRange(data, i, Math.min(data.length, i + 192));
                        line("FILE:" + Base64.getEncoder().encodeToString(part));
                    }
                    long crc = crc(data) ^ (damageNextGet ? 1 : 0);
                    line(String.format("FILE:END %d %08x", data.length, crc));
                }
                default -> { }
            }
        }
    }

    private FakeRobot robot;
    private RobotSession session;
    private SerialFiles files;

    @BeforeEach
    void connect() throws CliException {
        robot = new FakeRobot();
        session = new RobotSession(robot);
        session.open();
        files = new SerialFiles(session);
    }

    @AfterEach
    void close() {
        session.close();
    }

    private static byte[] random(int size) {
        byte[] data = new byte[size];
        new Random(size).nextBytes(data);
        return data;
    }

    @Test
    void putAndGetBack() throws IOException {
        byte[] data = random(5000);
        files.put("/a.bin", data, RobotFiles.Progress.NONE);
        assertArrayEquals(data, robot.files.get("/a.bin"));
        assertArrayEquals(data, files.get("/a.bin", RobotFiles.Progress.NONE));
        assertEquals(10, robot.partsWritten);   // 512 B parts, each written once
    }

    @Test
    void lostAndDamagedPartsAreResent() throws IOException {
        byte[] data = random(3000);
        robot.lose = 2;
        robot.damage = 3;
        files.put("/b.bin", data, RobotFiles.Progress.NONE);
        assertArrayEquals(data, robot.files.get("/b.bin"));
        assertEquals(6, robot.partsWritten);
    }

    @Test
    void aRobotThatNeverTakesAPartGivesUp() {
        robot.damage = 1000;
        IOException e = assertThrows(IOException.class, () -> files.put("/c.bin", random(100), RobotFiles.Progress.NONE));
        assertTrue(e.getMessage().contains("resends"), e.getMessage());
        assertFalse(robot.files.containsKey("/c.bin"));
    }

    /** A data line may begin with the letters of a control word: 0x10 0xD0 0xC0 = "END..." in base64 */
    @Test
    void aDataLineStartingWithEndIsData() throws IOException {
        byte[] data = random(1000);
        data[0] = 0x10;
        data[1] = (byte) 0xD0;
        data[2] = (byte) 0xC0;
        assertTrue(Base64.getEncoder().encodeToString(java.util.Arrays.copyOf(data, 3)).startsWith("END"));
        robot.files.put("/end.bin", data);
        assertArrayEquals(data, files.get("/end.bin", RobotFiles.Progress.NONE));
        assertEquals(0, robot.cancels);
    }

    @Test
    void aFailedTransferIsCancelledOnTheRobot() throws IOException {
        files.put("/f.bin", random(1000), RobotFiles.Progress.NONE);
        robot.damageNextGet = true;
        assertThrows(IOException.class, () -> files.get("/f.bin", RobotFiles.Progress.NONE));
        assertEquals(1, robot.cancels);   // it would stream the rest of the file otherwise
        robot.damage = 1000;
        assertThrows(IOException.class, () -> files.put("/g.bin", random(100), RobotFiles.Progress.NONE));
        assertEquals(2, robot.cancels);   // the .part dropped at once
    }

    @Test
    void aDamagedDownloadIsRefused() throws IOException {
        files.put("/d.bin", random(1000), RobotFiles.Progress.NONE);
        robot.damageNextGet = true;
        IOException e = assertThrows(IOException.class, () -> files.get("/d.bin", RobotFiles.Progress.NONE));
        assertTrue(e.getMessage().contains("CRC"), e.getMessage());
    }

    @Test
    void theRobotsRefusalIsTheError() throws IOException {
        assertEquals("rm /x: not found", assertThrows(IOException.class, () -> files.remove("/x")).getMessage());
        assertEquals("get /x: not found", assertThrows(IOException.class,
                () -> files.get("/x", RobotFiles.Progress.NONE)).getMessage());
        files.put("/e.bin", random(10), RobotFiles.Progress.NONE);
        assertEquals(new RobotFiles.Entry("e.bin", 10, false), files.list("/").get(0));
        files.remove("/e.bin");
        assertTrue(files.list("/").isEmpty());
    }
}
