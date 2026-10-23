package pl.siarko.cli.files;

import pl.siarko.cli.RobotSession;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Base64;
import java.util.List;
import java.util.zip.CRC32;

/**
 * The SD card over the serial port: the serial link's file messages (firmware web/serialLink.h) - fileList,
 * fileRemove, fileMkdir, fileGet (FILE: lines + CRC), the upload filePut / fileData (acked, per-part CRC, resent)
 * / filePutEnd, blackboxList.
 */
public class SerialFiles implements RobotFiles {

    /** Raw bytes per fileData line (the robot takes up to 512) */
    static final int PART = 512;
    /** No ack for a part in this long: resent, ms */
    static final long ACK_MS = 1000;
    /** Resends of one part before giving up */
    static final int MAX_RESENDS = 10;
    /** An answer / the next FILE: line, ms */
    static final long ANSWER_MS = 5000;

    private final RobotSession session;

    public SerialFiles(RobotSession session) {
        this.session = session;
    }

    private static String message(String type, JSONObject data) {
        return new JSONObject().setString("type", type).setJSONObject("data", data).format(-1);
    }

    private static JSONObject path(String path) {
        return new JSONObject().setString("path", path);
    }

    private static boolean isType(Object o, String type) {
        return o instanceof JSONObject m && m.getString("type", "").equals(type);
    }

    /** Send, then the answer of that type (its data) */
    private JSONObject request(String type, JSONObject data, String answerType, String what) throws IOException {
        session.clearReceived();
        session.send(message(type, data));
        JSONObject answer = session.awaitMessage(m -> m.getString("type", "").equals(answerType), ANSWER_MS);
        if (answer == null) {
            throw new IOException(what + ": no answer from the robot (firmware without serial file support?)");
        }
        return answer.getJSONObject("data");
    }

    /** A fileResult: ok, or its error as the exception */
    private void result(String type, String path, String what) throws IOException {
        JSONObject r = request(type, path(path), "fileResult", what);
        if (!r.getBoolean("ok", false)) {
            throw new IOException(what + ": " + r.getString("error", "failed"));
        }
    }

    @Override
    public List<Entry> list(String dir) throws IOException {
        JSONObject r = request("fileList", path(dir), "fileList", "ls " + dir);
        if (!r.getBoolean("ok", false)) {
            throw new IOException("ls " + dir + ": " + r.getString("error", "failed"));
        }
        JSONArray array = r.getJSONArray("entries");
        List<Entry> entries = new ArrayList<>();
        for (int i = 0; i < array.size(); i++) {
            JSONObject e = array.getJSONObject(i);
            entries.add(new Entry(e.getString("name"), e.getLong("size", 0), e.getBoolean("dir", false)));
        }
        return entries;
    }

    @Override
    public byte[] get(String path, Progress progress) throws IOException {
        session.clearReceived();
        session.send(message("fileGet", path(path)));
        ByteArrayOutputStream data = new ByteArrayOutputStream();
        CRC32 crc = new CRC32();
        long size = -1;
        while (true) {
            Object o = session.await(x -> x instanceof String line && line.startsWith("FILE:"), ANSWER_MS);
            if (o == null) {
                throw new IOException("get " + path + ": the transfer stopped (" + data.size() + " bytes)");
            }
            String body = ((String) o).substring(5);
            if (body.startsWith("ERROR")) {
                throw new IOException("get " + path + ": " + body.substring(Math.min(6, body.length())));
            } else if (body.startsWith("BEGIN")) {
                size = Long.parseLong(body.substring(6).trim());
            } else if (body.startsWith("END")) {
                String[] parts = body.split(" ");
                if (Long.parseLong(parts[1]) != data.size() || Long.parseLong(parts[2], 16) != crc.getValue()) {
                    throw new IOException("get " + path + ": transfer damaged (" + data.size() + " of " + parts[1]
                            + " bytes, CRC mismatch)");
                }
                return data.toByteArray();
            } else {
                byte[] bytes;
                try {
                    bytes = Base64.getDecoder().decode(body);
                } catch (IllegalArgumentException e) {
                    throw new IOException("get " + path + ": a damaged line");
                }
                data.write(bytes, 0, bytes.length);
                crc.update(bytes);
                progress.update(data.size(), size);
            }
        }
    }

    @Override
    public void put(String path, byte[] data, Progress progress) throws IOException {
        String what = "put " + path;
        JSONObject r = request("filePut", path(path).setLong("size", data.length), "fileResult", what);
        if (!r.getBoolean("ok", false)) {
            throw new IOException(what + ": " + r.getString("error", "failed"));
        }
        int offset = 0;
        int resends = 0;
        while (offset < data.length) {
            int length = Math.min(PART, data.length - offset);
            CRC32 crc = new CRC32();
            crc.update(data, offset, length);
            byte[] part = new byte[length];
            System.arraycopy(data, offset, part, 0, length);
            session.clearReceived();
            session.send(message("fileData", new JSONObject().setInt("offset", offset)
                    .setString("data", Base64.getEncoder().encodeToString(part))
                    .setString("crc", String.format("%08x", crc.getValue()))));
            Object answer = session.await(o -> isType(o, "fileAck") || isType(o, "fileResult"), ACK_MS);
            if (answer instanceof JSONObject m && m.getString("type").equals("fileResult")) {
                throw new IOException(what + ": " + m.getJSONObject("data").getString("error", "failed"));
            }
            int robotHas = answer == null ? offset : ((JSONObject) answer).getJSONObject("data").getInt("offset", offset);
            if (robotHas == offset + length) {
                resends = 0;
            } else if (++resends > MAX_RESENDS) {
                throw new IOException(what + ": the robot does not take part " + offset + " (" + MAX_RESENDS + " resends)");
            }
            offset = robotHas;
            progress.update(offset, data.length);
        }
        CRC32 crc = new CRC32();
        crc.update(data);
        JSONObject end = request("filePutEnd", new JSONObject().setString("crc", String.format("%08x", crc.getValue())),
                "fileResult", what);
        if (!end.getBoolean("ok", false)) {
            throw new IOException(what + ": " + end.getString("error", "failed"));
        }
    }

    @Override
    public void remove(String path) throws IOException {
        result("fileRemove", path, "rm " + path);
    }

    @Override
    public void mkdir(String path) throws IOException {
        result("fileMkdir", path, "mkdir " + path);
    }

    @Override
    public JSONArray blackboxList() throws IOException {
        session.clearReceived();
        session.send("{\"type\":\"blackboxList\"}");
        JSONObject answer = session.awaitMessage(m -> m.getString("type", "").equals("blackboxList"), ANSWER_MS);
        if (answer == null) {
            throw new IOException("blackboxList: no answer from the robot");
        }
        return answer.getJSONArray("data");
    }
}
