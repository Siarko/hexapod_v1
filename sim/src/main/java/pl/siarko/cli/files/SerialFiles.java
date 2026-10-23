package pl.siarko.cli.files;

import pl.siarko.cli.RobotSession;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.util.Base64;
import java.util.List;
import java.util.zip.CRC32;

/**
 * The SD card over the serial port: the serial link's file messages (firmware web/serialLink.h) - fileList,
 * fileRemove, fileMkdir, fileGet (FILE: lines + CRC), the upload filePut / fileData (acked, per-part CRC, resent)
 * / filePutEnd, fileCancel when the host gives up, blackboxList.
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
    private static final String CANCEL = "{\"type\":\"fileCancel\"}";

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

    /** An answer with ok / error: its data, or its error as the exception */
    private static JSONObject ok(JSONObject answer, String what) throws IOException {
        if (!answer.getBoolean("ok", false)) {
            throw new IOException(what + ": " + answer.getString("error", "failed"));
        }
        return answer;
    }

    @Override
    public List<Entry> list(String dir) throws IOException {
        String what = "ls " + dir;
        return Entry.parse(ok(request("fileList", path(dir), "fileList", what), what).getJSONArray("entries"));
    }

    /**
     * FILE:BEGIN, the data lines, FILE:END with size and CRC. Any failure (and Ctrl+C) tells the robot to stop - it
     * would stream the rest and send nothing else meanwhile.
     */
    @Override
    public byte[] get(String path, Progress progress) throws IOException {
        session.clearReceived();
        session.sendOnExit(CANCEL);
        session.send(message("fileGet", path(path)));
        boolean done = false;
        try {
            byte[] data = receive(path, progress);
            done = true;
            return data;
        } finally {
            session.clearOnExit();
            if (!done) {
                session.send(CANCEL);
            }
        }
    }

    private byte[] receive(String path, Progress progress) throws IOException {
        String what = "get " + path;
        ByteArrayOutputStream data = new ByteArrayOutputStream();
        CRC32 crc = new CRC32();
        long size = -1;
        while (true) {
            Object o = session.await(x -> x instanceof String line && line.startsWith("FILE:"), ANSWER_MS);
            if (o == null) {
                throw new IOException(what + ": the transfer stopped (" + data.size() + " bytes)");
            }
            String body = ((String) o).substring(5);
            // the control lines by their word + a space: a base64 data line may start with "END" as well
            try {
                if (body.startsWith("ERROR ")) {
                    throw new IOException(what + ": " + body.substring(6));
                } else if (body.startsWith("BEGIN ")) {
                    size = Long.parseLong(body.substring(6).trim());
                } else if (body.startsWith("END ")) {
                    String[] parts = body.split(" ");
                    if (Long.parseLong(parts[1]) != data.size() || Long.parseLong(parts[2], 16) != crc.getValue()) {
                        throw new IOException(what + ": transfer damaged (" + data.size() + " of " + parts[1]
                                + " bytes, CRC mismatch)");
                    }
                    return data.toByteArray();
                } else {
                    byte[] bytes = Base64.getDecoder().decode(body);
                    data.write(bytes, 0, bytes.length);
                    crc.update(bytes);
                    progress.update(data.size(), size);
                }
            } catch (IllegalArgumentException | IndexOutOfBoundsException e) {   // NumberFormatException too
                throw new IOException(what + ": a damaged line (" + e.getMessage() + ")");
            }
        }
    }

    @Override
    public void put(String path, byte[] data, Progress progress) throws IOException {
        String what = "put " + path;
        ok(request("filePut", path(path).setLong("size", data.length), "fileResult", what), what);
        session.sendOnExit(CANCEL);   // Ctrl+C: the robot drops the .part at once (not after 5 s)
        boolean done = false;
        try {
            sendParts(data, progress, what);
            CRC32 crc = new CRC32();
            crc.update(data);
            JSONObject end = request("filePutEnd", new JSONObject().setString("crc", String.format("%08x", crc.getValue())),
                    "fileResult", what);
            done = true;   // ended by the robot either way
            ok(end, what);
        } finally {
            session.clearOnExit();
            if (!done) {
                session.send(CANCEL);
            }
        }
    }

    private void sendParts(byte[] data, Progress progress, String what) throws IOException {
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
            if (isType(answer, "fileResult")) {
                throw new IOException(what + ": " + ((JSONObject) answer).getJSONObject("data").getString("error", "failed"));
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
    }

    @Override
    public void remove(String path) throws IOException {
        String what = "rm " + path;
        ok(request("fileRemove", path(path), "fileResult", what), what);
    }

    @Override
    public void mkdir(String path) throws IOException {
        String what = "mkdir " + path;
        ok(request("fileMkdir", path(path), "fileResult", what), what);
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
