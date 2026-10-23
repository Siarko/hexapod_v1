package pl.siarko.cli.files;

import processing.data.JSONArray;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.ConnectException;
import java.net.HttpURLConnection;
import java.net.NoRouteToHostException;
import java.net.SocketTimeoutException;
import java.net.URI;
import java.net.URLEncoder;
import java.nio.charset.StandardCharsets;
import java.util.List;

/**
 * The SD card over Wi-Fi: the robot's HTTP file API (firmware web/fileApi.h) and /api/blackbox. HttpURLConnection
 * for its read timeout: it limits each read (a robot gone mid-transfer - reset, out of range - ends the command),
 * where HttpClient's timeout stops at the headers and a stalled body would block forever.
 */
public class HttpFiles implements RobotFiles {

    private static final int CONNECT_TIMEOUT_MS = 5000;
    /** No byte for this long: the transfer is dead (like sd.py's urlopen timeout) */
    private static final int READ_TIMEOUT_MS = 30000;

    private final String base;

    public HttpFiles(String host) {
        this.base = "http://" + host;
    }

    private String url(String endpoint, String path) {
        // '/' kept readable, a space as %20 (the robot decodes both)
        String encoded = URLEncoder.encode(path, StandardCharsets.UTF_8).replace("%2F", "/").replace("+", "%20");
        return base + endpoint + "?path=" + encoded;
    }

    /**
     * One request: method, the body to send (null: none), the answer's body (progress while reading).
     * @throws IOException "what: status text" for the robot's refusals, "what: reason" for the rest
     */
    private byte[] request(String method, String url, byte[] body, String what, Progress progress) throws IOException {
        HttpURLConnection c = null;
        try {
            c = (HttpURLConnection) URI.create(url).toURL().openConnection();
            c.setRequestMethod(method);
            c.setConnectTimeout(CONNECT_TIMEOUT_MS);
            c.setReadTimeout(READ_TIMEOUT_MS);
            if (body != null) {
                c.setDoOutput(true);
                c.setFixedLengthStreamingMode(body.length);
                c.setRequestProperty("Content-Type", "application/octet-stream");
                try (OutputStream out = c.getOutputStream()) {
                    out.write(body);
                }
            }
            int status = c.getResponseCode();
            if (status != 200) {
                InputStream error = c.getErrorStream();
                String text = error == null ? "" : new String(error.readAllBytes(), StandardCharsets.UTF_8);
                throw new IOException(what + ": " + status + " " + text);
            }
            long total = c.getContentLengthLong();
            try (InputStream in = c.getInputStream()) {
                ByteArrayOutputStream out = new ByteArrayOutputStream(total > 0 ? (int) total : 4096);
                byte[] buffer = new byte[16384];
                for (int n; (n = in.read(buffer)) > 0; ) {
                    out.write(buffer, 0, n);
                    progress.update(out.size(), total);
                }
                if (total >= 0 && out.size() != total) {
                    throw new IOException(what + ": " + out.size() + " of " + total + " bytes");
                }
                return out.toByteArray();
            }
        } catch (ConnectException | NoRouteToHostException e) {
            throw new IOException("cannot reach " + base + " (" + e.getMessage() + ") - on the robot's Wi-Fi?");
        } catch (SocketTimeoutException e) {
            throw new IOException(what + ": the robot stopped answering (" + e.getMessage() + ")");
        } catch (IOException e) {
            String message = e.getMessage();
            throw message != null && message.startsWith(what) ? e : new IOException(what + ": " + e);
        } finally {
            if (c != null) {
                c.disconnect();
            }
        }
    }

    @Override
    public List<Entry> list(String dir) throws IOException {
        byte[] body = request("GET", url("/api/ls", dir), null, "ls " + dir, Progress.NONE);
        return Entry.parse(JSONArray.parse(new String(body, StandardCharsets.UTF_8)));
    }

    @Override
    public byte[] get(String path, Progress progress) throws IOException {
        return request("GET", url("/api/file", path), null, "get " + path, progress);
    }

    @Override
    public void put(String path, byte[] data, Progress progress) throws IOException {
        request("PUT", url("/api/file", path), data, "put " + path, Progress.NONE);
        progress.update(data.length, data.length);
    }

    @Override
    public void remove(String path) throws IOException {
        request("DELETE", url("/api/file", path), null, "rm " + path, Progress.NONE);
    }

    @Override
    public void mkdir(String path) throws IOException {
        request("POST", url("/api/mkdir", path), new byte[0], "mkdir " + path, Progress.NONE);
    }

    @Override
    public JSONArray blackboxList() throws IOException {
        byte[] body = request("GET", base + "/api/blackbox", null, "/api/blackbox", Progress.NONE);
        return JSONArray.parse(new String(body, StandardCharsets.UTF_8));
    }
}
