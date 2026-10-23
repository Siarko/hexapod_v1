package pl.siarko.cli.files;

import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.URI;
import java.net.URLEncoder;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.nio.charset.StandardCharsets;
import java.time.Duration;
import java.util.ArrayList;
import java.util.List;

/** The SD card over Wi-Fi: the robot's HTTP file API (firmware web/fileApi.h) and /api/blackbox */
public class HttpFiles implements RobotFiles {

    /** A short request; a transfer gets its own time (HttpClient's timeout covers the whole body, not one read) */
    private static final Duration TIMEOUT = Duration.ofSeconds(30);
    /** The slowest transfer still accepted: well below the robot's ~180 KB/s */
    private static final long MIN_BYTES_PER_SECOND = 20 * 1024;
    /** The largest download expected (a long black box recording) - its time limit */
    private static final long LONGEST_DOWNLOAD = 64L * 1024 * 1024;

    private static Duration transferTime(long bytes) {
        return TIMEOUT.plusSeconds(bytes / MIN_BYTES_PER_SECOND);
    }

    private final String base;
    private final HttpClient client = HttpClient.newBuilder().connectTimeout(Duration.ofSeconds(5)).build();

    public HttpFiles(String host) {
        this.base = "http://" + host;
    }

    private URI uri(String endpoint, String path) {
        // '/' kept readable, a space as %20 (the robot decodes both)
        String encoded = URLEncoder.encode(path, StandardCharsets.UTF_8).replace("%2F", "/").replace("+", "%20");
        return URI.create(base + endpoint + "?path=" + encoded);
    }

    private byte[] send(HttpRequest.Builder request, String what) throws IOException {
        return send(request, what, TIMEOUT);
    }

    private byte[] send(HttpRequest.Builder request, String what, Duration timeout) throws IOException {
        try {
            HttpResponse<byte[]> response = client.send(request.timeout(timeout).build(), HttpResponse.BodyHandlers.ofByteArray());
            if (response.statusCode() != 200) {
                throw new IOException(what + ": " + response.statusCode() + " " + new String(response.body(), StandardCharsets.UTF_8));
            }
            return response.body();
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            throw new IOException(what + ": interrupted");
        } catch (java.net.ConnectException | java.net.http.HttpConnectTimeoutException e) {
            throw new IOException("cannot reach " + base + " (" + e.getMessage() + ") - on the robot's Wi-Fi?");
        } catch (IOException e) {
            throw e.getMessage() != null && e.getMessage().startsWith(what) ? e : new IOException(what + ": " + e);
        }
    }

    @Override
    public List<Entry> list(String dir) throws IOException {
        JSONArray array = JSONArray.parse(new String(send(HttpRequest.newBuilder(uri("/api/ls", dir)), "ls " + dir), StandardCharsets.UTF_8));
        List<Entry> entries = new ArrayList<>();
        for (int i = 0; i < array.size(); i++) {
            JSONObject e = array.getJSONObject(i);
            entries.add(new Entry(e.getString("name"), e.getLong("size", 0), e.getBoolean("dir", false)));
        }
        return entries;
    }

    @Override
    public byte[] get(String path, Progress progress) throws IOException {
        try {
            HttpRequest request = HttpRequest.newBuilder(uri("/api/file", path)).timeout(transferTime(LONGEST_DOWNLOAD)).build();
            HttpResponse<InputStream> response = client.send(request, HttpResponse.BodyHandlers.ofInputStream());
            try (InputStream in = response.body()) {
                if (response.statusCode() != 200) {
                    throw new IOException("get " + path + ": " + response.statusCode() + " "
                            + new String(in.readAllBytes(), StandardCharsets.UTF_8));
                }
                long total = response.headers().firstValueAsLong("Content-Length").orElse(-1);
                ByteArrayOutputStream out = new ByteArrayOutputStream(total > 0 ? (int) total : 4096);
                byte[] buffer = new byte[16384];
                for (int n; (n = in.read(buffer)) > 0; ) {
                    out.write(buffer, 0, n);
                    progress.update(out.size(), total);
                }
                if (total >= 0 && out.size() != total) {
                    throw new IOException("get " + path + ": " + out.size() + " of " + total + " bytes");
                }
                return out.toByteArray();
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            throw new IOException("get " + path + ": interrupted");
        } catch (java.net.ConnectException | java.net.http.HttpConnectTimeoutException e) {
            throw new IOException("cannot reach " + base + " (" + e.getMessage() + ") - on the robot's Wi-Fi?");
        } catch (IOException e) {
            throw e.getMessage() != null && e.getMessage().startsWith("get ") ? e : new IOException("get " + path + ": " + e);
        }
    }

    @Override
    public void put(String path, byte[] data, Progress progress) throws IOException {
        send(HttpRequest.newBuilder(uri("/api/file", path)).header("Content-Type", "application/octet-stream")
                .PUT(HttpRequest.BodyPublishers.ofByteArray(data)), "put " + path, transferTime(data.length));
        progress.update(data.length, data.length);
    }

    @Override
    public void remove(String path) throws IOException {
        send(HttpRequest.newBuilder(uri("/api/file", path)).DELETE(), "rm " + path);
    }

    @Override
    public void mkdir(String path) throws IOException {
        send(HttpRequest.newBuilder(uri("/api/mkdir", path)).POST(HttpRequest.BodyPublishers.noBody()), "mkdir " + path);
    }

    @Override
    public JSONArray blackboxList() throws IOException {
        byte[] body = send(HttpRequest.newBuilder(URI.create(base + "/api/blackbox")), "/api/blackbox");
        return JSONArray.parse(new String(body, StandardCharsets.UTF_8));
    }
}
