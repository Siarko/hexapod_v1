package pl.siarko.cli.memtest;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.URI;
import java.net.http.HttpClient;
import java.net.http.WebSocket;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletionStage;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * What the phone's browser does with the robot's web app, from the PC's Wi-Fi: the page (index.html, then its scripts
 * and style each on a connection of its own, in parallel like a browser), the WebSocket (robotState in, controlUpdate
 * out every 50 ms like the app), a refresh = everything dropped at once. HTTP over raw sockets: the connection count
 * and the abrupt closes are the test's, not a client library's.
 */
final class PhoneClient implements AutoCloseable {
    private static final int TIMEOUT_MS = 10_000;
    private static final Pattern ASSET = Pattern.compile("(?:src|href)=\"([^\":]+\\.(?:js|css|png|ico|svg))\"");

    private final String host;
    private final Scenario.Context context;
    private final List<Socket> open = new CopyOnWriteArrayList<>();
    private final ExecutorService pool = Executors.newCachedThreadPool(r -> {
        Thread t = new Thread(r, "phone");
        t.setDaemon(true);
        return t;
    });
    private WebSocket ws;
    /** Bumped by drop(): errors of what was dropped on purpose are not failures */
    private final AtomicInteger generation = new AtomicInteger();
    private final AtomicInteger states = new AtomicInteger();
    private volatile int token = -1;
    private volatile String mode = "";

    PhoneClient(String host, Scenario.Context context) {
        this.host = host;
        this.context = context;
    }

    // --- HTTP ---

    /** One GET: @return the body, null = failed (reported to the scenario) */
    byte[] get(String path) {
        return request("GET", path, null, Integer.MAX_VALUE);
    }

    /** A GET read slowly: bytesPerSecond at most (the robot's send buffers held meanwhile) */
    byte[] getSlowly(String path, int bytesPerSecond) {
        return request("GET", path, null, bytesPerSecond);
    }

    byte[] put(String path, byte[] body) {
        return request("PUT", path, body, Integer.MAX_VALUE);
    }

    byte[] post(String path) {
        return request("POST", path, new byte[0], Integer.MAX_VALUE);
    }

    byte[] delete(String path) {
        return request("DELETE", path, null, Integer.MAX_VALUE);
    }

    private byte[] request(String method, String path, byte[] body, int bytesPerSecond) {
        int gen = generation.get();
        try (Socket s = new Socket()) {
            open.add(s);
            s.connect(new InetSocketAddress(host, 80), TIMEOUT_MS);
            s.setSoTimeout(TIMEOUT_MS);
            OutputStream out = s.getOutputStream();
            String head = method + " " + path + " HTTP/1.1\r\nHost: " + host + "\r\nConnection: close\r\n"
                    + (body != null ? "Content-Length: " + body.length + "\r\nContent-Type: application/octet-stream\r\n" : "")
                    + "\r\n";
            out.write(head.getBytes(StandardCharsets.US_ASCII));
            if (body != null) {
                out.write(body);
            }
            out.flush();
            byte[] response = readAll(s.getInputStream(), bytesPerSecond);
            return body(method + " " + path, response);
        } catch (IOException e) {
            if (gen == generation.get()) {
                context.fail(method + " " + path + ": " + e.getMessage());
            }
            return null;
        } finally {
            open.removeIf(Socket::isClosed);
        }
    }

    /**
     * The response: until its Content-Length is in (the robot's server doesn't always close after Connection: close),
     * else until the robot closes
     */
    private static byte[] readAll(InputStream in, int bytesPerSecond) throws IOException {
        ByteArrayOutputStream b = new ByteArrayOutputStream();
        byte[] buf = new byte[bytesPerSecond == Integer.MAX_VALUE ? 4096 : Math.max(64, bytesPerSecond / 10)];
        int n;
        long expected = -1;
        while ((n = in.read(buf)) > 0) {
            b.write(buf, 0, n);
            if (expected < 0) {
                expected = expectedLength(b.toByteArray());
            }
            if (expected >= 0 && b.size() >= expected) {
                break;
            }
            if (bytesPerSecond != Integer.MAX_VALUE) {
                Board.sleep(100);
            }
        }
        return b.toByteArray();
    }

    /** Headers + body once the headers are in and say Content-Length; -1 = not known (yet) */
    private static long expectedLength(byte[] soFar) {
        String text = new String(soFar, 0, Math.min(soFar.length, 2048), StandardCharsets.ISO_8859_1);
        int end = text.indexOf("\r\n\r\n");
        if (end < 0) {
            return -1;
        }
        Matcher m = Pattern.compile("(?i)content-length:\\s*(\\d+)").matcher(text.substring(0, end));
        return m.find() ? end + 4 + Long.parseLong(m.group(1)) : -1;
    }

    /** The status checked (200), the body's length against Content-Length */
    private byte[] body(String what, byte[] response) {
        String text = new String(response, 0, Math.min(response.length, 1024), StandardCharsets.ISO_8859_1);
        int end = text.indexOf("\r\n\r\n");
        if (end < 0 || !text.startsWith("HTTP/1.")) {
            context.fail(what + ": no HTTP answer (" + response.length + " bytes)");
            return null;
        }
        String status = text.substring(9, Math.min(12, text.length()));
        if (!status.equals("200")) {
            context.fail(what + ": HTTP " + status);
            return null;
        }
        byte[] payload = java.util.Arrays.copyOfRange(response, end + 4, response.length);
        Matcher m = Pattern.compile("(?i)content-length:\\s*(\\d+)").matcher(text.substring(0, end));
        if (m.find() && Integer.parseInt(m.group(1)) != payload.length) {
            context.fail(what + ": " + payload.length + " of " + m.group(1) + " bytes");
            return null;
        }
        return payload;
    }

    /** The page as a browser loads it: index.html, then its assets in parallel. @return false: something failed */
    boolean loadPage() {
        byte[] index = get("/");
        if (index == null) {
            return false;
        }
        List<String> assets = assets(new String(index, StandardCharsets.UTF_8));
        List<Future<byte[]>> got = new ArrayList<>();
        for (String a : assets) {
            got.add(pool.submit(() -> get("/" + a)));
        }
        boolean ok = true;
        for (Future<byte[]> f : got) {
            try {
                ok &= f.get(2L * TIMEOUT_MS, TimeUnit.MILLISECONDS) != null;
            } catch (Exception e) {
                ok = false;
            }
        }
        return ok;
    }

    /** The page's own files (scripts, styles, images) as index.html names them */
    static List<String> assets(String html) {
        List<String> out = new ArrayList<>();
        Matcher m = ASSET.matcher(html);
        while (m.find()) {
            String a = m.group(1);
            out.add(a.startsWith("/") ? a.substring(1) : a);
        }
        return out;
    }

    // --- the WebSocket ---

    boolean openWebSocket() {
        try {
            states.set(0);
            ws = HttpClient.newHttpClient().newWebSocketBuilder().connectTimeout(java.time.Duration.ofMillis(TIMEOUT_MS))
                    .buildAsync(URI.create("ws://" + host + "/ws"), new Listener(generation.get()))
                    .get(TIMEOUT_MS, TimeUnit.MILLISECONDS);
            return true;
        } catch (Exception e) {
            context.fail("WebSocket: " + e.getMessage());
            return false;
        }
    }

    /** The last send: the next one waits for it (java.net.http refuses a send while one is pending) */
    private java.util.concurrent.CompletableFuture<WebSocket> sending = null;

    synchronized void send(String json) {
        WebSocket w = ws;
        if (w == null || w.isOutputClosed()) {
            return;
        }
        int gen = generation.get();
        java.util.concurrent.CompletableFuture<WebSocket> previous =
                sending == null ? java.util.concurrent.CompletableFuture.completedFuture(w) : sending;
        sending = previous.handle((x, e) -> w).thenCompose(x -> x.sendText(json, true)).exceptionally(e -> {
            if (gen == generation.get()) {
                context.fail("WebSocket send: " + e.getMessage());
            }
            return w;
        });
    }

    /** robotState messages since the WebSocket opened */
    int states() {
        return states.get();
    }

    /** The control token as tokenInfo said (1 = ours) */
    int token() {
        return token;
    }

    String mode() {
        return mode;
    }

    private final class Listener implements WebSocket.Listener {
        private final StringBuilder text = new StringBuilder();
        private final int gen;

        Listener(int gen) {
            this.gen = gen;
        }

        @Override
        public CompletionStage<?> onText(WebSocket w, CharSequence data, boolean last) {
            text.append(data);
            if (last) {
                String m = text.toString();
                text.setLength(0);
                if (m.contains("\"type\":\"robotState\"")) {
                    states.incrementAndGet();
                    Matcher mm = Pattern.compile("\"mode\":\"(\\w+)\"").matcher(m);
                    if (mm.find()) {
                        mode = mm.group(1);
                    }
                } else if (m.contains("\"type\":\"tokenInfo\"")) {
                    token = m.contains("\"token\":1") ? 1 : 0;
                }
            }
            w.request(1);
            return null;
        }

        @Override
        public CompletionStage<?> onClose(WebSocket w, int code, String reason) {
            if (gen == generation.get()) {
                context.fail("the robot closed the WebSocket (" + code + " " + reason + ")");
            }
            return null;
        }

        @Override
        public void onError(WebSocket w, Throwable error) {
            if (gen == generation.get()) {
                context.fail("WebSocket error: " + error.getMessage());
            }
        }
    }

    /** Everything dropped at once (a refresh, the phone leaving): sockets reset, the WebSocket aborted */
    synchronized void drop() {
        generation.incrementAndGet();
        sending = null;
        if (ws != null) {
            ws.abort();
            ws = null;
        }
        for (Socket s : open) {
            try {
                s.setSoLinger(true, 0);
                s.close();
            } catch (IOException ignored) {
            }
        }
        open.clear();
    }

    @Override
    public void close() {
        drop();
        pool.shutdownNow();
    }
}
