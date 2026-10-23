package pl.siarko.cli;

import pl.siarko.sketch.Config;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.IConnection;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.io.serial.Serial;
import pl.siarko.sketch.io.ws.Websocket;
import processing.data.JSONObject;

import java.net.URISyntaxException;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.function.Consumer;
import java.util.function.Predicate;

/**
 * One connection to the robot for the CLI, through the simulator's own connection code: `ConnectionManager` with the
 * serial port (`Serial`, found by its CP2102) or the WebSocket (`Websocket`), and a `RobotLink` that keeps the robot's
 * state and the control token. Unlike the simulator's GUI it does not ask for the telemetry (a file transfer over the
 * serial port shares it). Every message and every other line the robot sends is also queued for the command waiting
 * for its answer.
 */
public class RobotSession implements AutoCloseable {

    /** How long a connection may take to come up, ms */
    private static final long CONNECT_TIMEOUT_MS = 5000;

    private final ConnectionManager connection = new ConnectionManager();
    private final RobotLink robot = new RobotLink(connection);
    private final boolean overWifi;
    private final String host;
    private final String connectionId;

    /** What arrived: JSON messages (JSONObject) and the robot's FILE: lines (String) */
    private final LinkedBlockingQueue<Object> received = new LinkedBlockingQueue<>();
    private volatile Object connectState = null;
    private volatile String error = null;
    /** The robot's log lines go here (the default: dropped - commands print only their answer) */
    private volatile Consumer<String> log = line -> { };
    private volatile String onExit = null;
    private boolean exitHookAdded = false;

    /** @param host the robot over Wi-Fi (its WebSocket), null = the serial port */
    public RobotSession(String host) {
        this.overWifi = host != null;
        this.host = host;
        Serial serial = new Serial();
        serial.setJsonDataPrefix(Config.JSON_DATA_PREFIX);
        serial.setLogHandler(line -> { });   // every line also comes as a MESSAGE event: sorted out there
        connection.addConnectionMethod(Serial.CONNECTION_ID, serial);
        connection.addConnectionMethod(Websocket.CONNECTION_ID, new Websocket());
        connectionId = overWifi ? Websocket.CONNECTION_ID : Serial.CONNECTION_ID;
        wire();
    }

    /** Over a connection of its own (the tests' fake robot): lines as MESSAGE events, messages as MESSAGE_JSON */
    public RobotSession(IConnection link) {
        this.overWifi = false;
        this.host = null;
        connection.addConnectionMethod("link", link);
        connectionId = "link";
        wire();
    }

    private void wire() {
        connection.setConnectHandler((type, data) -> connectState = Boolean.TRUE);
        connection.setDisconnectHandler((type, data) -> connectState = Boolean.FALSE);
        connection.setErrorHandler((type, data) -> error = String.valueOf(data));
        connection.setJsonMessageHandler((json, port) -> {
            // queued first: whatever RobotLink makes of it, the command waiting for it gets it
            received.add(json);
            try {
                robot.handle(json);
            } catch (RuntimeException e) {
                System.err.println("RobotLink: " + e);
            }
        });
        // every line / text frame: the serial port's FILE: transfers and its log (WebSocket frames are messages)
        connection.setMessageHandler((type, data) -> {
            String line = String.valueOf(data);
            if (line.startsWith("FILE:")) {
                received.add(line);
            } else if (!overWifi && !line.startsWith(Config.JSON_DATA_PREFIX)) {
                log.accept(line);
            }
        });
    }

    public boolean isOverWifi() {
        return overWifi;
    }

    public String getHost() {
        return host;
    }

    public RobotLink robot() {
        return robot;
    }

    /** Connect and wait for the first robotState. @throws CliException (exit 2) if the robot is not there */
    public void open() throws CliException {
        ConnectionManager.ConnectionConfig config = connection.createConfig();
        try {
            if (overWifi) {
                config.setTarget("ws://" + host + "/ws");
            }
        } catch (URISyntaxException e) {
            throw new CliException(2, "bad host: " + e.getMessage());
        }
        connection.connect(connectionId, config);
        long end = System.currentTimeMillis() + CONNECT_TIMEOUT_MS;
        while (connectState == null && error == null && System.currentTimeMillis() < end) {
            sleep(20);
        }
        if (connectState != Boolean.TRUE) {
            String why = error != null ? error : "no answer";
            throw new CliException(2, (overWifi ? "cannot connect to ws://" + host + "/ws" : "no serial link")
                    + " (" + why + ")" + (overWifi ? " - on the robot's Wi-Fi?" : " - USB cable? the simulator holding the port?"));
        }
        // over Wi-Fi the simulator's priority (serial > simulator > other remotes); over serial it starts the
        // robot's messages (robotState) - the first message the robot gets from this port
        send("{\"type\":\"hello\",\"data\":{\"client\":\"simulator\"}}");
        if (awaitMessage(m -> m.getString("type", "").equals("robotState"), 3000) == null) {
            throw new CliException(2, "connected, but no robotState from the robot in 3 s");
        }
    }

    public void send(String json) {
        connection.sendText(json);
    }

    /**
     * A message sent if the JVM exits before clearOnExit (Ctrl+C during a transfer: fileCancel - the robot would keep
     * streaming the file). The hook is added on first use.
     */
    public void sendOnExit(String json) {
        if (!exitHookAdded) {
            exitHookAdded = true;
            Runtime.getRuntime().addShutdownHook(new Thread(() -> {
                String message = onExit;
                if (message != null && isConnected()) {
                    send(message);
                }
            }, "robot-on-exit"));
        }
        onExit = json;
    }

    public void clearOnExit() {
        onExit = null;
    }

    /** The robot's log lines (not messages) from now on to handler */
    public void onLog(Consumer<String> handler) {
        this.log = handler;
    }

    /** The next JSON message that matches, null after timeoutMs (the others are dropped) */
    public JSONObject awaitMessage(Predicate<JSONObject> matches, long timeoutMs) {
        Object found = await(o -> o instanceof JSONObject json && matches.test(json), timeoutMs);
        return (JSONObject) found;
    }

    /** The next message or line (JSONObject / String), null after timeoutMs */
    public Object next(long timeoutMs) {
        try {
            return received.poll(Math.max(0, timeoutMs), TimeUnit.MILLISECONDS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return null;
        }
    }

    /** The next received item that matches, null after timeoutMs (the others are dropped) */
    public Object await(Predicate<Object> matches, long timeoutMs) {
        long end = System.currentTimeMillis() + timeoutMs;
        while (true) {
            Object o = next(end - System.currentTimeMillis());
            if (o == null || matches.test(o)) {
                return o;
            }
        }
    }

    /** Forget what arrived so far (before a request whose answer is awaited) */
    public void clearReceived() {
        received.clear();
    }

    public boolean isConnected() {
        return connection.isConnected();
    }

    @Override
    public void close() {
        connection.close();
        robot.close();
    }

    static void sleep(long ms) {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
