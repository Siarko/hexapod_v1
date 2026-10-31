package pl.siarko.cli;

import pl.siarko.cli.files.RobotChannel;
import pl.siarko.sketch.Config;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.IConnection;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.io.serial.Serial;
import pl.siarko.sketch.io.ws.Websocket;

import java.net.URISyntaxException;
import java.util.function.Consumer;

/**
 * One connection to the robot for the CLI, through the simulator's own connection code: `ConnectionManager` with the
 * serial port (`Serial`, found by its CP2102) or the WebSocket (`Websocket`), and a `RobotLink` that keeps the robot's
 * state and the control token. Unlike the simulator's GUI it does not ask for the telemetry (a file transfer over the
 * serial port shares it). Every message and every other line the robot sends is also queued for the command waiting
 * for its answer.
 */
public class RobotSession extends RobotChannel implements AutoCloseable {

    /** How long a connection may take to come up, ms */
    private static final long CONNECT_TIMEOUT_MS = 5000;

    private final ConnectionManager connection = new ConnectionManager();
    private final RobotLink robot = new RobotLink(connection);
    private final boolean overWifi;
    private final String host;
    private final String connectionId;

    private volatile Object connectState = null;
    private volatile String error = null;
    /** The robot's log lines go here (the default: dropped - commands print only their answer) */
    private volatile Consumer<String> log = line -> { };
    /** Every message also goes to these (the memory tests' heap monitor), whoever awaits answers */
    private final java.util.List<Consumer<processing.data.JSONObject>> listeners = new java.util.concurrent.CopyOnWriteArrayList<>();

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
            receive(json);
            for (Consumer<processing.data.JSONObject> l : listeners) {
                l.accept(json);
            }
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
                receive(line);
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

    /**
     * Connect again after the link dropped (the USB hub re-enumerates the board's CP2102 now and then at a board restart -
     * the port comes back as a new device within ~1 s): the same as open(), retried for timeoutMs
     */
    public void reopen(long timeoutMs) throws CliException {
        long end = System.currentTimeMillis() + timeoutMs;
        CliException last = null;
        while (System.currentTimeMillis() < end) {
            connection.close();
            connectState = null;
            error = null;
            try {
                open();
                return;
            } catch (CliException e) {
                last = e;
                sleep(1000);
            }
        }
        throw last != null ? last : new CliException(2, "no link");
    }

    @Override
    public void send(String json) {
        connection.sendText(json);
    }

    /** Every message from now on also to listener (it runs on the connection's thread: keep it short) */
    public void addListener(Consumer<processing.data.JSONObject> listener) {
        listeners.add(listener);
    }

    public void removeListener(Consumer<processing.data.JSONObject> listener) {
        listeners.remove(listener);
    }

    /** The robot's log lines (not messages) from now on to handler */
    public void onLog(Consumer<String> handler) {
        this.log = handler;
    }

    @Override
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
