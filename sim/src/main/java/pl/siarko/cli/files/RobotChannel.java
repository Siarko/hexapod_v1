package pl.siarko.cli.files;

import processing.data.JSONObject;

import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.function.Predicate;

/**
 * A link to the robot as a request / answer channel: what the robot sends (JSON messages as JSONObject, its FILE:
 * lines as String) is queued for the one waiting for its answer. The CLI's RobotSession and the simulator GUI's
 * connection (ConnectionChannel) alike - SerialFiles runs over either.
 */
public abstract class RobotChannel {

    private final LinkedBlockingQueue<Object> received = new LinkedBlockingQueue<>();
    private volatile String onExit = null;
    private boolean exitHookAdded = false;

    public abstract void send(String json);

    public abstract boolean isConnected();

    /** Something the robot sent (a JSONObject message or a FILE: line) - for the waiting request */
    protected void receive(Object messageOrLine) {
        received.add(messageOrLine);
    }

    /**
     * A message sent if the JVM exits before clearOnExit (Ctrl+C during a transfer: fileCancel - the robot would keep
     * streaming the file). The hook is added on first use.
     */
    public synchronized void sendOnExit(String json) {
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
}
