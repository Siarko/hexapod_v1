package pl.siarko.sketch.io;

import pl.siarko.cli.files.RobotChannel;

/**
 * The simulator's connection as a request / answer channel for a file transfer (SerialFiles): the robot's messages and
 * FILE: lines are queued only while a transfer has it open - nothing piles up the rest of the time.
 */
public class ConnectionChannel extends RobotChannel {

    private final ConnectionManager connection;
    private volatile boolean open = false;

    public ConnectionChannel(ConnectionManager connection) {
        this.connection = connection;
    }

    /** A transfer starts: what the robot sends from now on is queued */
    public void open() {
        clearReceived();
        open = true;
    }

    public void close() {
        open = false;
        clearReceived();
    }

    /** From the connection's thread: a JSON message (JSONObject) or a line (String) */
    public void offer(Object messageOrLine) {
        if (open) {
            receive(messageOrLine);
        }
    }

    @Override
    public void send(String json) {
        connection.sendText(json);
    }

    @Override
    public boolean isConnected() {
        return connection.isConnected();
    }
}
