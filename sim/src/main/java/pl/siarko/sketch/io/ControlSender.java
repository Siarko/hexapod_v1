package pl.siarko.sketch.io;

import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/**
 * RobotLink's controller part: every CONTROL_PERIOD_MS while controlling - the sticks and buttons (controlUpdate,
 * walk mode, only while the robot accepts them) or the manual angles (manualPose, manual mode, only once taken over
 * from the robot). The timer thread starts with the first control (watching never starts it) and stops with close().
 */
final class ControlSender {

    /** controlUpdate period, ms (the web app's) */
    static final long CONTROL_PERIOD_MS = 50;

    private final RobotLink link;
    private final ConnectionManager connection;
    /** What is sent (sticks, buttons) - under its own lock: the sketch writes, the timer reads */
    private final RobotProtocol.ControlUpdate command = new RobotProtocol.ControlUpdate();
    private final float[] manualJoints = new float[RobotProtocol.SAMPLE_JOINT_COUNT];
    private ScheduledExecutorService timer;

    ControlSender(RobotLink link, ConnectionManager connection) {
        this.link = link;
        this.connection = connection;
    }

    /** From now on (idempotent) */
    synchronized void start() {
        if (timer != null) {
            return;
        }
        timer = Executors.newSingleThreadScheduledExecutor(runnable -> {
            Thread thread = new Thread(runnable, "robot-control");
            thread.setDaemon(true);
            return thread;
        });
        timer.scheduleAtFixedRate(this::send, CONTROL_PERIOD_MS, CONTROL_PERIOD_MS, TimeUnit.MILLISECONDS);
    }

    synchronized void close() {
        if (timer != null) {
            timer.shutdownNow();
            timer = null;
        }
    }

    /** Changes what is sent, under the lock */
    void update(java.util.function.Consumer<RobotProtocol.ControlUpdate> change) {
        synchronized (command) {
            change.accept(command);
        }
    }

    /** A value of what is sent, under the lock */
    <T> T read(java.util.function.Function<RobotProtocol.ControlUpdate, T> getter) {
        synchronized (command) {
            return getter.apply(command);
        }
    }

    void setManualPose(float[] joints) {
        synchronized (manualJoints) {
            System.arraycopy(joints, 0, manualJoints, 0, manualJoints.length);
        }
    }

    void copyManualPose(float[] out) {
        synchronized (manualJoints) {
            System.arraycopy(manualJoints, 0, out, 0, manualJoints.length);
        }
    }

    private void send() {
        try {
            if (!link.isControlling() || !link.isConnected() || !link.isStateFresh()) {
                return;
            }
            if (link.isManual()) {
                if (link.isManualReady() && link.isRobotHolding()) {
                    String text;
                    synchronized (manualJoints) {
                        text = RobotProtocol.manualPose(manualJoints);
                    }
                    connection.sendText(text);
                }
                return;
            }
            // nothing while the robot can't take it - no stale stand up / lie down when it gets there
            if (!link.accepts()) {
                return;
            }
            String text;
            synchronized (command) {
                text = RobotProtocol.controlUpdate(command, System.currentTimeMillis());
            }
            connection.sendText(text);
        } catch (RuntimeException e) {
            // the timer thread must survive a failed send
            System.err.println("controlUpdate not sent: " + e);
        }
    }
}
