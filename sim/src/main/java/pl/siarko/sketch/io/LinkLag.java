package pl.siarko.sketch.io;

/**
 * How late the robot's telemetry arrives, compared with the best seen: arrival time - robot time, minus the least of
 * that since the start. The clocks' offset cancels out; what remains is the queueing on the way (cleanup B25: the
 * robot's send queue once kept the simulator seconds behind). The two clocks drift a few ms per hour at most.
 */
public final class LinkLag {

    private long best = Long.MAX_VALUE;
    private long lastRobotMs = Long.MIN_VALUE;
    private long lag = 0;

    /** The newest sample of a telemetry message: when it arrived (local ms) and its robot millis */
    public synchronized void onSample(long arrivalMs, long robotMs) {
        if (robotMs < lastRobotMs) {
            reset();   // the robot restarted
        }
        lastRobotMs = robotMs;
        long offset = arrivalMs - robotMs;
        best = Math.min(best, offset);
        lag = offset - best;
    }

    public synchronized void reset() {
        best = Long.MAX_VALUE;
        lastRobotMs = Long.MIN_VALUE;
        lag = 0;
    }

    /** ms the last telemetry came later than the best seen; 0 before any */
    public synchronized long getLagMs() {
        return lag;
    }
}
