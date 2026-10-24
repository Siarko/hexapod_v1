package pl.siarko.robot;

/**
 * Estimated positions of position servos (hobby servos: no feedback) following their commands - where the
 * joints really are while the planner already commands the next angles. Per joint:
 * <ul>
 *     <li><b>latency</b>: a command takes effect this long after it was given (the PCA9685 PWM frame,
 *     20 ms at 50 Hz, + the servo's own reaction);</li>
 *     <li><b>proportional drive</b>: the servo wants to turn at (error / fullSpeedError) x maxSpeed, at most
 *     maxSpeed - full speed far from the target, slowing down smoothly near it, like the servo's
 *     own controller;</li>
 *     <li><b>acceleration</b>: the speed changes by at most maxAcceleration - the motor and gearbox inertia.</li>
 * </ul>
 * Not the servo's PID, only a curve that reaches the same speeds. The defaults: Power HD 1810MG at 6 V without
 * load; acceleration, full speed error and latency are guesses to be calibrated against the robot (video).
 * Units: radians, seconds. Allocation free; integrates in steps of at most 1 ms.
 */
public final class ServoModel {

    /** Power HD 1810MG at 6 V without load: 60 deg in 0.13 s, rad/s */
    public static final float DATASHEET_SPEED = (float) Math.toRadians(60 / 0.13);
    /** Longest integration step, s */
    private static final float MAX_STEP = 0.001f;
    /** Commands waiting for the latency - 16 x 20 ms covers 0.3 s */
    private static final int QUEUE_SIZE = 16;
    /** The longest latency the queue holds with a command every 20 ms (a longer one applied commands early), s */
    public static final float MAX_LATENCY = (QUEUE_SIZE - 1) * 0.02f;

    private float maxSpeed = DATASHEET_SPEED;
    private float maxAcceleration = (float) Math.toRadians(20000);
    private float fullSpeedError = (float) Math.toRadians(8);
    private float latency = 0.015f;

    private final int count;
    private final float[] position;
    private final float[] velocity;
    /** The command in effect now (latency passed) */
    private final float[] target;
    private final float[][] queue;
    private final float[] queueTime;
    private int queueHead, queueSize;
    private float time;

    public ServoModel(int count) {
        this.count = count;
        position = new float[count];
        velocity = new float[count];
        target = new float[count];
        queue = new float[QUEUE_SIZE][count];
        queueTime = new float[QUEUE_SIZE];
    }

    /** All servos at rest at these angles, nothing pending */
    public void reset(float[] angles) {
        for (int j = 0; j < count; j++) {
            position[j] = angles[j];
            target[j] = angles[j];
            velocity[j] = 0;
        }
        queueHead = 0;
        queueSize = 0;
        time = 0;
    }

    /** New command now - takes effect after the latency */
    public void command(float[] angles) {
        if (queueSize == QUEUE_SIZE) {
            applyOldest(); // more pending than the queue holds: the oldest takes effect early
        }
        int slot = (queueHead + queueSize) % QUEUE_SIZE;
        System.arraycopy(angles, 0, queue[slot], 0, count);
        queueTime[slot] = time;
        queueSize++;
    }

    /** Advance by dt seconds */
    public void update(float dt) {
        while (dt > 0) {
            float h = Math.min(dt, MAX_STEP);
            dt -= h;
            time += h;
            while (queueSize > 0 && queueTime[queueHead] + latency <= time) {
                applyOldest();
            }
            float speedChange = maxAcceleration * h;
            for (int j = 0; j < count; j++) {
                float wanted = (target[j] - position[j]) / fullSpeedError * maxSpeed;
                wanted = Math.max(-maxSpeed, Math.min(maxSpeed, wanted));
                velocity[j] += Math.max(-speedChange, Math.min(speedChange, wanted - velocity[j]));
                position[j] += velocity[j] * h;
            }
        }
    }

    private void applyOldest() {
        System.arraycopy(queue[queueHead], 0, target, 0, count);
        queueHead = (queueHead + 1) % QUEUE_SIZE;
        queueSize--;
    }

    public int getCount() {
        return count;
    }

    public float getPosition(int joint) {
        return position[joint];
    }

    public float getVelocity(int joint) {
        return velocity[joint];
    }

    /** The command the servo follows now (the newest one older than the latency) */
    public float getTarget(int joint) {
        return target[joint];
    }

    public float getMaxSpeed() {
        return maxSpeed;
    }

    /** @param maxSpeed rad/s */
    public ServoModel setMaxSpeed(float maxSpeed) {
        this.maxSpeed = maxSpeed;
        return this;
    }

    public float getMaxAcceleration() {
        return maxAcceleration;
    }

    /** @param maxAcceleration rad/s^2 */
    public ServoModel setMaxAcceleration(float maxAcceleration) {
        this.maxAcceleration = maxAcceleration;
        return this;
    }

    public float getFullSpeedError() {
        return fullSpeedError;
    }

    /** @param fullSpeedError the error (rad) from which the servo turns at full speed */
    public ServoModel setFullSpeedError(float fullSpeedError) {
        this.fullSpeedError = fullSpeedError;
        return this;
    }

    public float getLatency() {
        return latency;
    }

    /** @param latency s, 0..MAX_LATENCY */
    public ServoModel setLatency(float latency) {
        if (!(latency >= 0 && latency <= MAX_LATENCY)) {
            throw new IllegalArgumentException("servo latency " + latency + " s outside 0.." + MAX_LATENCY);
        }
        this.latency = latency;
        return this;
    }
}
