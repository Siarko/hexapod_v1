package pl.siarko.robot;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class ServoModelTest {

    private static final float DEG = (float) (Math.PI / 180);

    private final ServoModel servo = new ServoModel(1);
    private final float[] angle = new float[1];

    private void command(float degrees) {
        angle[0] = degrees * DEG;
        servo.command(angle);
    }

    @Test
    void nothingMovesBeforeTheLatency() {
        servo.reset(new float[]{0});
        command(30);
        servo.update(servo.getLatency() - 0.002f);
        assertEquals(0, servo.getPosition(0));
        servo.update(0.004f);
        assertTrue(servo.getVelocity(0) > 0);
    }

    @Test
    void bigStepAtTheDatasheetSpeedWithoutOvershoot() {
        servo.reset(new float[]{0});
        command(60);
        float t = 0, top = 0, highest = 0;
        while (Math.abs(servo.getPosition(0) - 60 * DEG) > 0.5f * DEG && t < 1) {
            servo.update(0.001f);
            t += 0.001f;
            top = Math.max(top, servo.getVelocity(0));
            highest = Math.max(highest, servo.getPosition(0));
        }
        assertEquals(ServoModel.DATASHEET_SPEED, top, 1e-3f);
        float datasheet = 60 * DEG / ServoModel.DATASHEET_SPEED; // 0.13 s
        assertTrue(t > datasheet + servo.getLatency(), "t " + t);
        assertTrue(t < datasheet + servo.getLatency() + 0.06f, "t " + t);
        for (int i = 0; i < 500; i++) {
            servo.update(0.001f);
            highest = Math.max(highest, servo.getPosition(0));
        }
        assertTrue(highest < 60.1f * DEG, "overshoot " + (highest / DEG - 60));
        assertEquals(60, servo.getPosition(0) / DEG, 0.05f);
    }

    @Test
    void followsAMovingCommandWithAConstantLag() {
        // 200 deg/s in 50 Hz steps, like the planner; lag ~ speed x (latency + fullSpeedError / maxSpeed)
        servo.reset(new float[]{0});
        float speed = 200, commanded = 0;
        for (int tick = 0; tick < 25; tick++) {
            commanded += speed * 0.02f;
            command(commanded);
            servo.update(0.02f);
        }
        float lag = commanded - servo.getPosition(0) / DEG;
        float expected = speed * (servo.getLatency() + servo.getFullSpeedError() / servo.getMaxSpeed());
        assertEquals(expected, lag, 3, "lag " + lag);
    }

    @Test
    void commandsTakeEffectInOrder() {
        servo.reset(new float[]{0});
        command(10);
        servo.update(0.005f);
        command(-10);
        servo.update(servo.getLatency() - 0.002f);
        assertEquals(10 * DEG, servo.getTarget(0), 1e-6f);
        servo.update(0.005f);
        assertEquals(-10 * DEG, servo.getTarget(0), 1e-6f);
    }
}
