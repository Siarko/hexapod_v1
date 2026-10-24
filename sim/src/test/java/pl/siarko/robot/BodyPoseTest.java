package pl.siarko.robot;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

class BodyPoseTest {

    @Test
    void interpolatesEveryComponent() {
        BodyPose from = new BodyPose().set(0, 10, 50, 0.1f, 0, -0.2f);
        BodyPose to = new BodyPose().set(20, 30, 60, 0.3f, 0.4f, 0.2f);
        BodyPose half = new BodyPose().interpolate(from, to, 0.5f);
        assertEquals(10, half.x, 1e-5f);
        assertEquals(20, half.y, 1e-5f);
        assertEquals(55, half.z, 1e-5f);
        assertEquals(0.2f, half.yaw, 1e-6f);
        assertEquals(0.2f, half.roll, 1e-6f);
        assertEquals(0, half.pitch, 1e-6f);
        assertEquals(to.x, new BodyPose().interpolate(from, to, 1).x);
        assertEquals(from.y, new BodyPose().interpolate(from, to, 0).y);
    }

    @Test
    void theYawGoesTheShorterWayRound() {
        float pi = (float) Math.PI;
        BodyPose from = new BodyPose().set(0, 0, 0, pi - 0.1f);
        BodyPose to = new BodyPose().set(0, 0, 0, -pi + 0.1f);
        assertEquals(pi, new BodyPose().interpolate(from, to, 0.5f).yaw, 1e-5f);
    }
}
