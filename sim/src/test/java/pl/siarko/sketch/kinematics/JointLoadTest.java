package pl.siarko.sketch.kinematics;

import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.RobotGeometry;
import org.junit.jupiter.api.Test;
import pl.siarko.robot.gait.GaitPlanner;

import static org.junit.jupiter.api.Assertions.*;

class JointLoadTest {

    static final float WEIGHT = RobotGeometry.MASS_KG * JointLoad.GRAVITY;

    /** Joint angles of the planner standing still at this height */
    static float[] standing(float height) {
        GaitPlanner planner = new GaitPlanner();
        planner.reset(height);
        float[] joints = new float[RobotGeometry.LEG_COUNT * 3];
        JointAngles a = new JointAngles();
        for (int i = 0; i < RobotGeometry.LEG_COUNT; i++) {
            float[] f = planner.getFootInLegFrame(i);
            assertTrue(LegKinematics.DEFAULT.inverse(f[0], f[1], f[2], a));
            joints[i * 3] = a.coxa;
            joints[i * 3 + 1] = a.femur;
            joints[i * 3 + 2] = a.tibia;
        }
        return joints;
    }

    /** Sum of the forces = the weight, no foot pulls, the moments about the centre of mass balance */
    static void assertBalanced(JointLoad load, float[] joints, float roll, float pitch) {
        float sum = 0, mu = 0, mv = 0;
        float cr = (float) Math.cos(roll), sr = (float) Math.sin(roll), cp = (float) Math.cos(pitch), sp = (float) Math.sin(pitch);
        float[] p = new float[3];
        JointAngles a = new JointAngles();
        for (int i = 0; i < RobotGeometry.LEG_COUNT; i++) {
            float f = load.getForce(i);
            assertTrue(f >= 0, "foot " + i + " pulls: " + f);
            a.set(joints[i * 3], joints[i * 3 + 1], joints[i * 3 + 2]);
            LegKinematics.DEFAULT.forward(a, p);
            Frames.legToBody(RobotGeometry.LEGS[i], p[0], p[1], p[2], p);
            Frames.bodyToLevel(cr, sr, cp, sp, p[0], p[1], p[2], p);
            sum += f;
            mu += f * p[0];
            mv += f * p[1];
        }
        assertEquals(WEIGHT, sum, WEIGHT * 1e-3f);
        assertEquals(0, mu / WEIGHT, 0.05f, "moment about y, mm");
        assertEquals(0, mv / WEIGHT, 0.05f, "moment about x, mm");
    }

    @Test
    void lyingOnTheFloorLoadsNothing() {
        JointLoad load = JointLoad.robot();
        load.compute(standing(50), 0, RobotGeometry.BODY_REST_HEIGHT, 0, 0);
        for (int k = 0; k < 18; k++) {
            assertEquals(0, load.getTorque(k / 3, k % 3));
        }
    }

    @Test
    void sixFeetShareTheWeightSymmetrically() {
        JointLoad load = JointLoad.robot();
        float[] joints = standing(50);
        load.compute(joints, 0, 50, 0, 0);
        assertBalanced(load, joints, 0, 0);
        // left / right mirror images: the same forces and torque magnitudes
        for (int i = 0; i < 3; i++) {
            assertEquals(load.getForce(i), load.getForce(5 - i), 1e-3f);
            assertEquals(Math.abs(load.getTorque(i, 1)), Math.abs(load.getTorque(5 - i, 1)), 1e-4f);
        }
        // level, a vertical force: femur torque = force x horizontal distance from the femur axis to the foot
        float[] f = new float[3];
        JointAngles a = new JointAngles().set(joints[1 * 3], joints[1 * 3 + 1], joints[1 * 3 + 2]);
        LegKinematics.DEFAULT.forward(a, f);
        float reach = (float) Math.hypot(f[0], f[1]);
        assertEquals(load.getForce(1) * (reach - RobotGeometry.COXA_LENGTH) / 1000, Math.abs(load.getTorque(1, 1)), 1e-4f);
        assertEquals(0, load.getTorque(1, 0), 1e-6f, "a vertical force does not turn the coxa");
    }

    @Test
    void swingingFeetCarryNothing() {
        JointLoad load = JointLoad.robot();
        float[] joints = standing(50);
        int tripod = 0b010101;
        load.compute(joints, tripod, 50, 0, 0);
        assertBalanced(load, joints, 0, 0);
        for (int i = 0; i < 6; i++) {
            if ((tripod & (1 << i)) != 0) {
                assertEquals(0, load.getForce(i));
                assertEquals(0, load.getTorque(i, 1));
            } else {
                assertTrue(load.getForce(i) > 0);
            }
        }
    }

    @Test
    void tiltedTheForcesStillBalance() {
        JointLoad load = JointLoad.robot();
        GaitPlanner planner = new GaitPlanner();
        planner.reset(70);
        planner.setBodyTilt((float) Math.toRadians(12), (float) Math.toRadians(-8));
        for (int k = 0; k < 200; k++) {
            planner.tick(0.02f, 0, 0, 0, 0);
        }
        float roll = planner.getPose().roll, pitch = planner.getPose().pitch;
        assertTrue(roll > 0.15f && pitch < -0.1f, "tilted: " + roll + " " + pitch);
        float[] joints = new float[18];
        JointAngles a = new JointAngles();
        for (int i = 0; i < 6; i++) {
            float[] f = planner.getFootInLegFrame(i);
            assertTrue(LegKinematics.DEFAULT.inverse(f[0], f[1], f[2], a));
            joints[i * 3] = a.coxa;
            joints[i * 3 + 1] = a.femur;
            joints[i * 3 + 2] = a.tibia;
        }
        load.compute(joints, 0, planner.getPose().z, roll, pitch);
        for (int i = 0; i < 6; i++) {
            assertTrue(load.getForce(i) > 0, "every foot on the floor carries");
        }
        assertBalanced(load, joints, roll, pitch);
        assertNotEquals(0, load.getTorque(0, 0), "tilted, the force is not along the coxa axis");
    }

    @Test
    void aFootThatWouldPullIsDropped() {
        // two front feet and one rear: the centre of mass behind the middle - the distribution would pull
        // on some foot; none may
        JointLoad load = JointLoad.robot();
        float[] joints = standing(50);
        int air = 0b011110;     // only legs 0 (left front) and 5 (right front) down - the CoM is behind them
        load.compute(joints, air, 50, 0, 0);
        for (int i = 0; i < 6; i++) {
            assertTrue(load.getForce(i) >= 0);
        }
    }

    @Test
    void feetInTheAirInManualModeCarryNothing() {
        JointLoad load = JointLoad.robot();
        float[] joints = standing(50);
        joints[1 * 3 + 1] -= 0.4f;   // leg 1 lifted (femur up) - no phases in manual mode
        load.compute(joints, 0, 50, 0, 0);
        assertEquals(0, load.getForce(1));
        assertBalanced(load, joints, 0, 0);
    }

    /** The table in docs: femur / tibia load standing on a tripod, % of the stall torque */
    @Test
    void printsTheTripodTable() {
        JointLoad load = JointLoad.robot();
        for (float height : new float[]{30, 50, 80, 120}) {
            float[] joints = standing(height);
            load.compute(joints, 0b010101, height, 0, 0);
            float femur = 0, tibia = 0;
            for (int i = 0; i < 6; i++) {
                femur = Math.max(femur, load.getShare(i, 1));
                tibia = Math.max(tibia, load.getShare(i, 2));
            }
            load.compute(joints, 0, height, 0, 0);
            float femur6 = 0, tibia6 = 0;
            for (int i = 0; i < 6; i++) {
                femur6 = Math.max(femur6, load.getShare(i, 1));
                tibia6 = Math.max(tibia6, load.getShare(i, 2));
            }
            System.out.printf("height %3.0f: tripod femur %3.0f %% tibia %3.0f %%, six feet femur %3.0f %% tibia %3.0f %%%n",
                    height, femur * 100, tibia * 100, femur6 * 100, tibia6 * 100);
        }
    }
}
