package pl.siarko.robot.gait;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.RobotGeometry;

import static org.junit.jupiter.api.Assertions.*;

class GaitPlannerTest {

    private static final float HEIGHT = 50;
    private static final float DT = 0.02f;

    private GaitPlanner planner;

    @BeforeEach
    void setUp() {
        planner = new GaitPlanner();
        planner.reset(HEIGHT);
    }

    private void assertAllFeetReachable() {
        JointAngles angles = new JointAngles();
        for (int i = 0; i < planner.getLegCount(); i++) {
            float[] f = planner.getFootInLegFrame(i);
            assertTrue(LegKinematics.DEFAULT.isReachable(RobotGeometry.LEGS[i], f[0], f[1], f[2], angles),
                    "leg " + i + " unreachable at " + f[0] + "," + f[1] + "," + f[2]);
        }
    }

    private float[][] copyFeetWorld() {
        float[][] copy = new float[planner.getLegCount()][];
        for (int i = 0; i < copy.length; i++) {
            copy[i] = planner.getFootWorld(i).clone();
        }
        return copy;
    }

    @Test
    void resetStandsOnTheFloorWithAllFeetReachable() {
        for (int i = 0; i < planner.getLegCount(); i++) {
            assertEquals(0, planner.getFootWorld(i)[2], 1e-3f, "foot " + i + " not on the floor");
            assertEquals(-HEIGHT, planner.getFootInLegFrame(i)[2], 1e-3f);
        }
        assertAllFeetReachable();
    }

    @Test
    void noCommandKeepsPose() {
        planner.tick(DT, 0, 0, 0);
        assertEquals(0, planner.getPose().x);
        assertEquals(0, planner.getPose().y);
        assertEquals(1, planner.getSpeedScale());
    }

    @Test
    void smallMoveFollowsCommandExactly() {
        planner.tick(0.1f, 20, -10, 0);
        assertEquals(2, planner.getPose().x, 1e-4f);
        assertEquals(-1, planner.getPose().y, 1e-4f);
        assertEquals(1, planner.getSpeedScale());
    }

    @Test
    void feetStayFixedOnTheGroundWhileBodyMoves() {
        float[][] before = copyFeetWorld();
        for (int t = 0; t < 20; t++) {
            planner.tick(DT, 15, 5, 0.1f);
        }
        assertNotEquals(0, planner.getPose().x);
        for (int i = 0; i < before.length; i++) {
            assertArrayEquals(before[i], planner.getFootWorld(i), "foot " + i + " moved");
        }
    }

    @Test
    void stanceFeetMoveOppositeToBodyInLegFrame() {
        float before = planner.getFootInLegFrame(4)[0];
        // Leg 4 sits on +X and its frame is not rotated: body moving +X brings the foot closer
        planner.tick(0.1f, 20, 0, 0);
        assertEquals(before - 2, planner.getFootInLegFrame(4)[0], 1e-3f);
    }

    @Test
    void bodyStopsAtRangeOfMotionInsteadOfBreakingIt() {
        for (int t = 0; t < 1000; t++) {
            planner.tick(DT, 40, 0, 0);
            assertAllFeetReachable();
        }
        assertEquals(0, planner.getSpeedScale(), 0.01f);
        float x = planner.getPose().x;
        assertTrue(x > 5 && x < RobotGeometry.MAX_LEG_LENGTH, "body travelled " + x + " mm");
        // and it can still go back
        planner.tick(DT, -40, 0, 0);
        assertEquals(1, planner.getSpeedScale());
    }

    @Test
    void rotationIsLimitedTheSameWay() {
        for (int t = 0; t < 1000; t++) {
            planner.tick(DT, 0, 0, 0.5f);
            assertAllFeetReachable();
        }
        assertEquals(0, planner.getSpeedScale(), 0.01f);
        assertTrue(planner.getPose().yaw > 0.05f);
    }
}
