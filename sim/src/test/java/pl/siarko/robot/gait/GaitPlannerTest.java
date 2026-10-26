package pl.siarko.robot.gait;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.JointLimits;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.RobotGeometry;

import static org.junit.jupiter.api.Assertions.*;

class GaitPlannerTest {

    private static final float HEIGHT = 50;
    private static final float DT = 0.02f;
    private static final float SPEED = 40;
    /** GaitPlanner.minFootRadius */
    private static final float MIN_FOOT_RADIUS = RobotGeometry.COXA_LENGTH + 20;
    private static final float LEG_WIDTH = 20;

    private GaitPlanner planner;
    /** Stance foot positions seen in the previous tick - feet must not slide */
    private float[][] lastStanceFoot;
    private float minMargin;
    private int lifts;
    private int[] legLifts;
    private int movingTicks;
    private int blockedTicks;

    @BeforeEach
    void setUp() {
        planner = new GaitPlanner();
        planner.reset(HEIGHT);
        lastStanceFoot = new float[planner.getLegCount()][];
        minMargin = Float.POSITIVE_INFINITY;
        lifts = 0;
        legLifts = new int[planner.getLegCount()];
        movingTicks = 0;
        blockedTicks = 0;
    }

    /** One tick plus all invariants that must hold at any time */
    private void step(float vx, float vy, float vz, float yawRate) {
        GaitPlanner.Phase[] before = new GaitPlanner.Phase[planner.getLegCount()];
        for (int i = 0; i < before.length; i++) {
            before[i] = planner.getPhase(i);
        }
        planner.tick(DT, vx, vy, vz, yawRate);

        JointAngles angles = new JointAngles();
        int stance = 0;
        for (int i = 0; i < planner.getLegCount(); i++) {
            float[] f = planner.getFootInLegFrame(i);
            assertTrue(LegKinematics.DEFAULT.isReachable(JointLimits.simulator(RobotGeometry.LEGS[i]), f[0], f[1], f[2], angles, 0),
                    "leg " + i + " (" + planner.getPhase(i) + ") unreachable at " + f[0] + "," + f[1] + "," + f[2]);
            // never under the coxa (high up the servos would allow it)
            assertTrue(Math.hypot(f[0], f[1]) >= MIN_FOOT_RADIUS - 1e-3f,
                    "leg " + i + " foot " + Math.hypot(f[0], f[1]) + " mm from the coxa axis");
            if (planner.getPhase(i) == GaitPlanner.Phase.STANCE) {
                stance++;
                float[] w = planner.getFootWorld(i);
                assertEquals(0, w[2], 1e-3f, "stance foot " + i + " above the floor");
                // what the servos get puts the foot there, the body tilted or not
                float[] fromLeg = new float[3];
                Frames.legToWorld(planner.getPose(), RobotGeometry.LEGS[i], f[0], f[1], f[2], fromLeg);
                assertArrayEquals(w, fromLeg, 1e-2f, "stance foot " + i + " from the leg frame");
                if (before[i] == GaitPlanner.Phase.STANCE && lastStanceFoot[i] != null) {
                    assertArrayEquals(lastStanceFoot[i], w, 1e-3f, "stance foot " + i + " slid");
                }
                lastStanceFoot[i] = w.clone();
            } else {
                if (before[i] == GaitPlanner.Phase.STANCE) {
                    lifts++;
                    legLifts[i]++;
                }
                lastStanceFoot[i] = null;
            }
        }
        assertTrue(stance >= 3, "only " + stance + " feet on the ground");
        for (int i = 0; i < planner.getLegCount(); i++) {
            // legs are ~20 mm wide: closer than that means they collide
            assertTrue(planner.getNeighbourDistance(i) >= LEG_WIDTH,
                    "legs " + i + " and " + (i + 1) % planner.getLegCount() + " collide: " + planner.getNeighbourDistance(i) + " mm");
        }
        assertTrue(planner.getStabilityMargin() > 0, "centre of mass outside support polygon: " + planner.getStabilityMargin());
        minMargin = Math.min(minMargin, planner.getStabilityMargin());
        if (vx != 0 || vy != 0 || yawRate != 0) {
            movingTicks++;
            if (planner.getSpeedScale() < 0.05f) {
                blockedTicks++;
            }
        }
    }

    private void run(float seconds, float vx, float vy, float vz, float yawRate) {
        for (int t = 0; t < Math.round(seconds / DT); t++) {
            step(vx, vy, vz, yawRate);
        }
    }

    @Test
    void resetStandsOnTheFloorWithAllFeetReachable() {
        step(0, 0, 0, 0);
        for (int i = 0; i < planner.getLegCount(); i++) {
            assertEquals(GaitPlanner.Phase.STANCE, planner.getPhase(i));
            assertEquals(-HEIGHT, planner.getFootInLegFrame(i)[2], 1e-3f);
        }
        assertTrue(planner.getStabilityMargin() > 20);
    }

    @Test
    void standingStillNeverLiftsALeg() {
        run(3, 0, 0, 0, 0);
        assertEquals(0, lifts);
        assertEquals(0, planner.getPose().x);
    }

    @Test
    void smallMoveFollowsCommandExactly() {
        planner.getConfig().maxAcceleration = Float.POSITIVE_INFINITY;
        planner.tick(0.1f, 20, -10, 0);
        assertEquals(2, planner.getPose().x, 1e-4f);
        assertEquals(-1, planner.getPose().y, 1e-4f);
        assertEquals(1, planner.getSpeedScale());
    }

    @Test
    void walksStraightForward() {
        run(10, SPEED, 0, 0, 0);
        float x = planner.getPose().x;
        // at least 75% of the commanded speed on average
        assertTrue(x > 0.75f * SPEED * 10, "walked only " + x + " mm in 10 s");
        assertEquals(0, planner.getPose().y, 1);
        assertTrue(lifts >= 12, "only " + lifts + " steps");
    }

    @Test
    void walksSideways() {
        run(10, 0, SPEED, 0, 0);
        assertTrue(planner.getPose().y > 0.75f * SPEED * 10, "walked only " + planner.getPose().y + " mm");
    }

    @Test
    void walksDiagonallyBackwards() {
        run(10, -SPEED * 0.7f, -SPEED * 0.7f, 0, 0);
        float distance = (float) Math.hypot(planner.getPose().x, planner.getPose().y);
        assertTrue(distance > 0.75f * SPEED * 10, "walked only " + distance + " mm");
    }

    @Test
    void turnsInPlace() {
        run(15, 0, 0, 0, 0.6f);
        assertTrue(planner.getPose().yaw > 2 * Math.PI, "turned only " + Math.toDegrees(planner.getPose().yaw) + " deg");
        assertEquals(0, Math.hypot(planner.getPose().x, planner.getPose().y), 1);
    }

    @Test
    void walksInACircle() {
        run(15, SPEED, 0, 0, 0.3f);
        assertTrue(planner.getPose().yaw > Math.PI, "turned only " + Math.toDegrees(planner.getPose().yaw) + " deg");
    }

    @Test
    void changesDirectionMidWalk() {
        run(3, SPEED, 0, 0, 0);
        run(3, 0, -SPEED, 0, 0);
        run(3, -SPEED, SPEED, 0, 0.4f);
        run(3, SPEED, 0, 0, -0.6f);
        assertTrue(minMargin >= planner.getMinStabilityMargin() * 0.5f, "stability margin dropped to " + minMargin);
    }

    @Test
    void stopsCleanlyWhenCommandReleased() {
        run(2, SPEED, 0, 0, 0);
        int liftsBefore = lifts;
        run(0.8f, 0, 0, 0, 0);
        float x = planner.getPose().x;
        // legs in the air land, nothing new is lifted before the settle delay, body does not drift
        for (int i = 0; i < planner.getLegCount(); i++) {
            assertEquals(GaitPlanner.Phase.STANCE, planner.getPhase(i));
        }
        assertEquals(liftsBefore, lifts);
        run(3, 0, 0, 0, 0);
        assertEquals(x, planner.getPose().x);
    }

    /** Every foot on the ground within tolerance of where reset() put it relative to the body */
    private void assertSettled(float tolerance) {
        GaitPlanner fresh = new GaitPlanner();
        fresh.reset(planner.getPose().z);
        for (int i = 0; i < planner.getLegCount(); i++) {
            assertEquals(GaitPlanner.Phase.STANCE, planner.getPhase(i), "leg " + i + " still in the air");
            float[] foot = planner.getFootInBodyFrame(i);
            float[] neutral = fresh.getFootInBodyFrame(i);
            float offset = (float) Math.hypot(foot[0] - neutral[0], foot[1] - neutral[1]);
            assertTrue(offset <= tolerance, "leg " + i + " is " + offset + " mm from its neutral point");
        }
    }

    @Test
    void feetReturnToTheNeutralPointsWhenIdle() {
        run(3, SPEED, SPEED * 0.5f, 0, 0);
        run(4, 0, 0, 0, 0);
        assertSettled(6.5f);
        // and stay there
        int settledLifts = lifts;
        run(2, 0, 0, 0, 0);
        assertEquals(settledLifts, lifts);

        run(3, 0, 0, 0, 0.6f);
        run(4, 0, 0, 0, 0);
        assertSettled(6.5f);

        run(2, -SPEED, 0, 0, 0);
        run(2, 0, 0, 15, 0);   // height change while idle - neutral points move with it
        run(4, 0, 0, 0, 0);
        assertSettled(6.5f);
    }

    /** Ticks with no motion command until the posture is reached (or the time is up), s */
    private float runUntil(GaitPlanner.Posture posture, float maxSeconds) {
        float t = 0;
        while (planner.getPosture() != posture && t < maxSeconds) {
            step(0, 0, 0, 0);
            t += DT;
        }
        assertEquals(posture, planner.getPosture(), "not " + posture + " after " + maxSeconds + " s");
        return t;
    }

    /** Lying on the floor: feet straight out sideways (parallel), just above the floor */
    private void assertResting() {
        float lift = planner.getConfig().restHeight - planner.getPose().z;
        assertEquals(2, lift, 0.1f, "feet lifted by " + lift + " mm");
        for (int i = 0; i < planner.getLegCount(); i++) {
            float[] foot = planner.getFootInLegFrame(i);
            assertEquals(GaitPlanner.Phase.STANCE, planner.getPhase(i));
            // leg frame X points straight out sideways
            assertTrue(Math.abs(foot[1]) < 3.5f, "leg " + i + " not straight out: y " + foot[1]);
        }
    }

    @Test
    void restsAndStandsUpSmoothly() {
        planner.resetResting();
        step(0, 0, 0, 0);
        assertResting();
        // motion commands are ignored while resting
        run(1, SPEED, 0, 10, 0.5f);
        assertEquals(0, planner.getPose().x);
        assertResting();

        planner.standUp(HEIGHT);
        float up = runUntil(GaitPlanner.Posture.STANDING, 20);
        assertEquals(HEIGHT, planner.getPose().z, 0.1f);
        assertSettled(6.5f);
        System.out.println("stand up: " + up + " s, " + lifts + " steps");
        // in stages: every foot steps 2-4 times, never one big height change on splayed legs
        assertTrue(lifts >= 2 * planner.getLegCount() && lifts <= 4 * planner.getLegCount(), lifts + " steps");

        run(3, SPEED, -SPEED * 0.5f, 0, 0.3f);
        int liftsBefore = lifts;
        int[] legLiftsBefore = legLifts.clone();
        planner.lieDown();
        float down = runUntil(GaitPlanner.Posture.RESTING, 20);
        assertResting();
        System.out.println("lie down from walking: " + down + " s, " + (lifts - liftsBefore) + " steps");
        // a foot already at a stage's foothold need not step, but every foot steps out to the rest point
        for (int i = 0; i < planner.getLegCount(); i++) {
            assertTrue(legLifts[i] > legLiftsBefore[i], "leg " + i + " never stepped");
        }
    }

    @Test
    void standsUpToAnyHeight() {
        for (float height = 30; height <= 80; height += 10) {
            setUp();
            planner.resetResting();
            planner.standUp(height);
            float t = runUntil(GaitPlanner.Posture.STANDING, 30);
            assertEquals(height, planner.getPose().z, 0.1f);
            assertSettled(6.5f);
            System.out.println("stand up to " + height + " mm: " + t + " s");
        }
    }

    @Test
    void standUpOutsideTheRangeStillEnds() {
        // review 2026-10-24 (B18): standUp(0) never left STANDING_UP, NaN neither
        setUp();
        planner.resetResting();
        planner.standUp(Float.NaN);
        run(1, 0, 0, 0, 0);
        assertEquals(GaitPlanner.Posture.RESTING, planner.getPosture());
        planner.standUp(0);
        runUntil(GaitPlanner.Posture.STANDING, 20);
        assertEquals(planner.getConfig().restHeight, planner.getPose().z, 0.1f);
        setUp();
        planner.resetResting();
        planner.standUp(500);
        runUntil(GaitPlanner.Posture.STANDING, 40);
        assertEquals(planner.getConfig().maxBodyHeight, planner.getPose().z, 0.1f);
    }

    @Test
    void liesDownFromAnyHeight() {
        // bug 2026-10-18: after raising the body with the stick, lying down got stuck at ~65 mm
        for (float extra = 0; extra <= 60; extra += 5) {
            setUp();
            planner.resetResting();
            planner.standUp(HEIGHT);
            runUntil(GaitPlanner.Posture.STANDING, 20);
            run(extra / 20 + 0.5f, 0, 0, 20, 0);
            run(1, 0, 0, 0, 0);
            float from = planner.getPose().z;
            planner.lieDown();
            float t = runUntil(GaitPlanner.Posture.RESTING, 30);
            assertResting();
            System.out.println("lie down from " + from + " mm: " + t + " s");
        }
    }

    @Test
    void changingTheMindHalfWay() {
        planner.resetResting();
        planner.standUp(HEIGHT);
        run(2, 0, 0, 0, 0);
        planner.lieDown();
        runUntil(GaitPlanner.Posture.RESTING, 20);
        assertResting();
        planner.standUp(HEIGHT + 10);
        run(3, 0, 0, 0, 0);
        planner.lieDown();
        run(1, 0, 0, 0, 0);
        planner.standUp(HEIGHT);
        runUntil(GaitPlanner.Posture.STANDING, 20);
        assertEquals(HEIGHT, planner.getPose().z, 0.1f);
        run(3, 0, SPEED, 0, 0);
        assertTrue(planner.getPose().y > SPEED, "walks after standing up: " + planner.getPose().y);
    }

    @Test
    void randomPostureChangesWhileDriving() {
        for (long seed = 1; seed <= 10; seed++) {
            setUp();
            planner.resetResting();
            java.util.Random random = new java.util.Random(seed);
            float time = 0;
            while (time < 60) {
                if (random.nextFloat() < 0.3f) {
                    if (random.nextBoolean()) {
                        planner.standUp(30 + random.nextFloat() * 30);
                    } else {
                        planner.lieDown();
                    }
                }
                float hold = 0.3f + random.nextFloat() * 2;
                run(hold, (random.nextFloat() * 2 - 1) * SPEED, (random.nextFloat() * 2 - 1) * SPEED,
                        random.nextFloat() < 0.2f ? (random.nextFloat() * 2 - 1) * 20 : 0,
                        random.nextFloat() < 0.5f ? (random.nextFloat() * 2 - 1) * 0.6f : 0);
                time += hold;
            }
            // whatever happened, both transitions still complete
            planner.lieDown();
            runUntil(GaitPlanner.Posture.RESTING, 30);
            assertResting();
            planner.standUp(HEIGHT);
            runUntil(GaitPlanner.Posture.STANDING, 30);
            assertSettled(6.5f);
        }
    }

    @Test
    void randomDrivingKeepsAllInvariants() {
        // Joystick-like input: random commands held for 0.5-2 s, including height changes
        int moving = 0, blocked = 0;
        for (long seed = 1; seed <= 10; seed++) {
            setUp();
            java.util.Random random = new java.util.Random(seed);
            float time = 0;
            while (time < 60) {
                float hold = 0.5f + random.nextFloat() * 1.5f;
                float vx = (random.nextFloat() * 2 - 1) * SPEED;
                float vy = (random.nextFloat() * 2 - 1) * SPEED;
                float vz = random.nextFloat() < 0.2f ? (random.nextFloat() * 2 - 1) * 20 : 0;
                float yaw = random.nextFloat() < 0.5f ? (random.nextFloat() * 2 - 1) * 0.6f : 0;
                if (random.nextFloat() < 0.1f) {
                    vx = vy = yaw = 0;
                }
                run(hold, vx, vy, vz, yaw);
                time += hold;
            }
            moving += movingTicks;
            blocked += blockedTicks;
        }
        // Safety is checked every tick above; this checks the robot does not get stuck too often
        assertTrue(blocked < moving * 0.05f, "blocked " + (100f * blocked / moving) + "% of the time");
    }

    @Test
    void bodyHeightChangesWithinReach() {
        run(1, 0, 0, 20, 0);
        // 0.5 s to speed up to 20 mm/s at 40 mm/s^2 (5 mm), then 0.5 s at full speed (10 mm)
        assertEquals(HEIGHT + 15, planner.getPose().z, 0.5f);
        // far beyond what the legs can do - stops at the limit instead of breaking it
        run(20, 0, 0, 20, 0);
        float top = planner.getPose().z;
        assertTrue(top > HEIGHT + 20 && top <= planner.getConfig().maxBodyHeight, "height " + top);
        run(20, 0, 0, -20, 0);
        assertTrue(planner.getPose().z < HEIGHT, "height " + planner.getPose().z);
    }

    /** Highest foot above the floor over `seconds` of walking forward, mm */
    private float highestFoot(float seconds) {
        float highest = 0;
        for (int k = 0; k < Math.round(seconds / DT); k++) {
            step(SPEED, SPEED, 0, 0);
            for (int i = 0; i < planner.getLegCount(); i++) {
                highest = Math.max(highest, planner.getFootInBodyFrame(i)[2] + planner.getPose().z);
            }
        }
        return highest;
    }

    @Test
    void stepHeightCanBeSet() {
        float normal = highestFoot(4);
        setUp();
        planner.getConfig().stepHeight = 30;
        float high = highestFoot(4);
        System.out.println("highest foot: " + normal + " mm with 15 mm steps, " + high + " mm with 30 (max here "
                + planner.maxStepHeight() + ")");
        assertEquals(15, normal, 1.5f);
        assertTrue(high > normal + 5, high + " mm");
        assertTrue(high <= 30 + 0.01f, high + " mm");
    }

    @Test
    void fastStrokesAreCentredOnTheNeutralPoints() {
        // 160 mm/s drags the feet ~50 mm behind their neutral points - they land about as far ahead
        // (until 2026-10-19 at most 35 mm: the rear legs ended their strokes straight)
        planner.getConfig().stepHeight = 40;
        float[][] neutral = new float[planner.getLegCount()][];
        for (int i = 0; i < planner.getLegCount(); i++) {
            neutral[i] = planner.getFootInBodyFrame(i).clone();
        }
        float ahead = 0;
        int landings = 0;
        for (int k = 0; k < 600; k++) {
            GaitPlanner.Phase[] before = new GaitPlanner.Phase[planner.getLegCount()];
            for (int i = 0; i < planner.getLegCount(); i++) {
                before[i] = planner.getPhase(i);
            }
            step(0, 160, 0, 0);
            for (int i = 0; i < planner.getLegCount(); i++) {
                if (k > 150 && before[i] == GaitPlanner.Phase.STANCE && planner.getPhase(i) == GaitPlanner.Phase.SWING) {
                    float offset = planner.getSwingTarget(i)[1] - neutral[i][1];
                    assertTrue(offset <= 55 + 0.01f, "leg " + i + " lands " + offset + " mm ahead");
                    ahead += offset;
                    landings++;
                }
            }
        }
        System.out.println("160 mm/s: feet land " + ahead / landings + " mm ahead of their neutral points on average");
        assertTrue(landings > 50);
        assertTrue(ahead / landings > 42, ahead / landings + " mm");
    }

    @Test
    void fastWalkingNeverStraightensAStanceKnee() {
        // at 160 mm/s the rear legs, last in line to step, were dragged to the edge of reach (knee 1 deg)
        planner.getConfig().stepHeight = 40;
        JointAngles angles = new JointAngles();
        float straightest = Float.MAX_VALUE;
        for (int k = 0; k < 600; k++) {
            step(0, 160, 0, 0);
            for (int i = 0; i < planner.getLegCount(); i++) {
                if (planner.getPhase(i) == GaitPlanner.Phase.STANCE) {
                    float[] f = planner.getFootInLegFrame(i);
                    assertTrue(LegKinematics.DEFAULT.inverse(f[0], f[1], f[2], angles));
                    straightest = Math.min(straightest, angles.tibia);
                }
            }
        }
        assertTrue(straightest >= Math.toRadians(8) - 1e-4, Math.toDegrees(straightest) + " deg");
    }

    @Test
    void theBodyTiltsWithTheFeetStayingPut() {
        for (int k = 0; k < 100; k++) {
            step(0, 0, 0, 0);   // feet settled
        }
        float[][] feet = new float[planner.getLegCount()][];
        for (int i = 0; i < planner.getLegCount(); i++) {
            feet[i] = planner.getFootWorld(i).clone();
        }
        float roll = (float) Math.toRadians(10), pitch = (float) Math.toRadians(-6);
        planner.setBodyTilt(roll, pitch);
        for (int k = 0; k < 50; k++) {
            step(0, 0, 0, 0);
        }
        assertEquals(roll, planner.getPose().roll, 1e-5);
        assertEquals(pitch, planner.getPose().pitch, 1e-5);
        assertEquals(HEIGHT, planner.getPose().z, 1e-4);
        for (int i = 0; i < planner.getLegCount(); i++) {
            assertEquals(GaitPlanner.Phase.STANCE, planner.getPhase(i));
            assertArrayEquals(feet[i], planner.getFootWorld(i), 1e-3f, "leg " + i);
        }
    }

    @Test
    void walksTilted() {
        // stage 2 (user 2026-10-20): walking with the body tilted, the tilt has priority
        planner.reset(80);   // where the robot stands up to: 20 deg possible standing (at 50 mm ~13)
        float roll = (float) Math.toRadians(15);
        planner.setBodyTilt(roll, 0);
        run(1, 0, 0, 0, 0);
        assertEquals(roll, planner.getPose().roll, 1e-5);
        float y = planner.getPose().y;
        float highest = 0;
        float[] world = new float[3];
        for (int k = 0; k < 250; k++) {
            step(0, SPEED, 0, k > 125 ? 0.3f : 0);
            assertEquals(roll, planner.getPose().roll, 1e-5, "the tilt stays");
            for (int i = 0; i < planner.getLegCount(); i++) {
                if (planner.getPhase(i) == GaitPlanner.Phase.SWING) {
                    float[] f = planner.getFootInLegFrame(i);
                    Frames.legToWorld(planner.getPose(), RobotGeometry.LEGS[i], f[0], f[1], f[2], world);
                    highest = Math.max(highest, world[2]);
                }
            }
        }
        assertTrue(planner.getPose().y > y + 80, "walked " + (planner.getPose().y - y) + " mm");
        assertTrue(highest > planner.getConfig().stepHeight * 0.8f, "feet lifted above the floor: " + highest + " mm");
        assertTrue(blockedTicks < movingTicks * 0.05f, "blocked " + blockedTicks + " of " + movingTicks + " ticks");
    }

    @Test
    void levelsAfterWalkingTilted() {
        // the feet stepped while the body was tilted: levelling is checked like any other move
        planner.reset(80);
        planner.setBodyTilt((float) Math.toRadians(14), (float) Math.toRadians(-14));
        run(4, SPEED, SPEED / 2, 0, 0.4f);
        planner.setBodyTilt(0, 0);
        int ticks = 0;
        while (!planner.getPose().isLevel()) {
            step(0, 0, 0, 0);
            assertTrue(++ticks < 150, "level within 3 s");
        }
        run(1, 0, SPEED, 0, 0);
    }

    @Test
    void lyingDownLevelsTheBodyFirst() {
        planner.reset(80);
        planner.setBodyTilt((float) Math.toRadians(10), (float) Math.toRadians(10));
        run(1, SPEED, 0, 0, 0);
        planner.lieDown();
        runUntil(GaitPlanner.Posture.RESTING, 30);
        assertTrue(planner.getPose().isLevel());
        assertResting();
    }

    @Test
    void randomDrivingTiltedKeepsAllInvariants() {
        // as randomDrivingKeepsAllInvariants, with the stick tilting the body now and then, and posture changes
        for (long seed = 1; seed <= 10; seed++) {
            setUp();
            planner.reset(50 + seed * 5);
            java.util.Random random = new java.util.Random(seed);
            float time = 0;
            while (time < 60) {
                if (random.nextFloat() < 0.05f) {
                    if (random.nextBoolean()) {
                        planner.standUp(50 + random.nextFloat() * 50);
                    } else {
                        planner.lieDown();
                    }
                }
                float max = (float) Math.toRadians(20);
                if (random.nextFloat() < 0.5f) {
                    planner.setBodyTilt((random.nextFloat() * 2 - 1) * max, (random.nextFloat() * 2 - 1) * max);
                } else {
                    planner.setBodyTilt(0, 0);
                }
                float hold = 0.5f + random.nextFloat() * 1.5f;
                run(hold, (random.nextFloat() * 2 - 1) * SPEED, (random.nextFloat() * 2 - 1) * SPEED,
                        random.nextFloat() < 0.2f ? (random.nextFloat() * 2 - 1) * 20 : 0,
                        random.nextFloat() < 0.5f ? (random.nextFloat() * 2 - 1) * 0.6f : 0);
                time += hold;
            }
            planner.setBodyTilt(0, 0);
            planner.lieDown();
            runUntil(GaitPlanner.Posture.RESTING, 30);
            assertResting();
        }
    }

    @Test
    void tiltFollowsTheStickAlongTheEdgeOfReach() {
        // user 2026-10-19: circling the stick, the body stuck tilted one way until the stick moved elsewhere -
        // a target beyond the reach left no feasible step towards it
        planner.reset(110);   // ~9 deg possible
        float full = (float) Math.toRadians(20);
        planner.setBodyTilt(full, 0);
        for (int k = 0; k < 50; k++) {
            step(0, 0, 0, 0);
        }
        assertTrue(planner.getPose().roll > Math.toRadians(7), "rolled to the edge: " + Math.toDegrees(planner.getPose().roll));
        planner.setBodyTilt(0, full);   // the stick swung a quarter turn, still beyond the reach
        for (int k = 0; k < 50; k++) {
            step(0, 0, 0, 0);
        }
        assertTrue(planner.getPose().pitch > Math.toRadians(6), "pitched: " + Math.toDegrees(planner.getPose().pitch));
        assertTrue(Math.abs(planner.getPose().roll) < Math.toRadians(1), "roll gone: " + Math.toDegrees(planner.getPose().roll));
    }

    @Test
    void tiltStaysWithinReachHighUp() {
        planner.reset(110);
        planner.setBodyTilt((float) Math.toRadians(20), (float) Math.toRadians(20));
        for (int k = 0; k < 100; k++) {
            step(0, 0, 0, 0);   // every foot stays reachable (step checks it)
        }
        float angle = (float) Math.hypot(planner.getPose().roll, planner.getPose().pitch);
        assertTrue(angle <= Math.toRadians(20) + 1e-5, "at most 20 deg: " + Math.toDegrees(angle));
        assertTrue(angle > Math.toRadians(3), "some tilt is possible even at 110 mm: " + Math.toDegrees(angle));
        System.out.printf("tilt at 110 mm: roll %.1f, pitch %.1f deg%n", Math.toDegrees(planner.getPose().roll),
                Math.toDegrees(planner.getPose().pitch));
    }

    @Test
    void footIsHighestBeforeTheMiddleOfTheSwing() {
        // the lift goes up faster than it comes down: a soft floor catches less right after lift-off
        int leg = -1;
        float liftedAt = 0, highest = 0, highestAt = 0, landedAt = 0;
        for (int k = 0; k < 200 && landedAt == 0; k++) {
            step(SPEED, 0, 0, 0);
            float time = k * DT;
            if (leg < 0) {
                for (int i = 0; i < planner.getLegCount(); i++) {
                    if (planner.getPhase(i) == GaitPlanner.Phase.SWING) {
                        leg = i;
                        liftedAt = time - DT;
                    }
                }
            } else if (planner.getPhase(leg) == GaitPlanner.Phase.SWING) {
                float z = planner.getFootInBodyFrame(leg)[2] + planner.getPose().z;
                if (z > highest) {
                    highest = z;
                    highestAt = time;
                }
            } else {
                landedAt = time;
            }
        }
        assertTrue(landedAt > 0, "no complete swing");
        float peak = (highestAt - liftedAt) / (landedAt - liftedAt);
        assertTrue(peak > 0.3f && peak < 0.5f, "highest at " + peak + " of the swing");
    }

    @Test
    void walksAtTheMaximumHeight() {
        run(30, 0, 0, 20, 0);
        assertEquals(planner.getConfig().maxBodyHeight, planner.getPose().z, 1e-3f);
        run(5, SPEED, 0, 0, 0);
        assertTrue(planner.getPose().x > 0.6f * SPEED * 5, "walked only " + planner.getPose().x + " mm");
        run(5, 0, SPEED, 0, 0.3f);
        assertTrue(blockedTicks < 25, "blocked for " + blockedTicks + " ticks");
    }

    @Test
    void walksAfterChangingHeight() {
        run(1, 0, 0, -15, 0);
        run(5, SPEED, 0, 0, 0);
        assertTrue(planner.getPose().x > 0.6f * SPEED * 5, "walked only " + planner.getPose().x + " mm");
    }

    // ---------------------------------------------------------------- quadruped mode

    /** Planner legs left front and right front */
    private static final int FRONT = 0b100001;

    /** Ticks with no motion command until the quadruped mode is reached / left, s */
    private float runUntilQuadruped(boolean on, float maxSeconds) {
        float t = 0;
        while ((planner.isQuadruped() != on || planner.getPosture() != GaitPlanner.Posture.STANDING) && t < maxSeconds) {
            step(0, 0, 0, 0);
            t += DT;
        }
        assertEquals(on, planner.isQuadruped(), "quadruped " + on + " not reached in " + maxSeconds + " s");
        assertEquals(GaitPlanner.Posture.STANDING, planner.getPosture());
        return t;
    }

    /** The front legs held up well above the floor, the other four on the ground or stepping */
    private void assertOnFour() {
        for (int i = 0; i < planner.getLegCount(); i++) {
            if ((FRONT & (1 << i)) != 0) {
                assertEquals(GaitPlanner.Phase.RAISED, planner.getPhase(i), "leg " + i);
                float height = planner.getFootInBodyFrame(i)[2] + planner.getPose().z;
                // well above the floor (the dance waves it down to a little below the body)
                assertTrue(height > planner.getPose().z / 2, "raised foot " + i + " only " + height + " mm above the floor");
            } else {
                assertNotEquals(GaitPlanner.Phase.RAISED, planner.getPhase(i), "leg " + i);
            }
        }
    }

    @Test
    void raisesTheFrontLegsAndPutsThemDownAgain() {
        planner.reset(80);
        planner.setQuadruped(true);
        float up = runUntilQuadruped(true, 20);
        assertOnFour();
        System.out.println("onto four legs: " + up + " s, " + lifts + " steps, margin " + planner.getStabilityMargin());
        // standing on four stays put
        int before = lifts;
        run(3, 0, 0, 0, 0);
        assertEquals(before, lifts);
        assertTrue(planner.getStabilityMargin() >= planner.getMinStabilityMargin(), "margin " + planner.getStabilityMargin());

        planner.setQuadruped(false);
        float down = runUntilQuadruped(false, 20);
        System.out.println("back onto six legs: " + down + " s");
        assertSettled(6.5f);
    }

    @Test
    void entersTheFourLegsHeightRangeExactly() {
        // review 2026-10-24 (B21): the target was the current height clamped to the range - it braked only inside and
        // ended ~0.4 mm past the bound
        float[][] cases = {{30, planner.getConfig().quadMinHeight}, {115, planner.getConfig().quadMaxHeight}};
        for (float[] c : cases) {
            setUp();
            planner.reset(c[0]);
            planner.setQuadruped(true);
            runUntilQuadruped(true, 30);
            assertEquals(c[1], planner.getPose().z, 0.06f, "from " + c[0] + " mm");
        }
    }

    /** On four legs for `seconds` with the command, one leg in the air at most; distance (mm) and turn (rad) */
    private float[] driveOnFour(float seconds, float vx, float vy, float yawRate) {
        float x = planner.getPose().x, y = planner.getPose().y, yaw = planner.getPose().yaw;
        for (int t = 0; t < seconds / DT; t++) {
            step(vx, vy, 0, yawRate);
            assertOnFour();
            int inAir = 0;
            for (int i = 0; i < planner.getLegCount(); i++) {
                inAir += planner.getPhase(i) == GaitPlanner.Phase.SWING ? 1 : 0;
            }
            assertTrue(inAir <= 1, inAir + " legs in the air");
        }
        return new float[]{(float) Math.hypot(planner.getPose().x - x, planner.getPose().y - y), planner.getPose().yaw - yaw};
    }

    /**
     * Six legs high up with LEVEL's tilt and slope changing, the robot's calibration (00072, 2026-10-26: a leg hung in
     * the air for 3 s at 101 mm, the body stood): random segments as GaitTraceExport.highUpWithLevel - no stall (speed
     * scale ~0 for 1 s while moving), and the case that hung before does put a foot down
     */
    @Test
    void noSwingHangsHighUpWithLevel() {
        JointLimits[] limits = JointLimits.simulator(RobotGeometry.LEGS);
        float[][] calibrated = {
                {-0.6719518f, 0.21816616f, 1.1082841f, 1.2653637f, 1.2653637f, 1.2653637f},
                {-0.061086524f, 0.3926991f, 1.0297443f, 1.2653637f, 1.2653637f, 1.2653637f},
                {0.7941248f, 0.07853982f, 0.93375117f, 1.2653637f, 1.2653637f, 1.2653637f},
                {-0.6894051f, 0.16580628f, 1.0646509f, 1.2653637f, 1.2653637f, 1.2653637f},
                {0.008726646f, 0.27925268f, 1.1082841f, 1.2653637f, 1.2653637f, 1.2653637f},
                {0.7941248f, 0.19198622f, 1.0210177f, 1.2653637f, 1.2653637f, 1.2653637f},
        };
        for (int i = 0; i < limits.length; i++) {
            float[] v = calibrated[i];
            limits[i].set(v[0], v[1], v[2], v[3], v[4], v[5]);
        }
        int putDowns = 0;
        for (long seed : new long[]{82, 1, 2, 3, 4, 5, 6, 7, 8, 9}) {
            java.util.Random random = new java.util.Random(seed);
            GaitPlanner p = new GaitPlanner(LegKinematics.DEFAULT, RobotGeometry.LEGS, limits);
            p.reset(95 + random.nextInt(3) * 5);
            float t = 0, stalled = 0;
            boolean[] wasDown = new boolean[p.getLegCount()];
            while (t < 30) {
                float length = 0.5f + random.nextInt(8) * 0.5f;
                double angle = random.nextInt(16) * Math.PI / 8;
                float speed = random.nextBoolean() ? 160 : 80;
                float vx = (float) (-Math.sin(angle) * speed), vy = (float) (Math.cos(angle) * speed);
                float yaw = random.nextBoolean() ? (random.nextInt(5) - 2) * 0.3f : 0;
                p.setBodyTilt((float) Math.toRadians(random.nextInt(7) - 3), (float) Math.toRadians(random.nextInt(7) - 3));
                p.setFloorSlope((float) Math.toRadians((random.nextInt(5) - 2) * 0.5f), (float) Math.toRadians((random.nextInt(5) - 2) * 0.5f));
                for (int k = 0; k < Math.round(length / DT); k++) {
                    p.tick(DT, vx, vy, 0, yaw);
                    stalled = p.getSpeedScale() < 0.05f ? stalled + DT : 0;
                    assertTrue(stalled < 1, "seed " + seed + ": stalled at " + t + " s");
                    for (int i = 0; i < p.getLegCount(); i++) {
                        boolean down = p.phase[i] == GaitPlanner.Phase.SWING && p.swings[i].down;
                        putDowns += down && !wasDown[i] ? 1 : 0;
                        wasDown[i] = down;
                    }
                    t += DT;
                }
            }
        }
        assertTrue(putDowns > 0, "the case put no foot down - it no longer tests SwingLegs.putDown");
    }

    @Test
    void walksEveryWayOnFourLegs() {
        // every 45 deg at the lowest, a middle and the highest height, from a fresh four legs stance each (the order of
        // the crawl depends on the direction)
        for (int k = 0; k < 24; k++) {
            setUp();
            planner.reset(new float[]{40, 60, 80}[k / 8]);
            planner.setQuadruped(true);
            runUntilQuadruped(true, 20);
            double angle = (k % 8) * Math.PI / 4;
            float vx = (float) Math.sin(angle) * SPEED, vy = (float) Math.cos(angle) * SPEED;
            float[] moved = driveOnFour(20, vx, vy, 0);
            System.out.printf("on four at %.0f mm, %3d deg from forward: %.1f mm/s%n", planner.getPose().z, k % 8 * 45, moved[0] / 20);
            // 0.4 until 2026-10-26: the crawl now waits for the body before each lift and keeps a 10 mm margin (stage A
            // of the four legs fixes - stable first: the slowest way 13.9 mm/s); stage B (shifting during the swing) is to
            // make it faster again
            assertTrue(moved[0] / 20 > 0.33f * SPEED, k % 8 * 45 + " deg at " + planner.getPose().z + " mm: walked only " + moved[0] + " mm");
        }
        run(4, 0, 0, 0, 0);
        assertOnFour();
    }

    @Test
    void turnsOnFourLegs() {
        planner.reset(80);
        planner.setQuadruped(true);
        runUntilQuadruped(true, 20);
        float[] moved = driveOnFour(20, 0, 0, 0.4f);
        System.out.printf("on four, turning at 0.4 rad/s: %.2f rad/s%n", moved[1] / 20);
        assertTrue(moved[1] > 1, "turned only " + moved[1] + " rad");
    }

    /** On a slope the centre of mass moves downhill of the body origin by height x tan(slope): the margin sees it */
    @Test
    void slopeMovesTheCentreOfMassDownhill() {
        planner.reset(80);
        step(0, 0, 0, 0);
        float level = planner.getStabilityMargin();
        planner.setFloorSlope((float) Math.toRadians(10), 0);   // the right side down: the centre of mass 14 mm right
        step(0, 0, 0, 0);
        float right = planner.getStabilityMargin();
        planner.setFloorSlope(0, (float) Math.toRadians(-10));  // the front down
        step(0, 0, 0, 0);
        float front = planner.getStabilityMargin();
        System.out.printf("margin at 80 mm: level %.1f, 10 deg roll %.1f, 10 deg pitch %.1f mm%n", level, right, front);
        assertTrue(right < level - 8 && front < level - 8, level + " / " + right + " / " + front);
        planner.setFloorSlope(0, 0);
        step(0, 0, 0, 0);
        assertEquals(level, planner.getStabilityMargin());
    }

    /**
     * Random driving on random slopes (up to 12 deg, the body levelled against them or not), six and four legs: the
     * centre of mass where gravity puts it stays inside the support (step() checks the margin every tick)
     */
    @Test
    void randomDrivingOnSlopesKeepsAllInvariants() {
        int moving = 0, blocked = 0;
        for (long seed = 1; seed <= 10; seed++) {
            setUp();
            boolean four = seed > 6;
            planner.reset(four ? 70 : 50 + seed * 8);
            if (four) {
                planner.setQuadruped(true);
                runUntilQuadruped(true, 20);
            }
            java.util.Random random = new java.util.Random(seed);
            float t = 0, roll = 0, pitch = 0;
            while (t < 40) {
                // a new slope, reached in 2 s (the robot walks onto it; its firmware filters the IMU's estimate)
                float max = (float) Math.toRadians(12);
                float nextRoll = (random.nextFloat() * 2 - 1) * max, nextPitch = (random.nextFloat() * 2 - 1) * max;
                boolean level = random.nextBoolean() && !four;
                float hold = 2 + random.nextFloat() * 2;
                float speed = four ? SPEED * 0.5f : SPEED;
                float vx = (random.nextFloat() * 2 - 1) * speed, vy = (random.nextFloat() * 2 - 1) * speed;
                float yaw = random.nextFloat() < 0.3f ? (random.nextFloat() * 2 - 1) * 0.4f : 0;
                for (int k = 0; k < Math.round(hold / DT); k++) {
                    float share = Math.min(1, k * DT / 2);
                    float r = roll + (nextRoll - roll) * share, p = pitch + (nextPitch - pitch) * share;
                    planner.setFloorSlope(r, p);
                    planner.setBodyTilt(level ? -r : 0, level ? -p : 0);
                    step(vx, vy, 0, yaw);
                    if (four) {
                        assertOnFour();
                    }
                }
                roll = nextRoll;
                pitch = nextPitch;
                t += hold;
            }
            moving += movingTicks;
            blocked += blockedTicks;
        }
        System.out.printf("on slopes, random driving: blocked %.0f %% of the moving time%n", 100f * blocked / moving);
    }

    @Test
    void randomDrivingOnFourLegsKeepsAllInvariants() {
        int moving = 0, blocked = 0;
        float distance = 0, time = 0;
        for (long seed = 1; seed <= 10; seed++) {
            setUp();
            planner.reset(80);
            planner.setQuadruped(true);
            runUntilQuadruped(true, 20);
            java.util.Random random = new java.util.Random(seed);
            float t = 0;
            while (t < 60) {
                float hold = 0.5f + random.nextFloat() * 2.5f;
                float vx = (random.nextFloat() * 2 - 1) * SPEED;
                float vy = (random.nextFloat() * 2 - 1) * SPEED;
                float vz = random.nextFloat() < 0.2f ? (random.nextFloat() * 2 - 1) * 20 : 0;
                float yaw = random.nextFloat() < 0.5f ? (random.nextFloat() * 2 - 1) * 0.6f : 0;
                if (random.nextFloat() < 0.1f) {
                    vx = vy = yaw = 0;
                }
                float x = planner.getPose().x, y = planner.getPose().y;
                for (int k = 0; k < Math.round(hold / DT); k++) {
                    step(vx, vy, vz, yaw);
                    assertOnFour();
                }
                distance += (float) Math.hypot(planner.getPose().x - x, planner.getPose().y - y);
                time += hold;
                t += hold;
            }
            moving += movingTicks;
            blocked += blockedTicks;
        }
        // only the safety (every tick, step()): backwards, sideways and diagonally it hardly moves yet
        System.out.printf("on four, random driving: %.1f mm/s on average, blocked %.0f %% of the moving time%n",
                distance / time, 100f * blocked / moving);
    }

    @Test
    void dancesOnFourLegs() {
        planner.reset(80);
        planner.setQuadruped(true);
        runUntilQuadruped(true, 20);
        float base = planner.getPose().z;
        Dance dance = new Dance();
        int liftsBefore = lifts;
        float low = Float.MAX_VALUE, high = -Float.MAX_VALUE, femurLow = Float.MAX_VALUE, femurHigh = -Float.MAX_VALUE;
        JointAngles a = new JointAngles();
        for (int t = 0; t < 10 / DT; t++) {
            // leaning right half way for the second half
            planner.setBodyTilt(t > 5 / DT ? planner.getConfig().maxTilt / 2 : 0, 0);
            dance.tick(planner, RobotGeometry.LEGS, DT, 120, planner.getPose().roll / planner.getConfig().maxTilt);
            step(0, 0, 0, 0);
            assertOnFour();
            low = Math.min(low, planner.getPose().z);
            high = Math.max(high, planner.getPose().z);
            float[] f = planner.getFootInLegFrame(0);
            assertTrue(LegKinematics.DEFAULT.inverse(f[0], f[1], f[2], a));
            femurLow = Math.min(femurLow, a.femur);
            femurHigh = Math.max(femurHigh, a.femur);
        }
        System.out.printf("dance: body %.1f..%.1f mm (base %.1f), left claw femur %.0f..%.0f deg%n", low, high, base,
                Math.toDegrees(femurLow), Math.toDegrees(femurHigh));
        assertEquals(liftsBefore, lifts, "the feet stay put while dancing");
        assertTrue(high - low > 6, "the body bobs " + (high - low) + " mm");
        assertTrue(Math.toDegrees(femurHigh - femurLow) > 20, "the claw waves");
        // stop: back to the plain pose, then the legs can go down
        Dance.stop(planner);
        planner.setBodyTilt(0, 0);
        run(2, 0, 0, 0, 0);
        assertEquals(base, planner.getPose().z, 0.1f);
        planner.setQuadruped(false);
        runUntilQuadruped(false, 20);
    }

    @Test
    void liesDownFromFourLegs() {
        planner.reset(80);
        planner.setQuadruped(true);
        runUntilQuadruped(true, 20);
        run(2, SPEED, 0, 0, 0);
        planner.lieDown();
        runUntil(GaitPlanner.Posture.RESTING, 40);
        assertResting();
        assertFalse(planner.isQuadruped());
    }
}
