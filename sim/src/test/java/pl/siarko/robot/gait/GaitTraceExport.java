package pl.siarko.robot.gait;

import org.junit.jupiter.api.Test;
import pl.siarko.robot.BodyPose;
import pl.siarko.robot.JointLimits;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.RobotGeometry;

import java.io.IOException;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Records GaitPlanner traces for the firmware port (firmware/test/test_gait), which replays the
 * commands and expects the same output every tick. Runs only on request:
 *
 * <pre>mvn test -Dtest=GaitTraceExport -Dgait.trace=../firmware/test/test_gait/trace.csv</pre>
 *
 * Format, one line per row:
 * <pre>
 * R,bodyHeight                       reset (a new planner: default tuning)
 * Z                                  resetResting (a new planner)
 * r,bodyHeight / z                   reset / resetResting of the same planner (GaitDriver reuses one: its tuning
 *                                    and whatever reset leaves stay)
 * C,name,value                       a tuning setter (setMaxJointSpeed, setGovernorK, setStepHeight... - name
 *                                    without "set", first letter lower case)
 * H,value                            maxStepHeight() returns value
 * U,bodyHeight                       standUp
 * D                                  lieDown
 * B,roll,pitch                       setBodyTilt (rad)
 * G,roll,pitch                       setFloorSlope (rad)
 * Q,0|1                              setQuadruped
 * N,bpm                              Dance.tick before the next tick (roll share from the pose), the dance of this
 *                                    scenario (a new one after R / Z)
 * S                                  Dance.stop (and the dance restarts from its first beat)
 * L,leg,c0,c1,c2,h0,h1,h2            the servo travel of a leg (JointLimits: centre, half - coxa, femur, tibia, rad)
 *                                    for the planners from now on (read live; the simulator's model until then)
 * T,vx,vy,vz,yaw, x,y,z,yaw,roll,pitch, speedScale,stabilityMargin,governorScale, swing,raised,
 *   6x foot in the leg frame (x,y,z), 6x neutral point (x,y,z)
 * </pre>
 * swing / raised: bit i set = leg i in SWING / RAISED. Floats in Java's shortest round-trip form: strtof gives the
 * same float, the port compares them bit for bit.
 */
class GaitTraceExport {

    static final float DT = 0.02f;
    static final float HEIGHT = 50;
    static final float SPEED = 40;
    static final float YAW = 0.6f;
    static final float HEIGHT_RATE = 20;

    private PrintWriter out;
    private GaitPlanner planner;
    private Dance dance = new Dance();
    /** Servo travel of each leg, shared by the planners (L rows) */
    private final JointLimits[] limits = JointLimits.simulator(RobotGeometry.LEGS);

    @Test
    void export() throws IOException {
        String file = System.getProperty("gait.trace");
        assumeTrue(file != null, "set -Dgait.trace=<file> to record the traces");
        Path path = Path.of(file);
        Files.createDirectories(path.toAbsolutePath().getParent());
        try (PrintWriter writer = new PrintWriter(Files.newBufferedWriter(path))) {
            out = writer;
            out.println("# GaitPlanner traces recorded by sim/src/test/java/pl/siarko/robot/gait/GaitTraceExport.java");
            out.println("# dt=" + DT + " - regenerate whenever GaitPlanner changes");

            // scripted: every kind of motion, direction changes, stops
            reset(HEIGHT);
            run(1, 0, 0, 0, 0);
            run(4, 0, SPEED, 0, 0);
            run(3, SPEED, 0, 0, 0);
            run(3, -SPEED * 0.7f, -SPEED * 0.7f, 0, 0);
            run(3, 0, 0, 0, YAW);
            run(3, 0, SPEED, 0, -YAW);
            run(1, 0, 0, 0, 0);
            run(2, 0, 0, HEIGHT_RATE, 0);
            run(2, 0, -SPEED, 0, 0);
            run(3, 0, 0, -HEIGHT_RATE, 0);
            run(2, SPEED * 0.5f, SPEED * 0.5f, 0, YAW * 0.5f);
            run(1, 0, 0, 0, 0);

            // lying down and standing up, changing the mind half way, commands while not standing
            restingReset();
            run(0.5f, SPEED, 0, 0, 0);
            standUp(HEIGHT);
            run(5, 0, 0, 0, 0);
            run(2, SPEED, SPEED * 0.5f, 0, YAW * 0.5f);
            lieDown();
            run(5, 0, 0, 0, 0);
            standUp(HEIGHT + 10);
            run(2, 0, 0, 0, 0);
            lieDown();
            run(1, 0, 0, 0, 0);
            standUp(HEIGHT);
            run(5, 0, 0, 0, 0);
            run(2, -SPEED, 0, 0, 0);

            // fast: the speed governor at work - low, high, turning, changing direction
            reset(25);
            run(3, 0, 160, 0, 0);
            run(2, 110, 110, 0, 0.3f);
            reset(110);
            run(3, 0, 160, 0, 0.3f);
            run(2, -160, 0, 0, -0.6f);
            run(1, 0, 0, 0, 0);

            // body tilt: standing still, limited high up, walking tilted
            reset(80);
            run(0.5f, 0, 0, 0, 0);
            tilt(15, -10);
            run(1, 0, 0, 0, 0);
            tilt(-20, 20);
            run(1.5f, 0, 0, 0, 0);
            run(1.5f, 0, SPEED, 0, 0);
            run(1, 0, 0, 0, 0);
            reset(110);
            tilt(20, 0);
            run(1, 0, 0, 0, 0);
            // circling the stick beyond the reach: the body follows along its edge
            for (int k = 0; k < 8; k++) {
                tilt(20 * (float) Math.cos(k * Math.PI / 4), 20 * (float) Math.sin(k * Math.PI / 4));
                run(0.3f, 0, 0, 0, 0);
            }
            tilt(0, 0);
            run(0.5f, 0, 0, 0, 0);
            // walking tilted (the tilt has priority), levelling after the feet stepped, lying down tilted
            reset(80);
            tilt(14, -14);
            run(1, 0, 0, 0, 0);
            run(3, SPEED, SPEED * 0.5f, 0, YAW * 0.5f);
            run(1.5f, 0, -SPEED * 2, 0, 0);
            tilt(0, 0);
            run(1.5f, 0, 0, 0, 0);
            tilt(-10, 10);
            run(2, SPEED, 0, 0, -YAW);
            lieDown();
            run(6, 0, 0, 0, 0);

            // walking fast, lie down and at once stand up again: standing up plans its stages once the body has
            // stopped (B19)
            reset(HEIGHT);
            run(2, 0, SPEED * 2, 0, 0);
            lieDown();
            run(0.04f, 0, 0, 0, 0);
            standUp(HEIGHT);
            untilPosture(GaitPlanner.Posture.STANDING, 30);

            // quadruped mode from below its height range: up to quadMinHeight first, then the legs up (B21)
            reset(30);
            quadruped(true);
            untilStanding(true, 30);
            run(2, 0, SPEED, 0, 0);

            // quadruped mode: in, crawling every way (diagonal, backwards, turning, height change), settling, out
            reset(80);
            run(0.5f, 0, 0, 0, 0);
            quadruped(true);
            untilStanding(true, 30);
            run(4, 0, SPEED, 0, 0);
            run(4, SPEED * 0.7f, SPEED * 0.7f, 0, 0);
            run(3, SPEED, 0, 0, 0);
            run(4, 0, -SPEED, 0, 0);
            run(3, 0, 0, 0, YAW);
            run(3, 0, SPEED, 0, -YAW * 0.5f);
            run(2.5f, 0, 0, -HEIGHT_RATE, 0);   // down to quadMinHeight
            run(3, -SPEED * 0.7f, SPEED * 0.7f, 0, 0);
            run(2, 0, 0, HEIGHT_RATE, 0);
            run(2.5f, 0, 0, 0, 0);              // the feet settle
            quadruped(false);
            untilStanding(false, 30);
            run(1, 0, 0, 0, 0);
            // lying down from the quadruped mode: the legs down first; changing the mind on the way in
            reset(HEIGHT);
            quadruped(true);
            run(2, 0, 0, 0, 0);
            quadruped(false);       // the way in finishes, then the way out
            untilStanding(true, 30);
            run(1, 0, 0, 0, 0);
            quadruped(true);        // the same: the way out finishes, then in again
            untilStanding(true, 40);
            run(3, -SPEED, SPEED * 0.3f, 0, 0);
            lieDown();
            for (int k = 0; k < Math.round(40 / DT) && planner.getPosture() != GaitPlanner.Posture.RESTING; k++) {
                run(DT, 0, 0, 0, 0);
            }
            assertTrue(planner.getPosture() == GaitPlanner.Posture.RESTING, "lying down from four legs");

            // dancing on four legs: claws and body to the beat, leaning with the tilt, two tempos; then out
            reset(80);
            quadruped(true);
            untilStanding(true, 30);
            danceRun(3, 120);
            tilt(10, 0);
            danceRun(3, 120);
            tilt(-8, 6);
            danceRun(3, 160);
            tilt(0, 0);
            danceStop();
            run(2, 0, 0, 0, 0);
            quadruped(false);
            untilStanding(false, 30);

            // GaitDriver on the robot: one planner for the session, started again from lying (begin = resetResting)
            // with its tuning; the step height slider; standing up / lying down / four legs in between
            restingReset();
            tune("restHeight", 20);
            standUp(80);
            untilPosture(GaitPlanner.Posture.STANDING, 30);
            run(3, 0, SPEED, 0, 0);
            tune("stepHeight", 30);
            maxStepHeight();
            run(2, SPEED, 0, 0, YAW * 0.5f);
            lieDown();
            untilPosture(GaitPlanner.Posture.RESTING, 40);
            restingAgain();
            standUp(50);
            untilPosture(GaitPlanner.Posture.STANDING, 30);
            run(2, -SPEED, SPEED * 0.5f, 0, 0);
            quadruped(true);
            untilStanding(true, 30);
            run(2, 0, SPEED, 0, 0);
            restingAgain();         // started again in the middle of everything (the menu and back)
            standUp(80);
            untilPosture(GaitPlanner.Posture.STANDING, 30);
            run(2, 0, SPEED, 0, YAW);
            resetAgain(60);
            run(2, SPEED, 0, 0, 0);

            // tuning variants (the robot runs the defaults; the switches must stay ported too)
            reset(HEIGHT);
            tune("maxJointSpeed", (float) Math.toRadians(400));
            run(3, 0, SPEED * 2, 0, 0);
            run(2, SPEED, 0, 0, YAW);
            run(2, 0, 0, HEIGHT_RATE, 0);
            lieDown();
            untilPosture(GaitPlanner.Posture.RESTING, 40);
            reset(80);
            tune("governorK", 0);
            run(3, 0, 160, 0, 0);
            run(2, 110, 110, 0, 0.3f);
            reset(80);
            tune("minStanceKnee", 0);
            tune("maxCenteredStepOffset", 0);
            run(3, 0, 160, 0, 0);
            run(2, -110, 0, 0, -0.3f);
            // the step height slider while walking, its limit at different heights
            reset(HEIGHT);
            maxStepHeight();
            tune("stepHeight", 10);
            run(2, 0, SPEED, 0, 0);
            tune("stepHeight", 40);
            maxStepHeight();
            run(2, SPEED, 0, 0, 0);
            reset(110);
            maxStepHeight();
            tune("stepHeight", 40);
            run(2, 0, SPEED, 0, 0);

            // joystick-like random driving, as in GaitPlannerTest.randomDrivingKeepsAllInvariants
            for (long seed = 1; seed <= 2; seed++) {
                reset(HEIGHT);
                Random random = new Random(seed);
                float time = 0;
                while (time < 12) {
                    float hold = 0.5f + random.nextFloat() * 1.5f;
                    float vx = (random.nextFloat() * 2 - 1) * SPEED;
                    float vy = (random.nextFloat() * 2 - 1) * SPEED;
                    float vz = random.nextFloat() < 0.2f ? (random.nextFloat() * 2 - 1) * HEIGHT_RATE : 0;
                    float yaw = random.nextFloat() < 0.5f ? (random.nextFloat() * 2 - 1) * YAW : 0;
                    if (random.nextFloat() < 0.1f) {
                        vx = vy = yaw = 0;
                    }
                    run(hold, vx, vy, vz, yaw);
                    time += hold;
                }
            }

            // the robot's servo travel (the calibration defaults in hardware.h: shifted centres) and one narrower joint
            // - per-leg limits in reach, neutral points, the raised pose; then back to the simulator's model
            for (int i = 0; i < ROBOT_LIMITS.length; i++) {
                limits(i, ROBOT_LIMITS[i]);
            }
            float[] narrow = ROBOT_LIMITS[4].clone();
            narrow[4] = 1.0f;
            limits(4, narrow);
            restingReset();
            standUp(80);
            untilPosture(GaitPlanner.Posture.STANDING, 30);
            run(3, 0, SPEED, 0, 0);
            run(2, SPEED, 0, 0, YAW);
            run(2, 0, 0, HEIGHT_RATE, 0);
            quadruped(true);
            untilStanding(true, 30);
            run(3, 0, SPEED, 0, 0);
            danceRun(2, 120);
            danceStop();
            quadruped(false);
            untilStanding(false, 30);
            lieDown();
            untilPosture(GaitPlanner.Posture.RESTING, 40);
            for (int i = 0; i < limits.length; i++) {
                JointLimits l = JointLimits.simulator(RobotGeometry.LEGS[i]);
                limits(i, new float[]{l.center[0], l.center[1], l.center[2], l.half[0], l.half[1], l.half[2]});
            }

            // on a slope (setFloorSlope - the IMU on the robot): the centre of mass downhill of the body; six legs
            // levelled and not, across and along the slope, the slope changing; four legs crawling up and across one
            reset(80);
            slope(10, 0);
            run(1, 0, 0, 0, 0);
            run(3, 0, SPEED, 0, 0);
            tilt(-10, 0);
            run(1, 0, 0, 0, 0);
            run(3, SPEED, 0, 0, YAW * 0.5f);
            slope(-6, 12);
            run(3, 0, -SPEED * 2, 0, 0);
            run(2, 0, 0, HEIGHT_RATE, 0);
            reset(80);
            run(0.5f, 0, 0, 0, 0);
            quadruped(true);
            untilStanding(true, 30);
            slope(0, 6);
            run(4, 0, SPEED, 0, 0);
            slope(5, 0);
            run(3, SPEED * 0.7f, 0, 0, 0);
            run(2, 0, 0, 0, YAW);
            slope(0, 0);
            run(1, 0, 0, 0, 0);

            // six legs high up with LEVEL's tilt and slope, the robot's calibration (2026-10-26): a swing replanned
            // again and again is put down, the foot put down rests while its neighbour steps (SwingLegs MAX_REPLANS,
            // PUT_DOWN_REST) - the first put-down at 11.3 s
            for (int i = 0; i < limits.length; i++) {
                limits(i, CALIBRATED_LIMITS[i]);
            }
            highUpWithLevel(82, 13);
        }
    }

    /** The robot's servo travel from its calibration (sim/tools/robot.py limits, 2026-10-26), planner legs 0-5 */
    private static final float[][] CALIBRATED_LIMITS = {
            {-0.6719518f, 0.21816616f, 1.1082841f, 1.2653637f, 1.2653637f, 1.2653637f},
            {-0.061086524f, 0.3926991f, 1.0297443f, 1.2653637f, 1.2653637f, 1.2653637f},
            {0.7941248f, 0.07853982f, 0.93375117f, 1.2653637f, 1.2653637f, 1.2653637f},
            {-0.6894051f, 0.16580628f, 1.0646509f, 1.2653637f, 1.2653637f, 1.2653637f},
            {0.008726646f, 0.27925268f, 1.1082841f, 1.2653637f, 1.2653637f, 1.2653637f},
            {0.7941248f, 0.19198622f, 1.0210177f, 1.2653637f, 1.2653637f, 1.2653637f},
    };

    /**
     * Random segments high up (95-105 mm): any direction at 80 / 160 mm/s, turning, the body tilt and the floor's slope
     * changing each segment as LEVEL does (+-3 deg, +-1 deg) - GaitPlannerTest.noSwingHangsHighUpWithLevel
     */
    private void highUpWithLevel(long seed, float seconds) {
        java.util.Random random = new java.util.Random(seed);
        reset(95 + random.nextInt(3) * 5);
        float t = 0;
        while (t < seconds) {
            float length = 0.5f + random.nextInt(8) * 0.5f;
            double angle = random.nextInt(16) * Math.PI / 8;
            float speed = random.nextBoolean() ? 160 : 80;
            float vx = (float) (-Math.sin(angle) * speed), vy = (float) (Math.cos(angle) * speed);
            float yaw = random.nextBoolean() ? (random.nextInt(5) - 2) * 0.3f : 0;
            tilt(random.nextInt(7) - 3, random.nextInt(7) - 3);
            slope((random.nextInt(5) - 2) * 0.5f, (random.nextInt(5) - 2) * 0.5f);
            run(length, vx, vy, 0, yaw);
            t += length;
        }
    }

    /** limitsFromCalibration of the hardware.h defaults, planner legs 0-5: centre coxa / femur / tibia, half x3 (rad) */
    private static final float[][] ROBOT_LIMITS = {
            {-0.67195183f, 0.235619426f, 1.108284f, 1.26536369f, 1.26536369f, 1.26536369f},
            {-0.0610865355f, 0.165806293f, 1.12573743f, 1.26536369f, 1.26536369f, 1.26536369f},
            {0.794124782f, 0.130899668f, 0.933751106f, 1.26536369f, 1.26536369f, 1.26536369f},
            {-0.689405024f, 0.165806293f, 1.06465077f, 1.26536369f, 1.26536369f, 1.26536369f},
            {0.00872659683f, 0.270526052f, 0.933751106f, 1.26536369f, 1.26536369f, 1.26536369f},
            {0.794124782f, 0.218166113f, 1.02101755f, 1.26536369f, 1.26536369f, 1.26536369f},
    };

    /** Servo travel of leg i for the planners from now on (read live) */
    private void limits(int i, float[] v) {
        limits[i].set(v[0], v[1], v[2], v[3], v[4], v[5]);
        out.println("L," + i + "," + v[0] + "," + v[1] + "," + v[2] + "," + v[3] + "," + v[4] + "," + v[5]);
    }

    private void reset(float height) {
        planner = new GaitPlanner(LegKinematics.DEFAULT, RobotGeometry.LEGS, limits);
        dance = new Dance();
        planner.reset(height);
        out.println("R," + height);
    }

    private void restingReset() {
        planner = new GaitPlanner(LegKinematics.DEFAULT, RobotGeometry.LEGS, limits);
        dance = new Dance();
        planner.resetResting();
        out.println("Z");
    }

    /** reset of the same planner (GaitDriver) */
    private void resetAgain(float height) {
        planner.reset(height);
        out.println("r," + height);
    }

    /** resetResting of the same planner (GaitDriver.begin) */
    private void restingAgain() {
        planner.resetResting();
        dance.restart();
        out.println("z");
    }

    /** A tuning setter by name (the port maps the same names) */
    private void tune(String name, float value) {
        switch (name) {
            case "maxJointSpeed" -> planner.getConfig().maxJointSpeed = value;
            case "governorK" -> planner.setGovernorK(value);
            case "minStanceKnee" -> planner.getConfig().minStanceKnee = value;
            case "maxCenteredStepOffset" -> planner.getConfig().maxCenteredStepOffset = value;
            case "stepHeight" -> planner.getConfig().stepHeight = value;
            case "restHeight" -> planner.getConfig().restHeight = value;
            default -> throw new IllegalArgumentException(name);
        }
        out.println("C," + name + "," + value);
    }

    private void maxStepHeight() {
        out.println("H," + planner.maxStepHeight());
    }

    /** Idle ticks until the posture, at most maxSeconds */
    private void untilPosture(GaitPlanner.Posture posture, float maxSeconds) {
        for (int k = 0; k < Math.round(maxSeconds / DT) && planner.getPosture() != posture; k++) {
            run(DT, 0, 0, 0, 0);
        }
        assertTrue(planner.getPosture() == posture, "not " + posture + " after " + maxSeconds + " s");
    }

    private void standUp(float height) {
        planner.standUp(height);
        out.println("U," + height);
    }

    private void lieDown() {
        planner.lieDown();
        out.println("D");
    }

    private void quadruped(boolean on) {
        planner.setQuadruped(on);
        out.println("Q," + (on ? 1 : 0));
    }

    /** Idle ticks until STANDING in (or out of) the quadruped mode, at most maxSeconds */
    private void untilStanding(boolean quadruped, float maxSeconds) {
        for (int k = 0; k < Math.round(maxSeconds / DT); k++) {
            if (planner.getPosture() == GaitPlanner.Posture.STANDING && planner.isQuadruped() == quadruped) {
                return;
            }
            run(DT, 0, 0, 0, 0);
        }
        assertTrue(false, "not standing " + (quadruped ? "on four" : "on six") + " legs after " + maxSeconds + " s");
    }

    private void tilt(float rollDeg, float pitchDeg) {
        float roll = (float) Math.toRadians(rollDeg), pitch = (float) Math.toRadians(pitchDeg);
        planner.setBodyTilt(roll, pitch);
        out.println("B," + roll + "," + pitch);
    }

    private void slope(float rollDeg, float pitchDeg) {
        float roll = (float) Math.toRadians(rollDeg), pitch = (float) Math.toRadians(pitchDeg);
        planner.setFloorSlope(roll, pitch);
        out.println("G," + roll + "," + pitch);
    }

    /** Standing still, dancing at the tempo */
    private void danceRun(float seconds, float bpm) {
        for (int k = 0; k < Math.round(seconds / DT); k++) {
            dance.tick(planner, RobotGeometry.LEGS, DT, bpm, planner.getPose().roll / planner.getConfig().maxTilt);
            out.println("N," + bpm);
            tickAndWrite(0, 0, 0, 0);
        }
    }

    private void danceStop() {
        Dance.stop(planner);
        dance.restart();
        out.println("S");
    }

    private void run(float seconds, float vx, float vy, float vz, float yaw) {
        for (int k = 0; k < Math.round(seconds / DT); k++) {
            tickAndWrite(vx, vy, vz, yaw);
        }
    }

    private void tickAndWrite(float vx, float vy, float vz, float yaw) {
        {
            planner.tick(DT, vx, vy, vz, yaw);
            StringBuilder line = new StringBuilder("T");
            append(line, vx, vy, vz, yaw);
            BodyPose pose = planner.getPose();
            append(line, pose.x, pose.y, pose.z, pose.yaw, pose.roll, pose.pitch);
            append(line, planner.getSpeedScale(), planner.getStabilityMargin(), planner.getGovernorScale());
            int swing = 0, raised = 0;
            for (int i = 0; i < planner.getLegCount(); i++) {
                if (planner.getPhase(i) == GaitPlanner.Phase.SWING) {
                    swing |= 1 << i;
                } else if (planner.getPhase(i) == GaitPlanner.Phase.RAISED) {
                    raised |= 1 << i;
                }
            }
            line.append(',').append(swing).append(',').append(raised);
            for (int i = 0; i < planner.getLegCount(); i++) {
                float[] foot = planner.getFootInLegFrame(i);
                append(line, foot[0], foot[1], foot[2]);
            }
            for (int i = 0; i < planner.getLegCount(); i++) {
                float[] neutral = planner.getNeutralPoint(i);
                append(line, neutral[0], neutral[1], neutral[2]);
            }
            out.println(line);
        }
    }

    private static void append(StringBuilder line, float... values) {
        for (float v : values) {
            line.append(',').append(v);
        }
    }
}
