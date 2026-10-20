package pl.siarko.robot.gait;

import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Random;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Records GaitPlanner traces for the firmware port (firmware/test/test_gait), which replays the
 * commands and expects the same output every tick. Runs only on request:
 *
 * <pre>mvn test -Dtest=GaitTraceExport -Dgait.trace=../firmware/test/test_gait/trace.csv</pre>
 *
 * Format, one line per row:
 * <pre>
 * R,bodyHeight                       reset
 * Z                                  resetResting
 * U,bodyHeight                       standUp
 * D                                  lieDown
 * B,roll,pitch                       setBodyTilt (rad)
 * T,vx,vy,vz,yaw, x,y,z,yaw, speedScale,stabilityMargin, phases, 6x foot in leg frame (x,y,z)
 * </pre>
 * phases: bit i set = leg i in swing. Floats in Java's shortest round-trip form (strtof gives the same float).
 */
class GaitTraceExport {

    static final float DT = 0.02f;
    static final float HEIGHT = 50;
    static final float SPEED = 40;
    static final float YAW = 0.6f;
    static final float HEIGHT_RATE = 20;

    private PrintWriter out;
    private GaitPlanner planner;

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
        }
    }

    private void reset(float height) {
        planner = new GaitPlanner();
        planner.reset(height);
        out.println("R," + height);
    }

    private void restingReset() {
        planner = new GaitPlanner();
        planner.resetResting();
        out.println("Z");
    }

    private void standUp(float height) {
        planner.standUp(height);
        out.println("U," + height);
    }

    private void lieDown() {
        planner.lieDown();
        out.println("D");
    }

    private void tilt(float rollDeg, float pitchDeg) {
        float roll = (float) Math.toRadians(rollDeg), pitch = (float) Math.toRadians(pitchDeg);
        planner.setBodyTilt(roll, pitch);
        out.println("B," + roll + "," + pitch);
    }

    private void run(float seconds, float vx, float vy, float vz, float yaw) {
        for (int k = 0; k < Math.round(seconds / DT); k++) {
            planner.tick(DT, vx, vy, vz, yaw);
            StringBuilder line = new StringBuilder("T");
            append(line, vx, vy, vz, yaw);
            append(line, planner.getPose().x, planner.getPose().y, planner.getPose().z, planner.getPose().yaw);
            append(line, planner.getSpeedScale(), planner.getStabilityMargin());
            int phases = 0;
            for (int i = 0; i < planner.getLegCount(); i++) {
                if (planner.getPhase(i) == GaitPlanner.Phase.SWING) {
                    phases |= 1 << i;
                }
            }
            line.append(',').append(phases);
            for (int i = 0; i < planner.getLegCount(); i++) {
                float[] foot = planner.getFootInLegFrame(i);
                append(line, foot[0], foot[1], foot[2]);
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
