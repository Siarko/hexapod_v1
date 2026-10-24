package pl.siarko.sketch.kinematics.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.sketch.kinematics.JointLoad;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.robot.ServoModel;
import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.sketch.Config;
import processing.core.PApplet;

import java.awt.*;

/**
 * The planner's joint angles sent to a {@link ServoModel} like the robot sends them to its servos (every
 * control tick), and how far the modelled joints are behind: the joint lag, the step height the feet really
 * reach and how late they land. Draws the foot trails of both (the plan thin, the model thick).
 */
public class ServoMonitor {

    /** Trail length, control ticks (2 s at 50 Hz) */
    private static final int TRAIL = 100;
    /** The lag shown is the largest over this many ticks (2 s) */
    private static final int LAG_WINDOW = 100;
    /** A modelled foot this close to the floor has landed, mm */
    private static final float LANDED = 2;
    /** A swing is over for the statistics when the modelled foot landed, at the latest this long after the plan, s */
    private static final float LANDING_WAIT = 0.3f;
    private static final float DEG = (float) (180 / Math.PI);

    private final int legCount;
    private final LegKinematics kinematics = LegKinematics.DEFAULT;
    private final ServoModel model;
    private final float[] commanded;
    /** Scratch for the planner's angles */
    private final float[] planned;
    private boolean started = false;
    /** Bit i = leg i was in the air in the last tick */
    private int lastSwinging = 0;
    /** The body pose of the last tick */
    private final BodyPose pose = new BodyPose();

    private final float[][][] planTrail, modelTrail;
    private int trailHead = 0, trailSize = 0;

    private final float[] lagWindow = new float[LAG_WINDOW];
    private final int[] lagJointWindow = new int[LAG_WINDOW];
    private int lagHead = 0;

    /** Swing statistics per leg: in the air (plan) or waiting for the model to land */
    private final boolean[] recording;
    private final boolean[] wasSwinging;
    private final float[] planPeak, modelPeak, sinceTouchdown, landingDelay;
    /** Of the last finished swing: plan / model foot height, how late the model landed (s) */
    private final float[] lastPlanPeak, lastModelPeak, lastLandingDelay;
    private final boolean[] hasLast;

    /** The static joint load of the commanded pose (the plan, not the model - the servos hold the plan) */
    private final JointLoad load = JointLoad.robot();
    /** The largest load share over the last 2 s and its joint */
    private final float[] loadWindow = new float[LAG_WINDOW];
    private final int[] loadJointWindow = new int[LAG_WINDOW];

    private final JointAngles angles = new JointAngles();
    private final float[] foot = new float[3];
    private final float[] world = new float[3];

    public ServoMonitor(int legCount) {
        this.legCount = legCount;
        model = new ServoModel(legCount * 3);
        commanded = new float[legCount * 3];
        planned = new float[legCount * 3];
        planTrail = new float[legCount][TRAIL][3];
        modelTrail = new float[legCount][TRAIL][3];
        recording = new boolean[legCount];
        wasSwinging = new boolean[legCount];
        planPeak = new float[legCount];
        modelPeak = new float[legCount];
        sinceTouchdown = new float[legCount];
        landingDelay = new float[legCount];
        lastPlanPeak = new float[legCount];
        lastModelPeak = new float[legCount];
        lastLandingDelay = new float[legCount];
        hasLast = new boolean[legCount];
    }

    public ServoModel getModel() {
        return model;
    }

    /** Advance the servos by dt (between control ticks too - the drawing is smooth) */
    public void advance(float dt) {
        if (started) {
            model.update(dt);
        }
    }

    /** After a planner tick: its angles to the servos, trails and statistics */
    public void afterTick(GaitPlanner planner, float dt) {
        int swinging = 0;
        for (int i = 0; i < legCount; i++) {
            float[] f = planner.getFootInLegFrame(i);
            if (kinematics.inverse(f[0], f[1], f[2], angles)) {
                planned[i * 3] = angles.coxa;
                planned[i * 3 + 1] = angles.femur;
                planned[i * 3 + 2] = angles.tibia;
            }
            if (planner.getPhase(i) != GaitPlanner.Phase.STANCE) {
                swinging |= 1 << i;
            }
        }
        afterTick(planned, planner.getPose(), swinging, dt);
    }

    /**
     * After a control tick (the local planner or the robot's telemetry)
     *
     * @param joints   the commanded geometric joint angles, legs in the planner order, coxa / femur / tibia
     * @param swinging bit i = leg i in the air
     */
    public void afterTick(float[] joints, BodyPose tickPose, int swinging, float dt) {
        System.arraycopy(joints, 0, commanded, 0, commanded.length);
        pose.set(tickPose);
        lastSwinging = swinging;
        if (!started) {
            model.reset(commanded);
            started = true;
        }
        model.command(commanded);

        int slot = (trailHead + trailSize) % TRAIL;
        if (trailSize == TRAIL) {
            trailHead = (trailHead + 1) % TRAIL;
        } else {
            trailSize++;
        }
        float worstLag = 0;
        int worstJoint = 0;
        for (int i = 0; i < legCount; i++) {
            footWorld(i, commanded, planTrail[i][slot]);
            modelFootWorld(i, pose, modelTrail[i][slot]);
            for (int j = i * 3; j < i * 3 + 3; j++) {
                float lag = Math.abs(model.getPosition(j) - commanded[j]);
                if (lag > worstLag) {
                    worstLag = lag;
                    worstJoint = j;
                }
            }
            recordSwing(i, (swinging & (1 << i)) != 0, planTrail[i][slot][2],
                    modelTrail[i][slot][2], dt);
        }
        lagWindow[lagHead] = worstLag;
        lagJointWindow[lagHead] = worstJoint;
        load.compute(commanded, swinging, pose.z, pose.roll, pose.pitch);
        int loaded = load.getWorstJoint();
        loadWindow[lagHead] = load.getShare(loaded / 3, loaded % 3);
        loadJointWindow[lagHead] = loaded;
        lagHead = (lagHead + 1) % LAG_WINDOW;
    }

    private void recordSwing(int i, boolean swinging, float planZ, float modelZ, float dt) {
        if (swinging && !wasSwinging[i]) {
            if (recording[i]) {
                finishSwing(i); // lifted again before the model landed
            }
            recording[i] = true;
            planPeak[i] = 0;
            modelPeak[i] = 0;
            sinceTouchdown[i] = 0;
            landingDelay[i] = -1;
        }
        wasSwinging[i] = swinging;
        if (!recording[i]) {
            return;
        }
        planPeak[i] = Math.max(planPeak[i], planZ);
        modelPeak[i] = Math.max(modelPeak[i], modelZ);
        if (swinging) {
            return;
        }
        if (landingDelay[i] < 0 && modelZ < LANDED) {
            landingDelay[i] = sinceTouchdown[i];
        }
        sinceTouchdown[i] += dt;
        if (landingDelay[i] >= 0 || sinceTouchdown[i] > LANDING_WAIT) {
            finishSwing(i);
        }
    }

    private void finishSwing(int i) {
        recording[i] = false;
        lastPlanPeak[i] = planPeak[i];
        lastModelPeak[i] = modelPeak[i];
        lastLandingDelay[i] = landingDelay[i] < 0 ? sinceTouchdown[i] : landingDelay[i];
        hasLast[i] = true;
    }

    private void modelFootWorld(int i, BodyPose pose, float[] out) {
        angles.set(model.getPosition(i * 3), model.getPosition(i * 3 + 1), model.getPosition(i * 3 + 2));
        kinematics.forward(angles, foot);
        Frames.legToWorld(pose, RobotGeometry.LEGS[i], foot[0], foot[1], foot[2], out);
    }

    /** Foot of leg i for these joint angles, world frame, at the last tick's body pose */
    private void footWorld(int i, float[] joints, float[] out) {
        angles.set(joints[i * 3], joints[i * 3 + 1], joints[i * 3 + 2]);
        kinematics.forward(angles, foot);
        Frames.legToWorld(pose, RobotGeometry.LEGS[i], foot[0], foot[1], foot[2], out);
    }

    /** The static joint load of the last tick's commanded pose */
    public JointLoad getLoad() {
        return load;
    }

    /** The body pose of the last tick */
    public BodyPose getPose() {
        return pose;
    }

    /** A tick came (commanded angles exist) */
    public boolean isStarted() {
        return started;
    }

    /** Bit i = leg i in the air in the last tick */
    public int getSwinging() {
        return lastSwinging;
    }

    /** The last tick's commanded joint angles of leg i */
    public JointAngles getCommanded(int i, JointAngles out) {
        return out.set(commanded[i * 3], commanded[i * 3 + 1], commanded[i * 3 + 2]);
    }

    /** Foot of leg i, world frame at the last tick's body pose: as commanded / as the servo model has it now */
    public void getCommandedFoot(int i, float[] out) {
        footWorld(i, commanded, out);
    }

    public void getModelFoot(int i, float[] out) {
        modelFootWorld(i, pose, out);
    }

    /** Modelled joint angles of leg i now */
    public JointAngles getModelAngles(int i, JointAngles out) {
        return out.set(model.getPosition(i * 3), model.getPosition(i * 3 + 1), model.getPosition(i * 3 + 2));
    }

    /**
     * Three lines: the largest joint lag over the last 2 s; the step height planned / reached (mean over the
     * legs' last steps, the lowest); how late the feet land (mean, worst); the largest static joint load over
     * the last 2 s (% of the servo's stall torque)
     */
    /** The four status lines: the worst lag, the step heights, the landing delays, the worst load */
    public record Stats(String lag, String step, String landing, String load) {
    }

    /** The status lines of the last steps / window */
    public Stats stats() {
        float worstLag = 0;
        int worstJoint = 0;
        for (int k = 0; k < LAG_WINDOW; k++) {
            if (lagWindow[k] > worstLag) {
                worstLag = lagWindow[k];
                worstJoint = lagJointWindow[k];
            }
        }
        String[] joints = {"coxa", "femur", "tibia"};
        float plan = 0, reached = 0, lowest = Float.MAX_VALUE, late = 0, latest = 0;
        int n = 0;
        for (int i = 0; i < legCount; i++) {
            if (hasLast[i]) {
                plan += lastPlanPeak[i];
                reached += lastModelPeak[i];
                lowest = Math.min(lowest, lastModelPeak[i]);
                late += lastLandingDelay[i];
                latest = Math.max(latest, lastLandingDelay[i]);
                n++;
            }
        }
        String lag = String.format("Lag %.0f deg (leg %d %s)", worstLag * DEG, worstJoint / 3 + 1, joints[worstJoint % 3]);
        float worstLoad = 0;
        int loadJoint = 0;
        for (int k = 0; k < LAG_WINDOW; k++) {
            if (loadWindow[k] > worstLoad) {
                worstLoad = loadWindow[k];
                loadJoint = loadJointWindow[k];
            }
        }
        String load = String.format("Load %.0f %% of stall (leg %d %s)", worstLoad * 100, loadJoint / 3 + 1, joints[loadJoint % 3]);
        if (n == 0) {
            return new Stats(lag, "Step: -", "Landing: -", load);
        }
        return new Stats(lag, String.format("Step %.0f -> %.0f mm (min %.0f)", plan / n, reached / n, lowest),
                String.format("Landing +%.0f ms (max %.0f)", late / n * 1000, latest * 1000), load);
    }

    /** Foot trails in the world frame: the plan thin, the model thick */
    public void renderTrails(PApplet sketch) {
        sketch.push();
        sketch.noFill();
        for (int i = 0; i < legCount; i++) {
            Color c = Config.colors[i];
            sketch.stroke(c.getRed(), c.getGreen(), c.getBlue(), 160);
            sketch.strokeWeight(1);
            drawTrail(sketch, planTrail[i]);
            sketch.stroke(255, 255, 255, 220);
            sketch.strokeWeight(3);
            drawTrail(sketch, modelTrail[i]);
        }
        sketch.pop();
    }

    private void drawTrail(PApplet sketch, float[][] trail) {
        sketch.beginShape();
        for (int k = 0; k < trailSize; k++) {
            float[] p = trail[(trailHead + k) % TRAIL];
            sketch.vertex(p[0], p[1], p[2]);
        }
        sketch.endShape();
    }

    /** The commanded legs as thin lines (the model drives the leg models) - in the world frame */
    public void renderPlannedLegs(PApplet sketch) {
        if (started) {
            renderLegLines(sketch, pose, commanded, null);
        }
    }

    /** Legs with these joint angles as lines, world frame; color null = each leg's own */
    public void renderLegLines(PApplet sketch, BodyPose pose, float[] joints, Color color) {
        sketch.push();
        sketch.strokeWeight(2);
        for (int i = 0; i < legCount; i++) {
            Color c = color != null ? color : Config.colors[i];
            sketch.stroke(c.getRed(), c.getGreen(), c.getBlue());
            float coxa = joints[i * 3], femur = joints[i * 3 + 1], tibia = joints[i * 3 + 2];
            float cos = (float) Math.cos(coxa), sin = (float) Math.sin(coxa);
            float knee = RobotGeometry.COXA_LENGTH + RobotGeometry.FEMUR_LENGTH * (float) Math.cos(femur);
            float kneeZ = -RobotGeometry.FEMUR_LENGTH * (float) Math.sin(femur);
            float reach = knee + RobotGeometry.TIBIA_LENGTH * (float) Math.cos(femur + tibia);
            float footZ = kneeZ - RobotGeometry.TIBIA_LENGTH * (float) Math.sin(femur + tibia);
            line(sketch, pose, i, RobotGeometry.COXA_LENGTH * cos, RobotGeometry.COXA_LENGTH * sin, 0,
                    knee * cos, knee * sin, kneeZ);
            line(sketch, pose, i, knee * cos, knee * sin, kneeZ, reach * cos, reach * sin, footZ);
        }
        sketch.pop();
    }

    private void line(PApplet sketch, BodyPose pose, int leg, float x1, float y1, float z1, float x2, float y2, float z2) {
        Frames.legToWorld(pose, RobotGeometry.LEGS[leg], x1, y1, z1, world);
        float ax = world[0], ay = world[1], az = world[2];
        Frames.legToWorld(pose, RobotGeometry.LEGS[leg], x2, y2, z2, world);
        sketch.line(ax, ay, az, world[0], world[1], world[2]);
    }
}
