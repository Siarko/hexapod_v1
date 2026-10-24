package pl.siarko.sketch.kinematics.gait;

import pl.siarko.robot.LegKinematics;
import pl.siarko.sketch.kinematics.ServoTravel;
import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.sketch.kinematics.JointLoad;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.robot.gait.Dance;
import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.robot.gait.StickCommand;
import pl.siarko.robot.gait.SupportPolygon;
import pl.siarko.sketch.Config;
import processing.core.PApplet;
import processing.core.PVector;

import java.awt.*;

/**
 * Simulator adapter for the portable {@link GaitPlanner}: feeds it joystick input and real time,
 * applies its foot positions to the leg models and draws the gait state on the floor.
 */
public class FreeGait implements IGait {

    /** Body height above the floor at start and after standing up, mm - the robot's BODY_STAND_HEIGHT */
    public static final float BODY_HEIGHT = 80;
    /** Body speed at full joystick deflection at start, mm/s (the speed slider) */
    public static final float MAX_SPEED = 80;
    /** Longest time step accepted - protects against hiccups (window drag, GC) */
    private static final float MAX_DT = 0.1f;

    /** Plans within the servo travel in force: the robot's while connected, the simulator's model otherwise */
    private final GaitPlanner planner = new GaitPlanner(LegKinematics.DEFAULT, RobotGeometry.LEGS, ServoTravel.get().limits());
    private ServoMonitor servos = new ServoMonitor(planner.getLegCount());
    private long lastTickNanos = 0;
    /** Time since the last planner tick, s */
    private float sinceTick = 0;
    private float maxSpeed = MAX_SPEED;
    /** The legs are drawn where the servo model says, the plan as thin lines */
    private boolean showServoModel = true;
    private final float[] point = new float[3];
    /** Dance on four legs (the Dance checkbox): wanted, tempo, and whether it ran in the last tick */
    private boolean danceWanted = false, dancing = false;
    private float tempo = 120;
    private final Dance dance = new Dance();
    /** The sticks (setSticks) and what they ask of the planner */
    private int leftX, leftY, rightX, rightY;
    private boolean tiltMode = false;
    private final StickCommand command = new StickCommand();
    private final JointAngles angles = new JointAngles();
    /** Paused (testing, simctl.py pause / step): no tick unless stepped - pendingSteps ticks are still to run */
    private boolean paused = false;
    private int pendingSteps = 0;
    /** Planner ticks since the start */
    private long ticks = 0;
    /** The pose before the last tick and the one drawn (getDrawnPose) */
    private final BodyPose previousPose = new BodyPose(), drawnPose = new BodyPose();

    public FreeGait() {
        planner.reset(BODY_HEIGHT);
        previousPose.set(planner.getPose());
    }

    /** Lie down on the floor / stand up again (key R in the simulator, the ON/OFF button on the robot) */
    public void toggleRest() {
        GaitPlanner.Posture posture = planner.getPosture();
        if (posture != GaitPlanner.Posture.RESTING && posture != GaitPlanner.Posture.LYING_DOWN) {
            planner.lieDown();
        } else {
            planner.standUp(BODY_HEIGHT);
        }
    }

    @Override
    public GaitController.GAIT_ID getId() {
        return GaitController.GAIT_ID.FREE;
    }

    @Override
    public void advance(MovementController movementController) {
        long now = System.nanoTime();
        float dt = lastTickNanos == 0 ? 0 : Math.min(MAX_DT, (now - lastTickNanos) / 1e9f);
        lastTickNanos = now;

        if (paused) {
            // exact ticks only: the servo model goes to the tick boundary, the body is drawn where the tick left it
            while (pendingSteps > 0) {
                servos.advance(GaitPlanner.TICK - sinceTick);
                sinceTick = 0;
                tick();
                pendingSteps--;
            }
            drawnPose.set(planner.getPose());
        } else {
            // fixed ticks like the robot; the servos move in between
            float covered = sinceTick; // the servo model is this far past the last tick
            sinceTick += dt;
            while (sinceTick >= GaitPlanner.TICK) {
                servos.advance(GaitPlanner.TICK - covered);
                covered = 0;
                sinceTick -= GaitPlanner.TICK;
                tick();
            }
            servos.advance(sinceTick - covered);
            drawnPose.interpolate(previousPose, planner.getPose(), Math.min(1, sinceTick / GaitPlanner.TICK));
        }

        for (int i = 0; i < planner.getLegCount(); i++) {
            if (showServoModel) {
                movementController.getLeg(i).setAngles(servos.getModelAngles(i, angles));
            } else {
                float[] foot = planner.getFootInLegFrame(i);
                movementController.getLeg(i).move(new PVector(foot[0], foot[1], foot[2]));
            }
        }
    }

    /** One planner tick with the sticks as they are, its angles to the servo model */
    private void tick() {
        // the sticks as the robot maps them (StickCommand, firmware GaitDriver); dancing: on the spot, the right
        // stick tilts and leans the dance
        boolean dance = isDancing();
        command.set(leftX, leftY, rightX, rightY, Math.round(maxSpeed), tiltMode, dance);
        planner.setBodyTilt(command.roll, command.pitch);
        if (dance) {
            this.dance.tick(planner, RobotGeometry.LEGS, GaitPlanner.TICK, tempo, planner.getPose().roll / planner.getConfig().maxTilt);
            dancing = true;
        } else if (dancing) {
            Dance.stop(planner);
            this.dance.restart();
            dancing = false;
        }
        previousPose.set(planner.getPose());
        planner.tick(GaitPlanner.TICK, command.vx, command.vy, command.vz, command.yawRate);
        servos.afterTick(planner, GaitPlanner.TICK);
        ticks++;
    }

    /**
     * Testing: from the start again - standing at BODY_HEIGHT at the origin, tick 0, a new servo model (paused or not
     * stays): with pause + step the same sticks give the same frames
     */
    public void restart() {
        planner.reset(BODY_HEIGHT);
        previousPose.set(planner.getPose());
        drawnPose.set(planner.getPose());
        servos = new ServoMonitor(planner.getLegCount());
        sinceTick = 0;
        pendingSteps = 0;
        ticks = 0;
        if (dancing) {
            dance.restart();
            dancing = false;
        }
    }

    /** Testing: stop the time (no tick unless stepped) or let it run again */
    public void setPaused(boolean paused) {
        this.paused = paused;
        pendingSteps = 0;
    }

    public boolean isPaused() {
        return paused;
    }

    /** Testing: pauses, then n exact ticks run in the next frame */
    public void step(int n) {
        paused = true;
        pendingSteps += Math.max(0, n);
    }

    /** Planner ticks since the start */
    public long getTicks() {
        return ticks;
    }

    @Override
    public BodyPose getBodyPose() {
        return planner.getPose();
    }

    @Override
    public BodyPose getDrawnPose() {
        return drawnPose;
    }

    /**
     * Floor overlay: support polygon (green = stable, orange = below the required margin,
     * red = centre of mass outside), centre of mass projection, stance feet and landing
     * points of legs in the air.
     */
    @Override
    public void renderWorld(PApplet sketch) {
        sketch.push();
        // slightly above the floor so it is not hidden by the grid
        sketch.translate(0, 0, 0.5f);
        renderSupport(sketch);
        BodyPose pose = planner.getPose();
        renderCrawlTriangle(sketch, pose);
        renderCentreOfMass(sketch);
        renderFeet(sketch, pose);
        sketch.pop();
        if (showServoModel) {
            servos.renderTrails(sketch);
            servos.renderPlannedLegs(sketch);
        }
    }

    /** The support polygon, coloured by the stability margin */
    private void renderSupport(PApplet sketch) {
        float margin = planner.getStabilityMargin();
        if (margin >= planner.getMinStabilityMargin()) {
            sketch.stroke(60, 220, 60);
        } else if (margin > 0) {
            sketch.stroke(255, 160, 0);
        } else {
            sketch.stroke(255, 40, 40);
        }
        sketch.strokeWeight(2);
        sketch.noFill();
        SupportPolygon polygon = planner.getSupportPolygon();
        sketch.beginShape();
        for (int i = 0; i < polygon.getHullSize(); i++) {
            sketch.vertex(polygon.getHullX(i), polygon.getHullY(i), 0);
        }
        sketch.endShape(PApplet.CLOSE);
    }

    /** The body's centre (the centre of mass) on the floor */
    private void renderCentreOfMass(PApplet sketch) {
        sketch.noStroke();
        sketch.fill(255, 255, 255);
        sketch.push();
        sketch.translate(drawnPose.x, drawnPose.y, 0.2f);
        sketch.ellipse(0, 0, 8, 8);
        sketch.pop();
    }

    /** Stance feet as dots, the landing points of the legs in the air as rings, in the legs' colours */
    private void renderFeet(PApplet sketch, BodyPose pose) {
        for (int i = 0; i < planner.getLegCount(); i++) {
            Color c = Config.colors[i];
            if (planner.getPhase(i) == GaitPlanner.Phase.STANCE) {
                float[] foot = planner.getFootWorld(i);
                sketch.noStroke();
                sketch.fill(c.getRed(), c.getGreen(), c.getBlue(), 180);
                sketch.push();
                sketch.translate(foot[0], foot[1], 0);
                sketch.ellipse(0, 0, 12, 12);
                sketch.pop();
            } else if (planner.getPhase(i) == GaitPlanner.Phase.SWING) {
                float[] target = planner.getSwingTarget(i);
                Frames.levelToWorld(pose, target[0], target[1], target[2], point);
                sketch.noFill();
                sketch.stroke(c.getRed(), c.getGreen(), c.getBlue());
                sketch.strokeWeight(2);
                sketch.push();
                sketch.translate(point[0], point[1], 0);
                sketch.ellipse(0, 0, 12, 12);
                sketch.pop();
            }
        }
    }

    /**
     * On four legs: the support of the leg the crawl lifts next (dashed, light blue) - the other three feet, a leg in
     * the air where it lands. The body shifts into it (minStabilityMargin inside) before that leg goes up.
     */
    private void renderCrawlTriangle(PApplet sketch, BodyPose pose) {
        int next = planner.getCrawlNext();
        if (next < 0) {
            return;
        }
        float[][] corners = new float[3][];
        int n = 0;
        for (int i = 0; i < planner.getLegCount() && n < 3; i++) {
            GaitPlanner.Phase phase = planner.getPhase(i);
            if (i == next || phase == GaitPlanner.Phase.RAISED) {
                continue;
            }
            if (phase == GaitPlanner.Phase.STANCE) {
                corners[n++] = planner.getFootWorld(i).clone();
            } else {
                float[] target = planner.getSwingTarget(i);
                float[] world = new float[3];
                Frames.levelToWorld(pose, target[0], target[1], target[2], world);
                corners[n++] = world;
            }
        }
        if (n < 3) {
            return;
        }
        sketch.stroke(90, 170, 255);
        sketch.strokeWeight(2);
        for (int k = 0; k < 3; k++) {
            float[] a = corners[k], b = corners[(k + 1) % 3];
            float length = (float) Math.hypot(b[0] - a[0], b[1] - a[1]);
            int dashes = Math.max(1, (int) (length / 12));
            for (int d = 0; d < dashes; d += 2) {
                float t0 = (float) d / dashes, t1 = (float) Math.min(d + 1, dashes) / dashes;
                sketch.line(a[0] + (b[0] - a[0]) * t0, a[1] + (b[1] - a[1]) * t0, 0.3f,
                        a[0] + (b[0] - a[0]) * t1, a[1] + (b[1] - a[1]) * t1, 0.3f);
            }
        }
    }

    /** Dancing now: wanted and standing on four legs */
    public boolean isDancing() {
        return danceWanted && planner.canDance();
    }

    public void setDance(boolean on) {
        danceWanted = on;
    }

    /** @param tempo beats per minute */
    public void setTempo(float tempo) {
        this.tempo = tempo;
    }

    public float getTempo() {
        return tempo;
    }

    public GaitPlanner getPlanner() {
        return planner;
    }

    @Override
    public JointLoad getJointLoad() {
        return servos.getLoad();
    }

    @Override
    public ServoMonitor getServos() {
        return servos;
    }

    public boolean isShowServoModel() {
        return showServoModel;
    }

    public void setShowServoModel(boolean showServoModel) {
        this.showServoModel = showServoModel;
    }

    public float getMaxSpeed() {
        return maxSpeed;
    }

    /** @param maxSpeed body speed at full joystick deflection, mm/s */
    public void setMaxSpeed(float maxSpeed) {
        this.maxSpeed = maxSpeed;
    }

    /**
     * The sticks, -100..100 as the robot gets them (left x turn, y forward; right x sideways, y height - or the tilt in
     * stick mode TILT)
     */
    public void setSticks(float leftX, float leftY, float rightX, float rightY, boolean tiltMode) {
        this.leftX = Math.round(leftX);
        this.leftY = Math.round(leftY);
        this.rightX = Math.round(rightX);
        this.rightY = Math.round(rightY);
        this.tiltMode = tiltMode;
    }
}
