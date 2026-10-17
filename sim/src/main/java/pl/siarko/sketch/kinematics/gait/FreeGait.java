package pl.siarko.sketch.kinematics.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.sketch.Config;
import processing.core.PApplet;
import processing.core.PVector;

import java.awt.*;

/**
 * Simulator adapter for the portable {@link GaitPlanner}: feeds it joystick input and real time,
 * applies its foot positions to the leg models and draws foot contacts.
 */
public class FreeGait implements IGait {

    /** Body height above the floor, mm */
    public static final float BODY_HEIGHT = 50;
    /** Body speed at full joystick deflection, mm/s */
    public static final float MAX_SPEED = 40;
    /** Body rotation speed at full joystick deflection, rad/s */
    public static final float MAX_YAW_RATE = 0.6f;
    /** Longest time step accepted - protects against hiccups (window drag, GC) */
    private static final float MAX_DT = 0.1f;

    private final GaitPlanner planner = new GaitPlanner();
    private long lastTickNanos = 0;

    public FreeGait() {
        planner.reset(BODY_HEIGHT);
    }

    @Override
    public GaitController.GAIT_ID getId() {
        return GaitController.GAIT_ID.FREE;
    }

    @Override
    public boolean usesParableWalk() {
        return false;
    }

    @Override
    public void advance(PVector direction, float rotation, MovementController movementController) {
        long now = System.nanoTime();
        float dt = lastTickNanos == 0 ? 0 : Math.min(MAX_DT, (now - lastTickNanos) / 1e9f);
        lastTickNanos = now;

        planner.tick(dt, direction.x * MAX_SPEED, direction.y * MAX_SPEED, rotation * MAX_YAW_RATE);

        for (int i = 0; i < planner.getLegCount(); i++) {
            float[] foot = planner.getFootInLegFrame(i);
            movementController.getLeg(i).move(new PVector(foot[0], foot[1], foot[2]));
        }
    }

    @Override
    public BodyPose getBodyPose() {
        return planner.getPose();
    }

    @Override
    public void renderWorld(PApplet sketch) {
        sketch.push();
        sketch.noStroke();
        for (int i = 0; i < planner.getLegCount(); i++) {
            float[] foot = planner.getFootWorld(i);
            Color c = Config.colors[i];
            sketch.fill(c.getRed(), c.getGreen(), c.getBlue(), 160);
            sketch.push();
            // slightly above the floor so it is not hidden by the grid
            sketch.translate(foot[0], foot[1], foot[2] + 0.5f);
            sketch.ellipse(0, 0, 12, 12);
            sketch.pop();
        }
        sketch.pop();
    }

    public GaitPlanner getPlanner() {
        return planner;
    }
}
