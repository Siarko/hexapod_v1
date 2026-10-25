package pl.siarko.sketch.kinematics.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.sketch.kinematics.JointLoad;
import processing.core.PApplet;

public interface IGait {

    GaitController.GAIT_ID getId();

    /** One frame: move on and pose the leg models (the Free gait takes its sticks from Hex.draw - setSticks) */
    void advance(MovementController movementController);

    /** The servo model of the legs this gait drives (lag, steps, load), null if none */
    default ServoMonitor getServos() {
        return null;
    }

    /**
     * @return body position in the world if this gait moves the body, null otherwise
     */
    /** The IMU's measured body tilt {roll, pitch} rad (as BodyPose) where the gait shows the robot; null: none */
    default float[] getMeasuredTilt() {
        return null;
    }

    default BodyPose getBodyPose() {
        return null;
    }

    /**
     * @return the body as drawn now, null if this gait does not move the body: between the poses of the last two ticks
     * (the gait ticks at 50 Hz, the frames come at ~60 fps - the last tick's pose would stand still every few frames;
     * cleanup B24), so up to one tick behind getBodyPose()
     */
    default BodyPose getDrawnPose() {
        return getBodyPose();
    }

    /**
     * @return the static joint load of the pose shown, null if this gait does not know which feet carry
     */
    default JointLoad getJointLoad() {
        return null;
    }

    /**
     * Extra visualisation drawn in the world frame (before the body transform)
     */
    default void renderWorld(PApplet sketch) {
    }
}
