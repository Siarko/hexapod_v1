package pl.siarko.sketch.kinematics.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.JointLoad;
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
    default BodyPose getBodyPose() {
        return null;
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
