package pl.siarko.sketch.kinematics.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.JointLoad;
import processing.core.PApplet;
import processing.core.PVector;

public interface IGait {

    GaitController.GAIT_ID getId();

    /**
     * @return if WalkService is used for this gait (parable settings etc)
     */
    boolean usesParableWalk();

    /**
     * @param direction requested body movement, each component in -1..1
     * @param rotation  requested body rotation, -1..1 (positive = counter-clockwise seen from above)
     */
    void advance(PVector direction, float rotation, MovementController movementController);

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
