package pl.siarko.sketch.kinematics.gait;

import processing.core.PVector;

public interface IGait {

    GaitController.GAIT_ID getId();

    /**
     * @return if WalkService is used for this gait (parable settings etc)
     */
    boolean usesParableWalk();

    void advance(PVector direction, MovementController movementController);
}
