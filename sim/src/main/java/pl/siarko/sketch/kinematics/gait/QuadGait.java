package pl.siarko.sketch.kinematics.gait;

import processing.core.PVector;

public class QuadGait implements IGait{
    @Override
    public GaitController.GAIT_ID getId() {
        return GaitController.GAIT_ID.QUAD;
    }

    @Override
    public boolean usesParableWalk() {
        return true;
    }

    @Override
    public void advance(PVector direction, float rotation, MovementController movementController) {

    }
}
