package pl.siarko.sketch.kinematics.gait;

import pl.siarko.sketch.models.HexLeg;
import processing.core.PVector;

public class TripodGait implements IGait {

    @Override
    public GaitController.GAIT_ID getId() {
        return GaitController.GAIT_ID.TRIPOD;
    }

    @Override
    public boolean usesParableWalk() {
        return true;
    }

    @Override
    public void advance(PVector direction, float rotation, MovementController movementController) {
        if(direction.mag() < 0.1){
            return;
        }
        for (HexLeg leg : movementController.getAllLegs()) {
            PVector directionVector = direction.copy();
            directionVector.z *= -1; //invert z so we go in opposite direction
            //left/right side of hexapod -> inverted vector
            if (leg.getMountPosition().x < 0) {
                directionVector.set(-directionVector.x, -directionVector.y, directionVector.z);
            }
            MovementService movementService = leg.getWalkerService();
            try {
                leg.move(movementService.advance(directionVector));
            } catch (Exception targetPositionNotSet) {
                targetPositionNotSet.printStackTrace();
            }

            break;
        }

    }
}
