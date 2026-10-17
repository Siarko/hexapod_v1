package pl.siarko.sketch.kinematics;

import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import processing.core.PVector;

/** Forward kinematics (angles -> position) */
public class FK extends AbstractKinematicModel {

    /*
    * Angles in radians
    * Calculate end effector position with given angles
    * */
    public PVector calculate(PVector angles){
        float[] out = new float[3];
        new LegKinematics(coxaLength, femurLength, tibiaLength)
                .forward(new JointAngles().set(angles.x, angles.y, angles.z), out);
        return new PVector(out[0], out[1], out[2]);
    }

}
