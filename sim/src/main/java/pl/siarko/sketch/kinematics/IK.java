package pl.siarko.sketch.kinematics;

import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import processing.core.PVector;

/** Inverse Kinematics (Position -> angles) */
public class IK extends AbstractKinematicModel{

    public static class IKResult{
        private float angleCoxa;
        private float angleFemur;
        private float angleTibia;

        public IKResult(float c, float f, float t){
            this.angleCoxa = c;
            this.angleFemur = f;
            this.angleTibia = t;
        }

        public float getAngleCoxa() {
            return angleCoxa;
        }

        public float getAngleFemur() {
            return angleFemur;
        }

        public float getAngleTibia() {
            return angleTibia;
        }

        private IKResult offset(PVector offsets) {
            this.angleCoxa += offsets.x;
            this.angleFemur += offsets.y;
            this.angleTibia += offsets.z;
            return this;
        }

        public PVector asVector(){
            return new PVector(angleCoxa, angleFemur, angleTibia);
        }
    }

    private PVector offsets = new PVector();

    public IK setOffsets(float coxa, float femur, float tibia) {
        this.offsets = new PVector(coxa, femur, tibia);
        return this;
    }

    public IKResult calculate(PVector target){
        JointAngles angles = new JointAngles();
        new LegKinematics(coxaLength, femurLength, tibiaLength).inverse(target.x, target.y, target.z, angles);
        return new IKResult(angles.coxa, angles.femur, angles.tibia).offset(this.offsets);
    }

}
