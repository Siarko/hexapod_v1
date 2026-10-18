#ifndef LEG_H
#define LEG_H

#include "../math/vector3F.h"
#include "../math/kinematics/IK.h"
#include "legMath.h"

class Leg{
    private:
    int coxaServoId, femurServoId, tibiaServoID;
    bool coxaServoInvert = false, femurServoInvert = false, tibiaServoInvert = false;
    float coxaServoOffset = 0, femurServoOffset = 0, tibiaServoOffset = 0;
    Vector3F lastTarget;
    IK inverseKinematics;
        
    public:

    Leg(int coxaServo, int femurServo, int tibiaServo);

    void setServoOffsets(float coxa, float femur, float tibia);
    /** Offsets and directions at once (offsets in radians) */
    void setCalibration(const LegMath::Calibration& calibration);
    Vector3F getJointOffsets();
    void setServoDirection(bool coxa, bool femur, bool tibia);
    void setCoxaOffset(float degrees);
    void setCoxaDirection(bool invert);
    void setFemurOffset(float degrees);
    void setFemurDirection(bool invert);
    void setTibiaOffset(float degrees);
    void setTibiaDirection(bool invert);

    void refresh();

    /**
     * Move the foot to target (leg frame). If the target is out of reach or any joint would leave
     * its servo travel, nothing moves and the leg keeps its last valid position.
     * @return true if the leg moved
     */
    bool move(Vector3F target);

};
#endif