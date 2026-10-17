#ifndef LEG_H
#define LEG_H

#include "../math/vector3F.h"
#include "../math/kinematics/IK.h"

class Leg{
    private:
    int coxaServoId, femurServoId, tibiaServoID;
    bool coxaServoInvert, femurServoInvert, tibiaServoInvert; 
    float coxaServoOffset, femurServoOffset, tibiaServoOffset;
    Vector3F lastTarget;
    IK inverseKinematics;
        
    public:

    Leg(int coxaServo, int femurServo, int tibiaServo);

    void setServoOffsets(float coxa, float femur, float tibia);
    Vector3F getJointOffsets();
    void setServoDirection(bool coxa, bool femur, bool tibia);
    void setCoxaOffset(float degrees);
    void setCoxaDirection(bool invert);
    void setFemurOffset(float degrees);
    void setFemurDirection(bool invert);
    void setTibiaOffset(float degrees);
    void setTibiaDirection(bool invert);

    void refresh();

    static int servoMs(float radians);

    void move(Vector3F target);

};
#endif