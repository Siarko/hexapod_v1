#ifndef IKRESULT_H
#define IKRESULT_H

class IKResult{
    private:
        float angleCoxa, angleFemur, angleTibia;
    public:
        IKResult(float coxa, float femur, float tibia);
        float getAngleCoxa();
        float getAngleFemur();
        float getAngleTibia();

};

#endif