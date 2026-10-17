#ifndef IK_H
#define IK_H
#include "IKResult.h"
#include "../vector3F.h"
#define M_PI		3.14159265358979323846

class IK{
    private:
        float coxaLength, femurLenght, tibiaLength;
    public:
        void setCoxaLength(float length);
        void setFemurLength(float length);
        void setTibiaLength(float length);
        IKResult calculate(Vector3F target);

};

#endif