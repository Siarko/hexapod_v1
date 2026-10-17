#include "IK.h"
#include <math.h>
#include "../vector2F.h"

void IK::setCoxaLength(float length){
    this->coxaLength = length;
}
void IK::setFemurLength(float length){
    this->femurLenght = length;
}
void IK::setTibiaLength(float length){
    this->tibiaLength = length;
}

/* IKResult IK::calculate(Vector3F target){
    float theta1 = atan2(target.y, target.x);
    Vector2F coxaVec = Vector2F(coxaLength, 0).rotate(theta1);
    float r1 = sqrt(pow(target.x-coxaVec.x, 2) + pow(target.y-coxaVec.y, 2));
    float phi2 = atan(-target.z/r1);
    float r3 = sqrt(pow(r1, 2) + pow(target.z, 2));
    float phi1 = acos((pow(tibiaLength, 2)-pow(femurLenght, 2)-pow(r3, 2))/(-2*femurLenght*r3));
    float theta2 = phi2-phi1;
    float phi3 = acos((pow(r3, 2)-pow(femurLenght, 2)-pow(tibiaLength, 2))/(-2*femurLenght*tibiaLength));
    float theta3 = M_PI-phi3;
    return IKResult(theta1, theta2, theta3);
} */

IKResult IK::calculate(Vector3F target){
    float theta1 = atan2(target.y, target.x);
    float rotatedX = sqrt(target.x*target.x + target.y*target.y);
    Vector2F transTarget = Vector2F(rotatedX-coxaLength, -target.z);
    float gamma = atan2(transTarget.y, transTarget.x);
    float len = pow(transTarget.x, 2) + pow(transTarget.y, 2);
    float q2 = -acos((len-pow(femurLenght, 2)-pow(tibiaLength, 2))/(2*femurLenght*tibiaLength));
    float q1 = gamma+atan2(tibiaLength*sin(q2), femurLenght+tibiaLength*cos(q2));
    return IKResult(theta1, q1, -q2);
}