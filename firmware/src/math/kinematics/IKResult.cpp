#include "IKResult.h"

IKResult::IKResult(float coxa, float femur, float tibia){
    this->angleCoxa = coxa;
    this->angleFemur = femur;
    this->angleTibia = tibia;
}

float IKResult::getAngleCoxa(){
    return this->angleCoxa;
}

float IKResult::getAngleFemur(){
    return this->angleFemur;
}

float IKResult::getAngleTibia(){
    return this->angleTibia;
}