#include "leg.h"
#include "../hardware/hardware.h"
#include "../hardware/servo.h"
#include <Arduino.h>

Leg::Leg(int coxaServo, int femurServo, int tibiaServo){
    this->coxaServoId = coxaServo;
    this->femurServoId = femurServo;
    this->tibiaServoID = tibiaServo;

    this->inverseKinematics.setCoxaLength(COXA_LENGTH_DMM);
    this->inverseKinematics.setFemurLength(FEMUR_LENGTH_DMM);
    this->inverseKinematics.setTibiaLength(TIBIA_LENGTH_DMM);
}

void Leg::setServoOffsets(float coxa, float femur, float tibia){
    this->coxaServoOffset = radians(coxa);
    this->femurServoOffset = radians(femur);
    this->tibiaServoOffset = radians(tibia);
}

void Leg::setCalibration(const LegMath::Calibration& calibration){
    this->coxaServoOffset = calibration.coxaOffset;
    this->femurServoOffset = calibration.femurOffset;
    this->tibiaServoOffset = calibration.tibiaOffset;
    this->coxaServoInvert = calibration.coxaInverted;
    this->femurServoInvert = calibration.femurInverted;
    this->tibiaServoInvert = calibration.tibiaInverted;
}

Vector3F Leg::getJointOffsets(){
  return Vector3F(this->coxaServoOffset, this->femurServoOffset,this->tibiaServoOffset);
}

void Leg::setCoxaOffset(float degrees){
    this->coxaServoOffset = radians(degrees);
}

void Leg::setFemurOffset(float degrees){
    this->femurServoOffset = radians(degrees);
}

void Leg::setTibiaOffset(float degrees){
    this->tibiaServoOffset = radians(degrees);
}

void Leg::setServoDirection(bool coxa, bool femur, bool tibia){
  this->coxaServoInvert = coxa;
  this->femurServoInvert = femur;
  this->tibiaServoInvert = tibia;
}

void Leg::setCoxaDirection(bool invert){
  this->coxaServoInvert = invert;
}

void Leg::setFemurDirection(bool invert){
  this->femurServoInvert = invert;
}

void Leg::setTibiaDirection(bool invert){
  this->tibiaServoInvert = invert;
}

void Leg::refresh(){
  this->move(this->lastTarget);
}

bool Leg::move(Vector3F target){
  IKResult angles = this->inverseKinematics.calculate(target);
  ServoAngles servo;
  LegMath::Calibration calibration = {
    coxaServoOffset, femurServoOffset, tibiaServoOffset,
    coxaServoInvert, femurServoInvert, tibiaServoInvert
  };
  if(!LegMath::toServoAngles(angles.getAngleCoxa(), angles.getAngleFemur(), angles.getAngleTibia(),
                             calibration, servo)){
    return false;
  }
  this->lastTarget = target;
  Servo::setAngle(coxaServoId, servo.coxa);
  Servo::setAngle(femurServoId, servo.femur);
  Servo::setAngle(tibiaServoID, servo.tibia);
  return true;
}