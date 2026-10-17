#include "leg.h"
#include "../hardware/hardware.h"
#include "../hardware/servo.h"
#include <Arduino.h>

Leg::Leg(int coxaServo, int femurServo, int tibiaServo){
    this->coxaServoId = coxaServo;
    this->femurServoId = femurServo;
    this->tibiaServoID = tibiaServo;

    this->inverseKinematics.setCoxaLength(COXA_LENGTH);
    this->inverseKinematics.setFemurLength(FEMUR_LENGTH);
    this->inverseKinematics.setTibiaLength(TIBIA_LENGTH);
}

int Leg::servoMs(float radians){
  float servo_max = SERVO_MOVEMENT_ANGLE/2;
  float deg = degrees(radians);
  if(deg > servo_max){
    return servo_max;
  }
  if(deg < -servo_max){
    return -servo_max;
  }
  return map(deg, -SERVO_MOVEMENT_ANGLE/2, SERVO_MOVEMENT_ANGLE/2, SERVO_MIN, SERVO_MAX)*4;
}

void Leg::setServoOffsets(float coxa, float femur, float tibia){
    this->coxaServoOffset = radians(coxa);
    this->femurServoOffset = radians(femur);
    this->tibiaServoOffset = radians(tibia);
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

void Leg::move(Vector3F target){
  IKResult angles = this->inverseKinematics.calculate(target);
  this->lastTarget = target;
  int coxaAngle = degrees(angles.getAngleCoxa()+coxaServoOffset);
  int femurAngle = degrees(-angles.getAngleFemur()+femurServoOffset);
  int tibiaAngle = degrees(angles.getAngleTibia()+tibiaServoOffset);

  Servo::setAngle(coxaServoId, coxaAngle);
  Servo::setAngle(femurServoId, femurAngle);
  Servo::setAngle(tibiaServoID, tibiaAngle);
    
}