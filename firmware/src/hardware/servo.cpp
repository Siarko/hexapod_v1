#include "servo.h"
#include <Arduino.h>

Adafruit_PWMServoDriver* Servo::PCAPwm = nullptr;
int Servo::internalPinChannel = 0;
std::map<int, int> Servo::internalPins = {};
uint8_t Servo::internalPWMFreq = 0;

void Servo::setPCA(Adafruit_PWMServoDriver* pointer){
    PCAPwm = pointer;
}

void Servo::setInternalPWMFreq(uint8_t frequency){
    Servo::internalPWMFreq = frequency;
}

void Servo::addInternalPwm(uint8_t id, uint8_t pin){
    Servo::internalPins[id] = Servo::internalPinChannel;
    ledcSetup(Servo::internalPinChannel, Servo::internalPWMFreq, 12);
    ledcAttachPin(pin, Servo::internalPinChannel);
    Servo::internalPinChannel++;
}

//calculate number of ticks for adafruit setPWM function
int Servo::servoTicks(float angle){
    float pulseWide = map(angle, 0, SERVO_MOVEMENT_ANGLE, SERVO_MIN, SERVO_MAX);
    return int(pulseWide / 1000000 * SERVO_FREQUENCY * 4096);
}

//set angle for servo (in degrees), also looks in internal pins
void Servo::_setAngle(int servoId, float angle){
    if(Servo::internalPins.find(servoId) != Servo::internalPins.end()){
        ledcWrite(Servo::internalPins.find(servoId)->second, servoTicks(angle));
    }else{
        PCAPwm->setPWM(servoId, 0, Servo::servoTicks(angle));
    }
}

//public wrapper
void Servo::setAngle(int id, float angle){
    Servo::_setAngle(id, angle);
}

