#include "servo.h"
#include "servoMath.h"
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

//write duty cycle to the internal LEDC channel or to the PCA9685
void Servo::writeTicks(int servoId, uint16_t ticks){
    auto internal = Servo::internalPins.find(servoId);
    if(internal != Servo::internalPins.end()){
        ledcWrite(internal->second, ticks);
    }else{
        PCAPwm->setPWM(servoId, 0, ticks);
    }
}

bool Servo::setAngle(int id, float angle){
    // NaN would turn into an arbitrary pulse and slam the servo into its end stop
    if(!isfinite(angle)){
        return false;
    }
    Servo::writeTicks(id, ServoMath::ticks(angle, SERVO_FREQUENCY));
    return ServoMath::isInRange(angle);
}

